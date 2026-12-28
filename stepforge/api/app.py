"""Routes. Each one reads the request, calls the store or the core, and returns the new state."""
from __future__ import annotations

import os
import shutil
import tempfile
from contextlib import asynccontextmanager
from pathlib import Path
from urllib.parse import urlsplit

from fastapi import FastAPI, HTTPException, Request
from fastapi.concurrency import run_in_threadpool
from fastapi.middleware.gzip import GZipMiddleware
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from lxml import etree
from pydantic import BaseModel
from starlette.background import BackgroundTask
from starlette.middleware.trustedhost import TrustedHostMiddleware

from .. import __version__, config
from ..core import model as robot
from ..core.meshes import build_mesh, mesh_files
from ..core.package import build
from ..core.urdf import apply_text, generate
from .store import Store, StoreError

store = Store(config.DATA)


@asynccontextmanager
async def _lifespan(_: FastAPI):
    store.sweep()
    yield
    store.close()


app = FastAPI(title="StepForge-ROS2", version=__version__, lifespan=_lifespan)


@app.middleware("http")
async def _same_site_only(request: Request, call_next):
    """Other websites open in the same browser must not be able to use this local server."""
    origin = request.headers.get("origin")
    if request.url.path.startswith("/api/") and request.method not in ("GET", "HEAD") and origin:
        if urlsplit(origin).hostname not in config.HOSTS:
            return JSONResponse({"detail": "Requests from other websites are not allowed."}, 403)
    return await call_next(request)


app.add_middleware(TrustedHostMiddleware, allowed_hosts=config.HOSTS)
app.add_middleware(GZipMiddleware, minimum_size=2000, compresslevel=4)


@app.exception_handler(robot.ModelError)
async def _model_error(_: Request, error: robot.ModelError):
    return JSONResponse({"detail": str(error)}, 422)


@app.exception_handler(StoreError)
async def _store_error(_: Request, error: StoreError):
    headers = {"Retry-After": "5"} if error.status == 429 else None
    return JSONResponse({"detail": error.message}, error.status, headers=headers)


@app.get("/api/health")
def health():
    return {"app": "stepforge", "version": __version__}


# ---------------------------------------------------------------- projects

@app.get("/api/projects")
def projects():
    return store.recent()


@app.post("/api/projects")
async def upload(request: Request, name: str, quality: str = "medium"):
    """The request body is the raw file, streamed straight to disk."""
    name = Path(name.replace("\\", "/")).name[:200]
    if Path(name).suffix.lower() not in (".step", ".stp"):
        raise HTTPException(415, "Only .step and .stp files can be converted. "
                                 "In SolidWorks use File > Save As > STEP AP214.")
    if quality not in ("low", "medium", "high"):
        raise HTTPException(422, "Unknown mesh quality.")
    limit = config.MAX_MEGABYTES * 1024 * 1024
    too_large = HTTPException(413, f"The file is larger than {config.MAX_MEGABYTES} MB.")
    if int(request.headers.get("content-length") or 0) > limit:
        raise too_large
    key, path = store.create(name, quality)
    size = 0
    try:
        with path.open("wb") as target:
            async for chunk in request.stream():
                size += len(chunk)
                if size > limit:
                    raise too_large
                await run_in_threadpool(target.write, chunk)
        store.analyse(key, quality)
    except BaseException:
        store.discard(key)
        raise
    return {"id": key}


@app.post("/api/sample")
def sample():
    if not config.EXAMPLE.exists():
        raise HTTPException(404, "The example file is missing.")
    key, path = store.create(config.EXAMPLE.name, "medium")
    shutil.copyfile(config.EXAMPLE, path)
    store.analyse(key, "medium")
    return {"id": key}


@app.get("/api/projects/{key}/status")
def status(key: str):
    return store.status(key)


@app.delete("/api/projects/{key}")
def delete(key: str):
    store.delete(key)
    return {"ok": True}


# ---------------------------------------------------------------- the robot

@app.get("/api/projects/{key}")
def read(key: str):
    with store.open(key) as project:
        return project.state()


@app.get("/api/projects/{key}/parts")
def parts(key: str):
    with store.open(key) as project:
        analysis = project.scene.analysis
        return {"parts": analysis["parts"], "nodes": analysis["nodes"], "root": analysis["root"]}


@app.get("/api/projects/{key}/geometry")
def geometry(key: str):
    return FileResponse(store.folder(key) / "geometry.bin", media_type="application/octet-stream")


@app.put("/api/projects/{key}/model")
def update(key: str, body: dict):
    with store.open(key) as project:
        return project.edit(body)


@app.put("/api/projects/{key}/restore")
def restore(key: str, body: dict):
    """Undo support: put back a model the server sent earlier."""
    with store.open(key) as project:
        return project.restore(body)


class Operation(BaseModel):
    name: str
    arguments: dict = {}


@app.post("/api/projects/{key}/operations")
def operation(key: str, body: Operation):
    with store.open(key) as project:
        if body.name == "regroup":
            mode = body.arguments.get("mode")
            if mode not in ("subassembly", "part"):
                raise robot.ModelError("Unknown grouping.")
            return project.commit(robot.create(project.scene, mode, project.model))
        return project.commit(robot.operate(project.scene, project.model, body.name, body.arguments))


# ---------------------------------------------------------------- URDF text

class Text(BaseModel):
    text: str


@app.post("/api/projects/{key}/validate")
def check(key: str, body: Text):
    with store.open(key) as project:
        return project.check(body.text)


@app.put("/api/projects/{key}/urdf")
def write_urdf(key: str, body: Text):
    with store.open(key) as project:
        try:
            model, only_text = apply_text(project.scene, project.model, body.text)
        except etree.XMLSyntaxError as error:
            raise HTTPException(422, f"Line {error.lineno}: {error.msg}")
        return {**project.commit(model), "onlyInText": only_text}


@app.delete("/api/projects/{key}/urdf")
def discard_urdf(key: str):
    with store.open(key) as project:
        return project.commit({**project.model, "override": None})


# ---------------------------------------------------------------- output

@app.get("/api/projects/{key}/meshes/{filename}")
def mesh(key: str, filename: str):
    with store.open(key) as project:
        entry = mesh_files(project.model).get(filename)
        if entry is None:
            raise HTTPException(404, "This mesh does not exist.")
        data = build_mesh(project.scene, project.model, robot.link_by_id(project.model, entry[0]), entry[1])
    return Response(data, media_type="application/octet-stream", headers={"Cache-Control": "no-store"})


@app.get("/api/projects/{key}/export")
def export(key: str):
    with store.open(key) as project:
        text = project.urdf()
        errors = [i for i in project.check(text) if i["level"] == "error"]
        if errors:
            raise HTTPException(409, f"Fix {len(errors)} error(s) before exporting. First: {errors[0]['message']}")
        handle, path = tempfile.mkstemp(suffix=".zip")
        os.close(handle)
        build(project.scene, project.model, text, Path(path))
        name = f"{project.model['package']}_{project.model['distro']}.zip"
    return FileResponse(path, filename=name, media_type="application/zip",
                        background=BackgroundTask(os.unlink, path))


if config.INTERFACE.exists():
    app.mount("/", StaticFiles(directory=config.INTERFACE, html=True), name="interface")
