"""One uploaded assembly on disk, and the state the interface shows."""
from __future__ import annotations

import json
import os
from pathlib import Path

import numpy as np

from . import physics
from .connections import link_connections
from .meshes import mesh_files
from .model import DEFAULTS, ModelError, create, link_poses, normalise
from .scene import Scene
from .urdf import generate
from .validate import model_issues, validate


class Project:
    def __init__(self, folder: Path):
        self.folder = folder
        self.scene = Scene(folder)
        meta = json.loads((folder / "meta.json").read_text(encoding="utf-8"))
        self.scene.analysis["source"] = meta["name"]
        path = folder / "model.json"
        if path.exists():
            self.model = {**DEFAULTS, **json.loads(path.read_text(encoding="utf-8"))}
        else:
            self.model = create(self.scene)
            self.save()

    def save(self) -> None:
        temporary = self.folder / "model.json.tmp"
        temporary.write_text(json.dumps(self.model), encoding="utf-8")
        os.replace(temporary, self.folder / "model.json")

    def edit(self, body: dict) -> dict:
        """Take over field edits from the interface."""
        model = normalise(self.scene, self.model, body)
        # Package settings such as the ROS 2 version do not touch the URDF, so hand-written text survives them.
        if self.model["override"] and generate(self.scene, model) == generate(self.scene, self.model):
            model["override"] = self.model["override"]
        return self.commit(model)

    def restore(self, body: dict) -> dict:
        """Put back an earlier model, after checking that it still belongs to this CAD file."""
        try:
            placed = sorted(c for k in body["links"] for c in k["components"])
            ids = {k["id"] for k in body["links"]}
            fits = (placed == sorted(self.scene.components) and body["root"] in ids
                    and sorted([*(j["child"] for j in body["joints"]), body["root"]]) == sorted(ids)
                    and all(j["parent"] in ids for j in body["joints"]))
        except (KeyError, TypeError):
            fits = False
        if not fits:
            raise ModelError("This version does not match the CAD file.")
        base = {**self.model, **{k: v for k, v in body.items() if k in self.model}, "override": None}
        return self.commit(normalise(self.scene, base, base))

    def commit(self, model: dict) -> dict:
        """Accept a changed model only if a complete state can be built from it."""
        previous, self.model = self.model, model
        try:
            state = self.state()
        except Exception as error:
            self.model = previous
            raise ModelError("This change does not give a usable robot, so nothing was changed.") from error
        self.save()
        return state

    def urdf(self) -> str:
        return self.model["override"] or generate(self.scene, self.model)

    def check(self, text: str) -> list[dict]:
        found = validate(text, set(mesh_files(self.model)), self.model["package"])
        return found + model_issues(self.scene, self.model)

    def state(self) -> dict:
        scene, model = self.scene, self.model
        poses = link_poses(model)
        text = self.urdf()
        links = {}
        for link in model["links"]:
            body = physics.link_inertial(scene, model, link, poses[link["id"]])
            if "missing" not in body:
                m = body["inertia"]
                body = {**body, "com": np.asarray(body["com"]).tolist(),
                        "inertia": [m[0, 0], m[0, 1], m[0, 2], m[1, 1], m[1, 2], m[2, 2]]}
            links[link["id"]] = body
        components = []
        for key, item in scene.components.items():
            density, material, origin = physics.component_density(scene, model, key)
            components.append({
                "id": key, "name": item["name"], "part": item["part"], "color": item["color"],
                "matrix": scene.transform(key, model["frame"]).tolist(),
                "bbox": scene.box(key, model["frame"]).tolist(),
                "solid": scene.is_solid(key),
                "volume": scene.parts[item["part"]]["volume"]
                or (scene.hull_body(key) or {}).get("volume") if key in model["estimated"] or scene.is_solid(key) else None,
                "density": density, "material": material, "densityFrom": origin,
            })
        return {
            "source": scene.analysis["source"],
            "header": scene.analysis["header"],
            "model": {**model, "override": bool(model["override"])},
            "components": components,
            "inertials": links,
            "connections": link_connections(scene, model),
            "meshes": mesh_files(model),
            "urdf": text,
            "issues": self.check(text),
        }
