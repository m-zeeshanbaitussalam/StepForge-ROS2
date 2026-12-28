"""Projects on disk, the ones held in memory, and the CAD processes that fill them.

One folder per project:
  source.step    the upload            status.json    progress of the import
  meta.json      name and date         model.json     links, joints, materials
  analysis.json + geometry.bin         written by the CAD engine when it is done
"""
from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
import threading
import time
import uuid
from collections import OrderedDict
from contextlib import contextmanager
from pathlib import Path
from typing import Iterator

from .. import config
from ..config import ROOT
from ..core.project import Project

KEEP_OPEN = 4  # projects in memory; the others are read again when needed
DAY = 86400
_KEY = re.compile(r"[0-9a-f]{12}")


class StoreError(Exception):
    def __init__(self, status: int, message: str):
        super().__init__(message)
        self.status, self.message = status, message


def _read(path: Path) -> dict | None:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


class Store:
    def __init__(
        self,
        data: Path,
        max_workers: int = config.MAX_WORKERS,
        worker_timeout: int = config.WORKER_TIMEOUT,
        retention_days: int = config.RETENTION_DAYS,
    ):
        self.data = data
        self.max_workers = max(1, max_workers)
        self.worker_timeout = max(1, worker_timeout)
        self.retention_days = max(0, retention_days)
        self._projects: OrderedDict[str, Project] = OrderedDict()
        self._locks: dict[str, threading.Lock] = {}
        self._guard = threading.Lock()
        self._workers: dict[str, subprocess.Popen] = {}
        self._started_at: dict[str, float] = {}

    # ------------------------------------------------------------ life cycle

    def sweep(self) -> None:
        """Remove abandoned uploads >24h old and expired completed projects past retention TTL."""
        now = time.time()
        for folder in self._folders():
            age = now - folder.stat().st_mtime
            done = (folder / "analysis.json").exists()
            if (not done and age > DAY) or (done and self.retention_days > 0 and age > self.retention_days * DAY):
                shutil.rmtree(folder, ignore_errors=True)

    def close(self) -> None:
        for worker in self._workers.values():
            if worker.poll() is None:
                worker.kill()

    def _folders(self) -> list[Path]:
        return [f for f in self.data.glob("*") if _KEY.fullmatch(f.name)] if self.data.exists() else []

    # ------------------------------------------------------------ projects

    def folder(self, key: str) -> Path:
        if not _KEY.fullmatch(key) or not (self.data / key / "meta.json").exists():
            raise StoreError(404, "This project does not exist.")
        return self.data / key

    def create(self, name: str, quality: str) -> tuple[str, Path]:
        """An empty project. Returns its key and the path where the STEP file belongs."""
        key = uuid.uuid4().hex[:12]
        folder = self.data / key
        folder.mkdir(parents=True)
        meta = {"name": name, "quality": quality, "created": time.time()}
        (folder / "meta.json").write_text(json.dumps(meta), encoding="utf-8")
        return key, folder / "source.step"

    def discard(self, key: str) -> None:
        shutil.rmtree(self.data / key, ignore_errors=True)

    @contextmanager
    def open(self, key: str) -> Iterator[Project]:
        """The project, for one request at a time."""
        folder = self.folder(key)
        with self._guard:
            lock = self._locks.setdefault(key, threading.Lock())
        with lock:
            if not (folder / "analysis.json").exists():
                raise StoreError(409, "This project is still being processed.")
            with self._guard:
                project = self._projects.pop(key, None)
            project = project or Project(folder)
            with self._guard:
                self._projects[key] = project
                while len(self._projects) > KEEP_OPEN:
                    self._projects.popitem(last=False)
            yield project

    def recent(self, count: int = 20) -> list[dict]:
        found = [{"id": f.name, **meta} for f in self._folders()
                 if (f / "analysis.json").exists() and (meta := _read(f / "meta.json"))]
        return sorted(found, key=lambda p: -p["created"])[:count]

    def delete(self, key: str) -> None:
        folder = self.folder(key)
        worker = self._workers.pop(key, None)
        if worker and worker.poll() is None:
            worker.kill()
            worker.wait(10)
        with self._guard:
            lock = self._locks.setdefault(key, threading.Lock())
        with lock:
            with self._guard:
                self._projects.pop(key, None)
            shutil.rmtree(folder, ignore_errors=True)

    # ------------------------------------------------------------ CAD import

    def _prune_workers(self) -> int:
        active = 0
        for key, worker in list(self._workers.items()):
            if worker.poll() is None:
                active += 1
            else:
                self._workers.pop(key, None)
                self._started_at.pop(key, None)
        return active

    def analyse(self, key: str, quality: str) -> None:
        folder = self.data / key
        with self._guard:
            if self._prune_workers() >= self.max_workers:
                raise StoreError(429, f"CAD queue is busy ({self.max_workers} active jobs). Retry shortly.")
            with (folder / "worker.log").open("wb") as log:
                self._workers[key] = subprocess.Popen(
                    [sys.executable, "-m", "stepforge.cad.worker", str(folder / "source.step"), str(folder), quality],
                    cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
                self._started_at[key] = time.monotonic()

    def status(self, key: str) -> dict:
        path = self.folder(key) / "status.json"
        state = _read(path) or {"state": "processing", "progress": 0, "message": "Starting the CAD engine"}
        if state["state"] == "processing":
            worker = self._workers.get(key)
            started = self._started_at.get(key)
            if worker is not None and worker.poll() is None:
                if started is not None and time.monotonic() - started > self.worker_timeout:
                    worker.kill()
                    worker.wait(5)
                    self._workers.pop(key, None)
                    self._started_at.pop(key, None)
                    return {"state": "error", "progress": 0,
                            "message": f"CAD engine exceeded the {self.worker_timeout}s timeout on this model."}
                return state
            time.sleep(0.05)  # it may have written its last status just now
            state = _read(path) or state
            if state["state"] == "processing":
                state = {"state": "error", "progress": 0, "message":
                         "The CAD engine stopped unexpectedly on this file. It may be damaged, or too large for the "
                         "available memory. Try exporting it again as STEP AP214, or use the low mesh quality."}
        self._workers.pop(key, None)
        self._started_at.pop(key, None)
        return state
