"""The analysed CAD data, expressed in the robot frame.

The robot frame is the CAD assembly frame turned so that Z points up (REP 103)
and, optionally, moved so that its origin sits where the user wants the base.
All coordinates used by the model, the API and the viewer are in this frame.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

# Rows are the robot X, Y, Z axes written in CAD coordinates.
UP = {
    "z": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
    "y": [[1, 0, 0], [0, 0, -1], [0, 1, 0]],
    "x": [[0, 1, 0], [0, 0, 1], [1, 0, 0]],
    "-z": [[1, 0, 0], [0, -1, 0], [0, 0, -1]],
    "-y": [[1, 0, 0], [0, 0, 1], [0, -1, 0]],
    "-x": [[0, 0, 1], [0, 1, 0], [-1, 0, 0]],
}


def frame_matrix(frame: dict) -> np.ndarray:
    """CAD assembly -> robot frame. `origin` is the robot origin in CAD metres."""
    out = np.eye(4)
    out[:3, :3] = np.array(UP[frame["up"]], dtype=float)
    out[:3, 3] = -out[:3, :3] @ np.array(frame["origin"], dtype=float)
    return out


class Scene:
    def __init__(self, folder: Path):
        self.folder = folder
        self.analysis = json.loads((folder / "analysis.json").read_text(encoding="utf-8"))
        self.parts = self.analysis["parts"]
        self.components = {c["id"]: c for c in self.analysis["components"]}
        self._hulls: dict[str, dict | None] = {}
        self._geometry: dict[str, tuple[np.ndarray, np.ndarray]] = {}

    def geometry(self, part: str) -> tuple[np.ndarray, np.ndarray]:
        if part not in self._geometry:
            info = self.parts[part]
            with (self.folder / "geometry.bin").open("rb") as blob:
                blob.seek(info["vertexOffset"])
                vertices = np.frombuffer(blob.read(info["vertexCount"] * 12), "<f4").reshape(-1, 3)
                blob.seek(info["indexOffset"])
                triangles = np.frombuffer(blob.read(info["triangleCount"] * 12), "<u4").reshape(-1, 3)
            self._geometry[part] = vertices.astype(float), triangles.astype(np.int64)
        return self._geometry[part]

    def is_solid(self, component: str) -> bool:
        return self.parts[self.components[component]["part"]]["volume"] is not None

    def hull_body(self, component: str) -> dict | None:
        """Volume, centre and unit-density inertia of the convex hull of a part, in the part frame."""
        from .meshes import convex_hull, mesh_body

        part = self.components[component]["part"]
        if part not in self._hulls:
            hull = convex_hull(self.geometry(part)[0])
            self._hulls[part] = mesh_body(*hull) if hull else None
        return self._hulls[part]

    def transform(self, component: str, frame: dict) -> np.ndarray:
        return frame_matrix(frame) @ np.array(self.components[component]["transform"])

    def placed(self, component: str, frame: dict) -> tuple[np.ndarray, np.ndarray]:
        """Triangles of one component in the robot frame, metres."""
        vertices, triangles = self.geometry(self.components[component]["part"])
        matrix = self.transform(component, frame)
        return vertices @ matrix[:3, :3].T + matrix[:3, 3], triangles

    def box(self, component: str, frame: dict) -> np.ndarray:
        """Bounding box in the robot frame. Frame turns are multiples of 90 deg, so it stays tight."""
        lo, hi = np.array(self.components[component]["bbox"])
        matrix = frame_matrix(frame)
        a, b = matrix[:3, :3] @ lo + matrix[:3, 3], matrix[:3, :3] @ hi + matrix[:3, 3]
        return np.array([np.minimum(a, b), np.maximum(a, b)])
