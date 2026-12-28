"""Settings from the environment. Every one has a working default."""
from __future__ import annotations

import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _setting(name: str, default: str) -> str:
    return (
        os.environ.get(f"STEPFORGE_{name}")
        or os.environ.get(f"URDFIT_{name}")
        or os.environ.get(f"STEP2URDF_{name}")
        or default
    )


DATA = Path(_setting("DATA", str(ROOT / "data")))
MAX_MEGABYTES = int(_setting("MAX_MB", "2048"))
MAX_WORKERS = max(1, int(_setting("MAX_WORKERS", "2")))
WORKER_TIMEOUT = max(30, int(_setting("WORKER_TIMEOUT", "600")))
RETENTION_DAYS = max(0, int(_setting("RETENTION_DAYS", "30")))
# Names under which the app may be reached. Add yours if you run it behind a proxy with a login.
HOSTS = [h for h in _setting("HOSTS", "127.0.0.1,localhost").split(",") if h]
EXAMPLE = ROOT / "examples" / "demo_arm.step"
INTERFACE = ROOT / "frontend" / "dist"
