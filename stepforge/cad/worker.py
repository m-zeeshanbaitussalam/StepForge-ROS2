"""Run one analysis in its own process.

A separate process keeps the web server responsive during long imports and
turns a crash of the native CAD kernel into an ordinary error message.
"""
from __future__ import annotations

import json
import sys
import time
import traceback
from pathlib import Path


def write_status(out: Path, **status) -> None:
    temporary = out / "status.json.tmp"
    temporary.write_text(json.dumps(status), encoding="utf-8")
    for _ in range(20):  # Windows refuses the swap while the server is reading
        try:
            temporary.replace(out / "status.json")
            return
        except PermissionError:
            time.sleep(0.05)


def main(argv: list[str]) -> int:
    source, out = Path(argv[1]), Path(argv[2])
    quality = argv[3] if len(argv) > 3 else "medium"
    out.mkdir(parents=True, exist_ok=True)
    last = 0.0

    def progress(fraction: float, message: str) -> None:
        nonlocal last
        now = time.monotonic()
        if now - last > 0.15 or fraction >= 1:
            last = now
            write_status(out, state="processing", progress=round(fraction, 3), message=message)

    try:
        from .step_reader import StepReadError
        try:
            from .analyze import analyze
            analyze(source, out, quality, progress)
        except StepReadError as error:
            write_status(out, state="error", progress=0, message=str(error))
            return 2
    except Exception as error:
        traceback.print_exc()
        write_status(out, state="error", progress=0, message=f"CAD processing failed: {error}")
        return 1
    write_status(out, state="ready", progress=1, message="Done")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
