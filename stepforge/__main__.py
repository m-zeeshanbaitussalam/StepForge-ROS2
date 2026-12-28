"""Command line, for scripts and for people who do not need the interface.

    python -m stepforge serve                         start the app
    python -m stepforge inspect robot.step            list links and the evidence for joints
    python -m stepforge convert robot.step --to out   write a package; joints stay fixed placeholders
"""
from __future__ import annotations

import argparse
import json
import sys
import tempfile
from pathlib import Path

from . import __version__


def _load(path: Path, folder: Path, quality: str):
    from .cad.analyze import analyze
    from .core.project import Project

    if not path.is_file():
        raise SystemExit(f"File not found: {path}")
    analyze(path, folder, quality)
    (folder / "meta.json").write_text(json.dumps({"name": path.name}), encoding="utf-8")
    return Project(folder)


def _inspect(project) -> None:
    state = project.state()
    name = {k["id"]: k["name"] for k in state["model"]["links"]}
    print(f"{len(state['components'])} parts, {len(name)} links\n")
    for link in state["model"]["links"]:
        body = state["inertials"][link["id"]]
        mass = f"{body['mass']:.3f} kg" if "mass" in body else "mass unknown"
        print(f"  {link['name']}: {len(link['components'])} part(s), {mass}")
    print("\nPossible joints. The STEP file does not say which ones move.")
    for pair in state["connections"]:
        print(f"  {name[pair['a']]} and {name[pair['b']]}: {pair['text']}")
        for axis in pair["axes"][:4]:
            point = ", ".join(f"{v * 1000:.1f}" for v in axis["origin"])
            print(f"      diameter {axis['radius'] * 2000:.1f} mm through ({point}) mm, "
                  f"direction {' '.join(f'{v:g}' for v in axis['axis'])}")


def _convert(project, options) -> None:
    from .core.package import build

    project.model["distro"] = options.distro
    project.model["ros2Control"] = getattr(options, "ros2_control", False)
    options.to.mkdir(parents=True, exist_ok=True)
    text = project.urdf()
    target = options.to / f"{project.model['package']}_{options.distro}.zip"
    build(project.scene, project.model, text, target)
    print(f"Wrote {target}")
    for issue in project.check(text):
        if issue["level"] != "info":
            print(f"  {issue['level']}: {issue['message']}")


def main() -> int:
    parser = argparse.ArgumentParser(prog="python -m stepforge", description=__doc__.split("\n\n")[0])
    parser.add_argument("--version", action="version", version=f"StepForge-ROS2 {__version__}")
    commands = parser.add_subparsers(dest="command", required=True)
    serve = commands.add_parser("serve", help="start the app")
    serve.add_argument("--port", type=int, default=8000)
    for name, text in (("inspect", "list links and the evidence for joints"), ("convert", "write a ROS 2 package")):
        command = commands.add_parser(name, help=text)
        command.add_argument("file", type=Path)
        command.add_argument("--quality", choices=("low", "medium", "high"), default="medium")
        if name == "convert":
            command.add_argument("--distro", choices=("humble", "jazzy"), default="humble")
            command.add_argument("--ros2-control", action="store_true", help="include ros2_control hardware interfaces")
            command.add_argument("--to", type=Path, default=Path("."))
    options = parser.parse_args()

    if options.command == "serve":
        import uvicorn

        uvicorn.run("stepforge.api.app:app", host="127.0.0.1", port=options.port, log_level="warning")
        return 0
    from .cad.step_reader import StepReadError

    with tempfile.TemporaryDirectory() as folder:
        try:
            project = _load(options.file, Path(folder), options.quality)
        except StepReadError as error:
            print(error, file=sys.stderr)
            return 2
        if options.command == "inspect":
            _inspect(project)
        else:
            _convert(project, options)
    return 0


if __name__ == "__main__":
    sys.exit(main())
