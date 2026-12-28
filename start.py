"""Start StepForge-ROS2:  python start.py

The first run creates a private Python environment (.venv) and installs the
CAD kernel and the server into it. This needs an internet connection once.
"""
from __future__ import annotations

import argparse
import hashlib
import os
import socket
import subprocess
import sys
import threading
import time
import urllib.request
import webbrowser
from pathlib import Path

ROOT = Path(__file__).resolve().parent
VENV = ROOT / ".venv"
PYTHON = VENV / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
STAMP = VENV / "installed.txt"


def prepare() -> None:
    wanted = hashlib.sha256((ROOT / "requirements.txt").read_bytes()).hexdigest()
    if PYTHON.exists() and STAMP.exists() and STAMP.read_text() == wanted:
        return
    print("First start: installing the CAD kernel and the server. This can take a few minutes.", flush=True)
    if not PYTHON.exists():
        try:
            subprocess.run([sys.executable, "-m", "venv", str(VENV)], check=True)
        except subprocess.CalledProcessError:
            sys.exit("Could not create the environment. On Ubuntu run: sudo apt install python3-venv")
    if subprocess.run([str(PYTHON), "-m", "pip", "install", "--disable-pip-version-check", "-r",
                       str(ROOT / "requirements.txt")]).returncode:
        sys.exit("The installation failed. Check the internet connection and the messages above, then try again.")
    STAMP.write_text(wanted)


def free_port(first: int) -> int:
    for port in range(first, first + 20):
        with socket.socket() as probe:
            if probe.connect_ex(("127.0.0.1", port)) != 0:
                return port
    sys.exit(f"Ports {first} to {first + 19} are all in use.")


def already_running(port: int) -> bool:
    try:
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        with opener.open(f"http://127.0.0.1:{port}/api/health", timeout=2) as reply:
            return b"stepforge" in reply.read(200)
    except OSError:
        return False


def open_when_ready(url: str) -> None:
    for _ in range(120):
        try:
            urllib.request.build_opener(urllib.request.ProxyHandler({})).open(url, timeout=1)
            webbrowser.open(url)
            return
        except OSError:
            time.sleep(0.5)


def main() -> None:
    if not (3, 10) <= sys.version_info[:2] <= (3, 14) or sys.maxsize < 2**32:
        sys.exit(f"Python 3.10 to 3.14 (64-bit) is required. This is {sys.version.split()[0]}.\n"
                 "Several versions can be installed side by side: https://www.python.org/downloads/")
    options = argparse.ArgumentParser(description="StepForge-ROS2, from STEP to ROS 2 URDF")
    options.add_argument("--port", type=int, default=8000)
    options.add_argument("--no-browser", action="store_true")
    choice = options.parse_args()
    prepare()
    if already_running(choice.port):
        print(f"StepForge-ROS2 is already running: http://127.0.0.1:{choice.port}")
        if not choice.no_browser:
            webbrowser.open(f"http://127.0.0.1:{choice.port}")
        return
    port = free_port(choice.port)
    url = f"http://127.0.0.1:{port}"
    if not choice.no_browser:
        threading.Thread(target=open_when_ready, args=(url,), daemon=True).start()
    print(f"\nStepForge-ROS2: {url}\nPress Ctrl+C to stop.\n", flush=True)
    try:
        subprocess.run([str(PYTHON), "-m", "stepforge", "serve", "--port", str(port)], cwd=ROOT)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
