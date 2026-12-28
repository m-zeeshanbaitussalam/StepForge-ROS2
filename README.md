# StepForge-ROS2

[![CI](https://github.com/m-zeeshanbaitussalam/StepForge-ROS2/actions/workflows/test.yml/badge.svg)](https://github.com/m-zeeshanbaitussalam/StepForge-ROS2/actions/workflows/test.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Python 3.10-3.14](https://img.shields.io/badge/Python-3.10%E2%80%933.14-3776AB.svg)](pyproject.toml)
[![ROS 2 Humble & Jazzy](https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy-22314E.svg)](#exporting-for-ros-2--gazebo)

**Deterministic STEP CAD assembly to ROS 2 (`Humble` & `Jazzy`) URDF, oriented collision geometry, exact inertia & `ros2_control` builder.**

Architected & hardened by **[Muhammad Zeeshan](https://github.com/m-zeeshanbaitussalam)** *(derived under MIT from upstream [`fedijbari/urdfit`](https://github.com/fedijbari/urdfit) — see [`NOTICE.md`](NOTICE.md))*.

<p align="center">
  <img src="docs/social_preview.png" alt="StepForge-ROS2 Architecture Preview" width="100%" />
</p>

---

## Key Architectural Upgrades in StepForge-ROS2

1. **PCA-Oriented Minimum-Volume Cylinder Collisions (`stepforge/core/meshes.py` & `urdf.py`)**
   - Replaces legacy axis-aligned-only `(X/Y/Z)` bounding cylinder fitting with **SVD/PCA principal-axis + orthogonal frame search**, writing full `<origin xyz="..." rpy="..."/>` orientations into URDF `<collision>` elements.
   - Eliminates severe bounding-volume inflation on diagonal/tilted robot links (reducing `45°`-tilted cylindrical limb collision bloat from **`10.1×`** down to **`~1.00×`**).
2. **Bounded CAD Worker Pool, Timeouts & Disk Retention (`stepforge/api/store.py`, `app.py`, `config.py`)**
   - Enforces configurable max concurrent Open CASCADE workers (`STEPFORGE_MAX_WORKERS=2`, returning HTTP `429` + `Retry-After: 5` when saturated) to prevent multi-GB upload OOM crashes.
   - Enforces per-job timeout watchdogs (`STEPFORGE_WORKER_TIMEOUT=600`) and TTL cleanup for both abandoned and expired completed projects (`STEPFORGE_RETENTION_DAYS=30`).
3. **One-Click `ros2_control` Hardware & `controllers.yaml` Export (`stepforge/core/package.py`, `urdf.py`)**
   - Generates standard `<ros2_control type="system">` blocks (`ign_ros2_control/IgnitionSystem` on Humble, `gz_ros2_control/GazeboSimSystem` on Jazzy) plus `config/controllers.yaml` (`joint_state_broadcaster` + `joint_trajectory_controller`) via CLI `--ros2-control` or UI Settings.
4. **Installable Python Package & Clean Naming (`pyproject.toml`, `stepforge/cad/step_reader.py`)**
   - Adds proper `pyproject.toml` (`pip install -e .` / `stepforge` console entry point) and filters unhelpful OCCT translator strings (`Open CASCADE STEP translator ...`) cleanly from generated link/robot identifiers.
5. **Rebuilt Aerospace-Cobalt Web Workspace (`frontend/`)**
   - Updated UI (`Settings.tsx` `ros2_control` toggle, brand reticle, Three.js interactive shaft/bore picking, CodeMirror live URDF editor) built cleanly via Vite 8 + TypeScript 7.

---

## Quick Start

Requires 64-bit **Python `3.10–3.14`**.

```bash
# Option 1: Standalone launcher (creates .venv and starts local server on 127.0.0.1:8000)
python start.py          # Windows: double-click start.bat

# Option 2: Editable install + CLI
pip install -r requirements.txt
pip install --no-deps -e .
stepforge serve
stepforge inspect examples/demo_arm.step
stepforge convert examples/demo_arm.step --distro jazzy --ros2-control --to out/
```

---

## Exporting for ROS 2 & Gazebo

```bash
cd ~/ros2_ws/src && unzip robot_description_jazzy.zip && cd ..
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select robot_description && source install/setup.bash
ros2 launch robot_description display.launch.py      # RViz + joint state sliders
ros2 launch robot_description gazebo.launch.py       # Gazebo (when all links have mass)
```

---

## Development & Verification

```bash
pip install -r requirements-dev.txt
pip install --no-deps -e .
python -m pytest tests -v
cd frontend && npm ci && npm run build
```

All exported metrics, contact axes, inertia tensors, and assumptions stay strictly grounded in exact Open CASCADE solids and explicit user inputs (`ASSUMPTION` tags remain visible wherever STEP geometry omits materials, closed solids, or joint kinematics).

## License & Attribution

Released under the **[MIT License](LICENSE)**, preserving original upstream MIT copyrights (`Copyright (c) 2026 urdfit contributors`) alongside `Copyright (c) 2026 Muhammad Zeeshan`. See [`NOTICE.md`](NOTICE.md) for upstream and dependency attributions.
