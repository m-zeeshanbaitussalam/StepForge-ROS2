"""Build the ROS 2 description package, for Humble or Jazzy."""
from __future__ import annotations

import zipfile
from pathlib import Path
from xml.sax.saxutils import escape, quoteattr

import numpy as np

from . import physics
from .math3d import fmt, fmt_vec
from .meshes import build_mesh, mesh_files
from .model import link_by_id, link_poses
from .scene import Scene
from .urdf import ordered_joints, parse

# What differs between the supported ROS 2 versions. The URDF and the meshes are the same for all.
RELEASES = {
    "humble": {"name": "Humble", "ubuntu": "22.04", "gazebo": "Fortress",
               "paths": ("IGN_GAZEBO_RESOURCE_PATH", "GZ_SIM_RESOURCE_PATH")},
    "jazzy": {"name": "Jazzy", "ubuntu": "24.04", "gazebo": "Harmonic", "paths": ("GZ_SIM_RESOURCE_PATH",)},
}


def _package_xml(model: dict, simulation: bool) -> str:
    gazebo = "\n  <exec_depend>ros_gz_sim</exec_depend>" if simulation else ""
    ros2_ctrl = (
        "\n  <exec_depend>ros2_control</exec_depend>\n  <exec_depend>ros2_controllers</exec_depend>"
        if model.get("ros2Control")
        else ""
    )
    person = model["maintainer"]
    return f"""<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>{model['package']}</name>
  <version>0.1.0</version>
  <description>URDF description of {escape(model['robot'])}, converted from a STEP assembly for ROS 2 {RELEASES[model['distro']]['name']}</description>
  <maintainer email={quoteattr(person['email'] or 'you@example.com')}>{escape(person['name'] or 'Your Name')}</maintainer>
  <license>{model['license'] or 'TODO: License declaration'}</license>

  <buildtool_depend>ament_cmake</buildtool_depend>

  <exec_depend>joint_state_publisher_gui</exec_depend>
  <exec_depend>launch_ros</exec_depend>
  <exec_depend>robot_state_publisher</exec_depend>{gazebo}{ros2_ctrl}
  <exec_depend>rviz2</exec_depend>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
"""


def _cmake(model: dict) -> str:
    dirs = "config launch meshes rviz urdf" if model.get("ros2Control") else "launch meshes rviz urdf"
    return f"""cmake_minimum_required(VERSION 3.8)
project({model['package']})

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY {dirs}
  DESTINATION share/${{PROJECT_NAME}}
)

ament_package()
"""


def _controllers_yaml(model: dict) -> str:
    moving = [j["name"] for j in ordered_joints(model) if j["type"] != "fixed"]
    joint_lines = "\n".join(f"      - {name}" for name in moving) if moving else "      []"
    return f"""controller_manager:
  ros__parameters:
    update_rate: 100

    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster

    joint_trajectory_controller:
      type: joint_trajectory_controller/JointTrajectoryController

joint_trajectory_controller:
  ros__parameters:
    joints:
{joint_lines}
    command_interfaces:
      - position
    state_interfaces:
      - position
      - velocity
"""


def _launch(model: dict) -> str:
    return f'''"""Show the robot in RViz with sliders for its joints."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("{model['package']}"))
    robot_description = (share / "urdf" / "robot.urdf").read_text(encoding="utf-8")
    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{{"robot_description": robot_description}}],
        ),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(share / "rviz" / "display.rviz")]),
    ])
'''


def _gazebo(model: dict, lift: float) -> str:
    release = RELEASES[model["distro"]]
    names = ", ".join(f'"{n}"' for n in release["paths"]) + ("," if len(release["paths"]) == 1 else "")
    return f'''"""Drop the robot into an empty Gazebo {release['gazebo']} world, on ROS 2 {release['name']}.

The joints have no motors here: they move freely under gravity until you add
controllers, for example with ros2_control.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("{model['package']}"))
    robot_description = (share / "urdf" / "robot.urdf").read_text(encoding="utf-8")
    simulator = Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py"
    # Gazebo looks for package:// meshes in these folders.
    paths = [
        SetEnvironmentVariable(name, os.pathsep.join(filter(None, [str(share.parent), os.environ.get(name)])))
        for name in ({names})
    ]
    return LaunchDescription([
        DeclareLaunchArgument("gz_args", default_value="-r empty.sdf", description="Arguments for Gazebo"),
        *paths,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(simulator)),
            launch_arguments={{"gz_args": LaunchConfiguration("gz_args")}}.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{{"robot_description": robot_description, "use_sim_time": True}}],
        ),
        # The robot starts just above the ground.
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=["-topic", "robot_description", "-name", "{model['robot']}", "-z", "{fmt(lift)}"],
        ),
    ])
'''


def _rviz(fixed_frame: str, size: float) -> str:
    return f"""Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/Grid
      Name: Grid
      Enabled: true
      Cell Size: {fmt(max(0.05, round(size / 4, 2)))}
      Plane Cell Count: 10
    - Class: rviz_default_plugins/RobotModel
      Name: RobotModel
      Enabled: true
      Visual Enabled: true
      Collision Enabled: false
      Description Source: Topic
      Description Topic:
        Value: /robot_description
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
    - Class: rviz_default_plugins/TF
      Name: TF
      Enabled: true
      Marker Scale: {fmt(round(max(0.05, size * 0.6), 3))}
  Global Options:
    Fixed Frame: {fixed_frame}
    Frame Rate: 30
  Tools:
    - Class: rviz_default_plugins/MoveCamera
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Name: Current View
      Distance: {fmt(round(size * 2.4, 3))}
      Pitch: 0.45
      Yaw: 0.8
      Focal Point:
        X: 0
        Y: 0
        Z: {fmt(round(size * 0.35, 3))}
Window Geometry:
  Width: 1280
  Height: 800
"""


def _readme(scene: Scene, model: dict, simulation: bool) -> str:
    release = RELEASES[model["distro"]]
    poses = link_poses(model)
    name = {k["id"]: k["name"] for k in model["links"]}
    lines = [
        f"# {model['package']}", "",
        f"ROS 2 {release['name']} description of `{model['robot']}`, converted from `{scene.analysis.get('source', scene.analysis['file'])}`.", "",
        f"Made for ROS 2 {release['name']} (Ubuntu {release['ubuntu']}) and Gazebo {release['gazebo']}. "
        "Choose another version in the converter and export again if you need one.", "",
        "## Use", "", "```bash", f"source /opt/ros/{model['distro']}/setup.bash", "# from the src folder of your workspace, after copying this package there",
        "cd ..", "rosdep install --from-paths src --ignore-src -y", f"colcon build --packages-select {model['package']}",
        "source install/setup.bash", f"ros2 launch {model['package']} display.launch.py", "```", "",
        *([f"In Gazebo: `ros2 launch {model['package']} gazebo.launch.py`. The joints move freely until you add "
           "controllers, for example with ros2_control.", ""] if simulation else
          ["There is no Gazebo launch file yet, because some links have no mass. "
           "Give every link a material or a mass and export again.", ""]),
        "## Joints", "", "| Joint | Type | Parent | Child | Axis (robot frame) | Limits | Status |",
        "|---|---|---|---|---|---|---|",
    ]
    for joint in ordered_joints(model):
        limit = joint["limit"]
        span = "" if joint["type"] in ("fixed", "continuous") or limit["lower"] is None or limit["upper"] is None \
            else f"{fmt(limit['lower'])} to {fmt(limit['upper'])} {'m' if joint['type'] == 'prismatic' else 'rad'}"
        axis = fmt_vec(joint["axis"]) if joint["axis"] and joint["type"] != "fixed" else ""
        lines.append(f"| {joint['name']} | {joint['type']} | {name[joint['parent']]} | {name[joint['child']]} | "
                     f"{axis} | {span} | {'confirmed' if joint['confirmed'] else '**placeholder**'} |")
    lines += ["", "## Links", "", "| Link | Mass (kg) | Where the mass comes from | Collision |", "|---|---|---|---|"]
    sources = {"step": "densities in the STEP file", "user": "densities chosen by the user",
               "manual": "typed by the user", "mass": "total mass typed by the user"}
    assumptions = []
    for link in model["links"]:
        body = physics.link_inertial(scene, model, link, poses[link["id"]])
        if "missing" in body:
            why = "unknown density" if body["missing"] == "no_density" else "not a closed solid"
            lines.append(f"| {link['name']} | none | {why}, so no `<inertial>` | {link['collision']} |")
            assumptions.append(f"`{link['name']}` has no `<inertial>` because of: {why}. "
                               "A physics simulator needs one.")
        else:
            lines.append(f"| {link['name']} | {body['mass']:.4g} | {sources[body['source']]} | {link['collision']} |")
            if body["assumption"]:
                assumptions.append(f"`{link['name']}`: {body['assumption']}.")
    if not model["rootConfirmed"] and len(model["links"]) > 1:
        assumptions.append(f"`{name[model['root']]}` was assumed to be the base link.")
    for joint in ordered_joints(model):
        if not joint["confirmed"]:
            assumptions.append(f"`{joint['name']}` is a fixed placeholder. The STEP file does not define this joint.")
    if any(k["collision"] in ("hull", "hulls") for k in model["links"]):
        assumptions.append("Collision shapes marked `hull` or `hulls` are convex: they fill concave areas and holes.")
    if model["override"]:
        assumptions.append("The URDF was edited by hand. The tables above may not show every manual change.")
    lines += ["", "## Assumptions and open points", ""]
    lines += [f"- {a}" for a in assumptions] or ["None."]
    lines += ["", "## Conventions", "",
              "- Metres, kilograms, radians. Meshes are already in metres, so no scale is needed.",
              "- The base link frame is the robot frame, with Z up. Each other link frame is its joint frame.",
              "- Mesh vertices are in the robot frame; the `<visual>` origin brings them into the link frame.", ""]
    return "\n".join(lines)


def build(scene: Scene, model: dict, urdf: str, target: Path) -> None:
    root = parse(urdf)
    children = {j.find("child").get("link") for j in root.findall("joint") if j.find("child") is not None}
    fixed_frame = next((k.get("name") for k in root.findall("link") if k.get("name") not in children), None)
    if not fixed_frame:
        raise ValueError("URDF has no unattached base link.")
    boxes = np.array([scene.box(c, model["frame"]) for c in scene.components])
    size = float(np.linalg.norm(boxes[:, 1].max(0) - boxes[:, 0].min(0)))
    top = model["package"]
    poses = link_poses(model)
    simulation = all("missing" not in physics.link_inertial(scene, model, k, poses[k["id"]]) for k in model["links"])
    lift = round(0.005 - float(boxes[:, 0, 2].min()), 4)
    with zipfile.ZipFile(target, "w", zipfile.ZIP_DEFLATED, compresslevel=5) as archive:
        archive.writestr(f"{top}/urdf/robot.urdf", urdf)
        for filename, (link, kind) in mesh_files(model).items():
            archive.writestr(f"{top}/meshes/{filename}", build_mesh(scene, model, link_by_id(model, link), kind))
        archive.writestr(f"{top}/package.xml", _package_xml(model, simulation))
        archive.writestr(f"{top}/CMakeLists.txt", _cmake(model))
        archive.writestr(f"{top}/README.md", _readme(scene, model, simulation))
        archive.writestr(f"{top}/launch/display.launch.py", _launch(model))
        if simulation:
            archive.writestr(f"{top}/launch/gazebo.launch.py", _gazebo(model, lift))
        if model.get("ros2Control"):
            archive.writestr(f"{top}/config/controllers.yaml", _controllers_yaml(model))
        archive.writestr(f"{top}/rviz/display.rviz", _rviz(fixed_frame, size))
