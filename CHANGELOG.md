# Changelog

## 2.1.0

- "Put the robot on the ground": when the CAD origin leaves the robot in mid-air, the 3D view says so and fixes it with one click. The wheels, not the body, touch the ground.
- Gazebo starts such a robot on the ground instead of dropping it.

## 2.0.0

The project is now called **urdfit** and has its own look.

- New blueprint interface: the robot is shown as a technical drawing, with a title block for size, mass and joints. "CAD colours" brings back the original colours.
- The start page shows the example robot as an engineering drawing, computed from its STEP file.
- Command line: `inspect`, `convert` and `serve`.
- The Python package is `urdfit` instead of `backend`. Storage, settings and routes are separate files.
- Projects from version 1 still open: copy the `data` folder. Settings that start with `STEP2URDF_` still work.

## 1.4.0

- The material menu shows the material that is set. It used to jump back to "Choose a material".
- A measured mass now works for parts that are only surfaces in the CAD. It was ignored without a message.
- Parts made of surfaces can use their filled outer shape as an estimate, after you accept it. The URDF marks it as an assumption.
- Loose faces that enclose a volume are closed automatically during the import.

## 1.3.0

- "URDF file" button: download only the URDF text, named after the chosen ROS 2 version.

## 1.2.0

- Choice between ROS 2 Humble and Jazzy next to the export button. It sets the Gazebo paths and the instructions in the package. The URDF and meshes are the same for both.
- Package settings (ROS 2 version, license, maintainer) no longer replace URDF text that you edited by hand.

## 1.1.0

**Added**
- Gazebo launch file in the exported package, when every link has a mass. Tested with Gazebo Fortress on ROS 2 Humble.
- Repeated warnings are grouped, explained and can be solved in the export window.
- License choice for the exported package.
- Tests for the interface in a real browser, and automatic tests on Windows, macOS and Linux.

**Fixed**
- The export window showed only the first 12 warnings and could hide unconfirmed joints.
- Malformed requests could crash the server, and one could make a project impossible to open.
- Other websites open in the same browser could send commands to the app.
- Link names kept file endings, such as `Motor_mount_N20_stp`.
- `start.bat` failed when a newer, unsupported Python was also installed.
- Starting the app twice opened a second server. It now opens the running one.
- Graphics memory grew with every edit.
- A drawing error left a blank page. It now offers to reload.

## 1.0.0

First version.
