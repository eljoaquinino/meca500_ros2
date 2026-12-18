# Provenance of imported files

Design D25: this repository has fresh history. The fork is a reference and import source only.

## Source

| | |
|---|---|
| Fork | https://github.com/eljoaquinino/mecademic-ros, commit `184bf74c78c8cb20e40f2e76ab5b013766f8ee01` (2026-12-14, "Add Jazzy MoveIt config (Setup Assistant) with mock hardware and fixes") |
| Upstream | https://github.com/maximeriera/mecademic-ros (Maxime Riera, Apache-2.0). Upstream changes are reviewed manually, never merged. |

## Imported into `meca500_description` (Apache-2.0)

Imported from `meca500_description/` in the fork. Package metadata and the fork's `LICENSE`
(unfilled Apache-2.0 template; no copyright holder is named upstream) are kept with the package.

| File | Changes |
|---|---|
| `urdf/meca500_macro.xacro` | none |
| `urdf/meca500.urdf.xacro` | removed the include of `meca500.ros2_control.xacro` and the commented-out hardware block (dangling reference to the excluded C++ plugin); added a modification notice |
| `meshes/link_0..6.dae` | none (Onshape exports, 30 MB total) |
| `rviz/view_robot.rviz` | none |
| `launch/view_robot.launch.py` | behavior unchanged; added license header, docstrings, single quotes, line length (ament linters) |

Not imported: `urdf/meca500.urdf` (verified equivalent to the Xacro output: identical in order,
ignoring only the `ros2_control` block of the excluded plugin), `urdf/meca500.ros2_control.xacro`,
`usd/`.

**Open: mesh terms.** The meshes carry no per-file license. They are treated as Apache-2.0
because the fork and upstream declare the package so. Not independently verified. Check before
redistributing outside this project.

**Open: copyright holder.** Upstream names none, so headers read "The mecademic-ros contributors"
(2026) plus our modifications.

## Imported into `meca500_moveit_config` (BSD-3-Clause)

From `meca500_r4_moveit_config/` in the fork (generated with the MoveIt Setup Assistant by the
repository owner), renamed to `meca500_moveit_config`. The robot name `Meca500_R4` and the
`Meca500_R4.*` file names are kept because `MoveItConfigsBuilder` derives them from it.

| File | Changes |
|---|---|
| `config/*` (10 files), `.setup_assistant` | none |
| `launch/{rsp,move_group,moveit_rviz,spawn_controllers,static_virtual_joint_tfs,setup_assistant}.launch.py` | package name updated; header, docstring, style (linters) |
| `package.xml`, `CMakeLists.txt` | rewritten: trimmed dependencies, added explicit controller/hardware packages, removed `warehouse_ros_mongo` and `joint_state_publisher*` |

Not imported: `launch/demo.launch.py` (replaced by `meca500_bringup/mock.launch.py`, D27) and
`launch/warehouse_db.launch.py` (database out of scope; mongo not in the locked environment).

## Excluded entirely (design: selective import)

`meca500_hardware/` (C++ plugin), the old `meca500_moveit_config/`, `meca500_bringup/`,
`.devcontainer/`, USD assets.

## Unverified assumptions

- Joint limits and velocities in the model are as imported; they have not been compared with the
  Mecademic Meca500 R4 datasheet.
- Collision geometry (boxes/cylinders) and the SRDF disabled-collision pairs are as generated;
  they have not been reviewed for planning quality.
- `joint_limits.yaml` keeps the Setup Assistant defaults (acceleration 1.0 rad/s², default
  velocity/acceleration scaling 0.1). They are a baseline, not tuned values.
