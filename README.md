# meca500_ros2

Meca500 R4 path planning with ROS 2 Jazzy and MoveIt 2. **Simulation only**: offline mock
and the Meca500 controller's real-time simulation. Physical execution is out of scope.

Design baseline: [`docs/design.md`](docs/design.md).

## Setup

Requires only [Pixi](https://pixi.sh) on Linux x86-64. ROS, MoveIt, compilers and colcon
all come from the locked environment (`pixi.lock`); no system ROS install is used.

```bash
pixi install --locked   # resolve the exact locked environment
pixi run build          # colcon build --symlink-install
pixi run test           # build, then colcon test
pixi run lint           # ament linters (copyright, flake8, pep257, xmllint, lint_cmake)
pixi run check          # lint + test (offline gate)
```

`pixi run` / `pixi shell` automatically overlay `install/` once it has been built
(`scripts/activate.sh`).

## Packages

| Package | Role |
|---|---|
| `meca500_description` | Robot model (Xacro, meshes) |
| `meca500_moveit_config` | MoveIt configuration |
| `meca500_driver` | Python `FollowJointTrajectory` driver via `mecademicpy` |
| `meca500_bringup` | `mock.launch.py` / `simulation.launch.py` entry points |

## Status

Phase 4 of 8: live simulated feedback (offline tests and manual controller checks pass). The driver
publishes measured `/joint_states` from the controller's real-time simulation; RViz and
move_group follow it. No trajectory execution yet: Plan works, Execute does not.

```bash
pixi run build
pixi run ros2 launch meca500_bringup mock.launch.py              # with RViz
pixi run ros2 launch meca500_bringup mock.launch.py use_rviz:=false
# Controller simulation: driver + MoveIt + RViz. MecaPortal must be in monitoring mode.
pixi run ros2 launch meca500_bringup simulation.launch.py robot_ip:=192.168.0.100
pixi run ros2 launch meca500_bringup simulation.launch.py use_rviz:=false
pixi run ros2 topic hz /joint_states
pixi run ros2 topic echo /meca500/driver_state --qos-durability transient_local
```

Operating the controller simulation, startup refusals and what to do in MecaPortal:
[`docs/controller-simulation.md`](docs/controller-simulation.md).

Imported assets and their licenses: [`docs/provenance.md`](docs/provenance.md).

TODO(hosted-ci): run `pixi run check` on an approved CI runner. Not set up yet.

## License

BSD-3-Clause, see [`LICENSE`](LICENSE). Files imported from other projects keep their
original license notices (`meca500_description` is Apache-2.0).
