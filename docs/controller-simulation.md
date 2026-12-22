# Operating the controller simulation

How `simulation.launch.py` connects to the Meca500 controller, what it refuses to do, and what
the operator does in MecaPortal. Design references: D03, D04, D30, D31 and "Runtime behavior"
in [`design.md`](design.md).

**Physical motion is out of scope.** The driver activates the arm only after a fresh status
read, taken immediately before `ActivateRobot`, reports `MX_SIM_MODE_REAL_TIME`. It never
sends `DeactivateSim` or changes the persistent default simulation mode (`SetSimModeCfg`).
Neither ROS nor this driver is a safety-rated interlock.

## Tested versions

| | Version | Notes |
|---|---|---|
| Controller | Meca500 R4, firmware 11.3.3 | Firmware 11.3.3.12637; manual checks M1-M8 done (below) |
| `mecademicpy` | 3.0.3 (PyPI, `pixi.lock`) | API inspected in the installed package |
| Minimum firmware | 11.1.5 | Older firmware reports simulation only as on/off (legacy status): real-time and fast cannot be told apart, so startup is refused |

## Roles

- **Driver** (`meca500_driver`): the only control connection. Connects in control mode,
  asynchronous, without changing the controller clock (`set_rtc=DONT_SET_RTC`).
- **MecaPortal**: **monitoring mode** while the driver runs. The controller accepts one control
  connection; if MecaPortal holds it, the driver fails to connect.

## Startup sequence

1. Connect. Read firmware version, robot status and safety status. Nothing is changed yet.
2. Refuse (state `FAULT`, nothing changed) if any of the cases in the table below applies.
3. Enable the automatic connection watchdog (D31).
4. If simulation is off: `ActivateSim(MX_SIM_MODE_REAL_TIME)` and wait for confirmation.
   If real-time simulation is already on, it is accepted as is.
5. Fresh status and safety read: no error, no safety stop, mode exactly `REAL_TIME`.
6. `ActivateRobot`, `Home`, then `SetMonitoringInterval` (activation restores its default)
   and `SetRealTimeMonitoring(JointPos, JointVel)`.
7. Final verification: activated, homed, real-time simulation, watchdog enabled, no error,
   measured joint position and velocity enabled (`GetRealTimeMonitoring`), and two new
   measured samples received through the feedback path below. Then state `READY`.

Every wait is bounded by `meca500_driver/config/driver.yaml`. A failure after step 3 ends in
`FAULT`; the driver keeps the connection until shutdown, which then cleans up (below).

## Startup refusals and operator actions

| Driver log (`INITIALIZING -> FAULT: ...`) | Cause | Operator action, then restart the launch |
|---|---|---|
| `connect to <ip> (is MecaPortal in monitoring mode?)` | Wrong IP, network, or another client (e.g. MecaPortal) holds the control connection | Check IP and cable; in MecaPortal switch to monitoring mode |
| `controller error ... reset it in MecaPortal` | Controller in error | MecaPortal: control mode, read the error, reset it; back to monitoring mode |
| `safety stop active or awaiting reset (mask 0x...)` | Safety stop condition, including the one raised after a controller reboot or a dropped connection | Reset per the Meca500 manual (power supply reset / MecaPortal); back to monitoring mode |
| `robot is already activated` | Left activated by another session or by a driver that did not shut down cleanly | MecaPortal: control mode, deactivate; back to monitoring mode |
| `fast simulation is active` | Simulation enabled in fast mode | MecaPortal: control mode, deactivate the robot if needed, disable simulation (or switch to real-time simulation); back to monitoring mode |
| `firmware ... cannot report the simulation type` | Firmware older than 11.1.5 | Not supported |

The driver never resets errors or safety stops itself (D04).

## Shutdown sequence (Ctrl-C, SIGTERM)

1. `ClearMotion` and wait for it to be acknowledged (only if homed).
2. Verify stopped: fresh status reports end-of-block (not moving, queue empty).
3. `DeactivateRobot` and verify deactivated. Only a robot this driver activated is deactivated;
   after a refusal the driver leaves the controller as it found it.
4. Disable the connection watchdog, wait until a fresh status confirms it is off, then
   disconnect. Simulation stays enabled (D30).

Each step runs even if an earlier one failed. Problems are logged as `shutdown: ...` errors,
the final state is `DISCONNECTED` with "shutdown finished with problems", and the process exits
with code 1. If the connection was lost while activated, the stop is reported **unconfirmed**.
Normally shutdown takes well under a second. The driver waits at most 30 s for it; if that
is exceeded it exits with code 1 ("controller state unknown") and the controller's watchdog
takes over. The launch file allows 35 s before SIGTERM.

## Joint feedback (`/joint_states`)

The driver is the only `/joint_states` publisher in this mode; `robot_state_publisher` (the
only TF publisher), `move_group` and RViz consume it.

| | |
|---|---|
| Source | Measured joint position (code 2210, encoders) and velocity (2212), enabled with `SetRealTimeMonitoring`. Not the planner target (2200). |
| Units and order | `meca_axis_1..6` = controller J1..J6; degrees → rad, deg/s → rad/s. No wrapping (J6 can exceed ±360°). Effort empty. |
| When | Once per controller monitoring cycle (`monitoring_interval_s`, 10 ms), from the SDK's end-of-cycle callback, using the SDK's atomic per-cycle snapshot. |
| Published only if | position and velocity are both present in that cycle with the same controller timestamp, finite, and the timestamp is later than every earlier sample. Repeats, older or incomplete cycles are counted, never published. |
| `header.stamp` | ROS time when the driver processed the sample. The controller timestamp (µs since controller boot) has another origin and is not put in the message. |
| Freshness | Age = time since the last *new* sample arrived. Reading the cache never refreshes it. |
| Stale feed | No new sample for `stale_timeout_s` (0.25 s) while `READY`: `READY -> FAULT: stale feedback ...`. Nothing is sent to the controller (no motion exists in phase 4). A returning feed is published again but does not restore `READY`; restart the launch (`/meca500/reinitialize` comes in phase 6). |
| In `FAULT` | Genuinely new samples are still published (they are true measurements). |
| Statistics | Every 10 s: `feedback last 10 s: N new samples (R Hz on controller clock), G gaps (M cycles missed), repeated, out of order, incomplete, max arrival interval, age`. A gap is two new samples more than 1.5 intervals apart. |

Threads: the command worker alone sends commands; the SDK callback thread publishes; one
`SingleThreadedExecutor` runs the watchdog and statistics timers (design, "Concurrency and
recording", phase 4 amendment).

## Configuration

Precedence, lowest to highest (D28): `meca500_driver/config/driver.yaml` (timeouts,
monitoring, `stale_timeout_s`) < `meca500_bringup/config/simulation.yaml` (`robot_ip`,
`launch.use_rviz`) < launch arguments `robot_ip:=...`, `use_rviz:=true|false`. Values are
validated at startup (unknown keys, wrong types, invalid IP and out-of-range values stop the
launch or the node) and are read-only while it runs (D29).

`simulation.launch.py` starts the driver plus the shared `moveit_common.launch.py`
(`robot_state_publisher`, `move_group`, RViz unless disabled). No ros2_control nodes. Until
phase 5, RViz can plan but **Execute fails** (no trajectory action provider; `move_group` warns
about the missing controller action). This is expected.

## State topic

`/meca500/driver_state` (`std_msgs/msg/String`, reliable, transient-local, depth 1) carries the
state name: `DISCONNECTED`, `INITIALIZING`, `READY`, `FAULT` (`EXECUTING`, `CANCELLING` from
phase 5). The reason for each transition is in the driver log. Late subscribers must request
transient-local durability to receive the latest state:

```bash
pixi run ros2 topic echo /meca500/driver_state --qos-durability transient_local
```

## Phase 3 manual verification

Done 2026-12-21 on Meca500 R4, firmware 11.3.3.12637, `mecademicpy` 3.0.3, default YAML.
MecaPortal in monitoring mode.

| # | Setup | Command / action | Expected | Result |
|---|---|---|---|---|
| M1 | Deactivated, simulation off, no error | Launch | `READY`; real-time simulation on, robot activated and homed; arm does not move | Pass (`READY`, `sim: 1`); run began with simulation possibly already on, so the `ActivateSim` path is not separately confirmed |
| M2 | After M1 | Ctrl-C | `READY -> DISCONNECTED: shutdown complete`, exit 0; deactivated, simulation still on, no safety stop | Pass (the quick-Ctrl-C stop seen once, below, is fixed) |
| M3 | Real-time simulation already on | Launch, then Ctrl-C | `READY`, no `ActivateSim`; clean shutdown | Pass |
| M4 | Safety stop active (E-STOP pressed) | Launch | `FAULT: ... reset it in MecaPortal`; nothing activated; Ctrl-C exits 0 | Pass (`mask 0x1`); after RESET the driver reached `READY`. Controller reboot and controller-error cases not run |
| M5 | Robot activated in MecaPortal, then monitoring mode | Launch | `FAULT: robot is already activated`; robot left activated | Pass |
| M6 | Fast simulation, deactivated | Launch | `FAULT: fast simulation is active` | Pass |
| M7 | MecaPortal in control mode | Launch | `FAULT: connect ... monitoring mode?` | Pass |
| M8 | During startup | Ctrl-C | Startup stops between steps; robot deactivated; clean shutdown | Pass (aborted before `homing` and before `read real-time data`) |

Finding: after a fast Ctrl-C a "Control connection dropped" safety stop was seen once. Shutdown
now waits for the controller to report the watchdog off before disconnecting (step 4). Repeated
quick Ctrl-C and M8 runs afterwards showed no stop, so the unconfirmed disable was likely the
cause (not proven: the original stop was seen only once).

## Phase 4 manual verification

Done 2026-12-22 on Meca500 R4, firmware 11.3.3.12637, `mecademicpy` 3.0.3, default YAML,
sessions A–D in `log/manual/phase4/20261222-*` (local, not in Git).
Setup for all: MecaPortal in **monitoring mode**, controller deactivated, no error,
default YAML. Launch (unless stated otherwise):
`pixi run ros2 launch meca500_bringup simulation.launch.py robot_ip:=<ip>`.
Run the `ros2` commands in a second terminal in `~/meca500_ros2`.

| # | Setup | Command / action | Expected | Result |
|---|---|---|---|---|
| M9 | Fresh launch | Watch the driver log | `INITIALIZING -> READY`; RViz shows the arm (no TF errors in the RobotModel display). Within 10 s a statistics line: ~1000 new samples, ~100.0 Hz on controller clock, 0 gaps, 0 out of order, 0 incomplete, max arrival interval well below 250 ms | Pass (A): `READY` 0.2 s after connecting; statistics 1000 samples/10 s, 100.0 Hz, 0 gaps/repeats/incomplete in all 19 windows; max arrival interval 10.3–17.6 ms |
| M10 | READY | `pixi run ros2 topic info -v /joint_states` and `pixi run ros2 topic info -v /tf`; `pixi run ros2 node list` | Exactly one `/joint_states` publisher, `meca500_driver`; one `/tf` publisher, `robot_state_publisher`; no `controller_manager`, `joint_state_broadcaster` or `meca_arm_controller` | Pass (A, B): one publisher each (`meca500_driver`, `robot_state_publisher`); no mock nodes |
| M11 | READY | `pixi run ros2 topic echo --once /joint_states` | `name` = `meca_axis_1`..`meca_axis_6` in order; positions in rad (home ≈ 0); velocities ≈ 0; `effort: []` | Pass (A): order `meca_axis_1..6`; home 0.000 rad, velocity 0 |
| M12 | READY, 60 s | `pixi run ros2 topic hz /joint_states --window 1000` | average ≈ 100 Hz (record min/max/std dev); matches the driver's statistics lines | Pass (A, 60 s): 99.996 Hz, period min 8 ms / max 12 ms, std dev 0.15 ms; (B, 10 s) 99.994 Hz |
| M13 | READY | `pixi run ros2 topic delay /joint_states` (age of `header.stamp` when received) | a few ms, stable; no growth over 60 s | Pass (A): average delay < 1 ms (reported 0.000 s), std dev 0.04 ms, stable over 60 s |
| M14 | Before launch, MecaPortal **control** mode: enable simulation, confirm **real-time** simulation is on, *then* activate, home and move to J = (30, −20, 25, 40, 35, −50)°; deactivate; switch to monitoring mode | Launch; then `pixi run ros2 topic echo --once /joint_states \| pixi run python -c "import sys, math, yaml; m = yaml.safe_load(sys.stdin.read().split('---')[0]); print({n: round(math.degrees(p), 3) for n, p in zip(m['name'], m['position'])})"` | Printed degrees equal MecaPortal's joint values within 0.01° per joint; RViz model visually matches MecaPortal's 3D view (each joint bent the same way). If the driver instead shows home (all ≈ 0) after its activate+home, the simulated pose does not persist: record it; non-home comparison then waits for phase 5 | Pass (B): probe 30.000, −20.000, 25.000, 40.000, 35.000, −50.000° (exact); RViz matched MecaPortal (operator). Simulated pose survived deactivate → activate → home |
| M15 | READY, RViz | MotionPlanning panel: set a goal, **Plan** (do not press Execute) | Plan starts from the current pose shown in RViz; no "robot state not received" warnings. (Execute would fail: no action server until phase 5) | Pass (A): OMPL plan in 12.6 ms from the current pose; no robot-state warnings |
| M16 | READY | Ctrl-C | As M2: `READY -> DISCONNECTED: shutdown complete`, exit 0, no `FAULT: stale feedback` during shutdown | Pass (A, B): `READY -> DISCONNECTED: shutdown complete` in ~0.1 s; every process "finished cleanly" (no exit code −2) |
| M17 | `use_rviz:=false` | Launch, then Ctrl-C | No RViz window; otherwise as M9 | Pass (C): no RViz; `READY`, clean shutdown. Stopped after 10 s, before the first statistics line |

Exploratory session D: driver process frozen for 1 s (`kill -STOP`, `kill -CONT`).

- The controller closed the connection during the freeze (SDK: "TCP socket with the robot
  has been closed"), consistent with the 0.25 s connection watchdog (D31).
- On resume the watchdog logged `READY -> FAULT: stale feedback ... (last 1.021 s ago)`.
- The next statistics window showed 21 repeated, 4 gaps (21 cycles missed) and a max arrival
  interval of 1021.8 ms. The SDK's queued end-of-cycle callbacks re-read the same snapshot,
  and none of those repeats was published.
- Ctrl-C: `shutdown: connection lost while activated: stop and controller state unconfirmed`,
  `FAULT -> DISCONNECTED: shutdown finished with problems`, exit code 1. This is the
  designed "never infer a stop from silence" outcome; it could not deactivate because the
  controller had already dropped the connection.
- Finding for phase 6: the driver noticed the lost connection only through stale feedback.
  Detect it directly as well (the SDK's `on_disconnected` callback / `IsConnected`) and report
  it as a connection fault.

## Assumptions

Confirmed on firmware 11.3.3:

- The JSON status is sent and `simMode` distinguishes real-time (1) from fast (2) (M6).
- `RobotSafetyStatus.stop_mask` is populated and reports an active E-STOP (M4).
- `SetMonitoringInterval(0.01)` is accepted (every run reached `READY`).
- Simulation persists across disconnection (M3 and later runs).
- `SetRealTimeMonitoring(JointPos, JointVel)` is applied and `GetRealTimeMonitoring` reports it
  after homing (every phase 4 run reached `READY`); measured samples arrive every 10 ms with no
  gaps over 3+ minutes (M9, M12).
- The URDF joint zeros and directions match Mecademic's, for a pose with every joint distinct
  (M14).
- A simulated pose set in MecaPortal survives deactivate → activate → home (M14).
- The connection watchdog closes the connection when the driver stalls for 1 s (session D).

Still unverified:

- That measured joint position/velocity (2210/2212) follow the simulated motion in real-time
  simulation (manual: "hardware is simulated"; not stated for encoder data). Stationary in
  phase 4, so target and measured agree trivially; checked with motion in phase 5.
- That enabling `SetRealTimeMonitoring` (controller-wide, until reboot, not restored at
  shutdown) does not affect MecaPortal's monitoring display.
- That the confirmed watchdog disable is what prevents the connection-dropped stop (above).
- That `stop_mask` covers the post-reboot reset condition (reboot not tested).
- End-of-block after `ClearMotion` indicates "stopped" (no motion in phase 3, so trivially
  true here; revisited with motion in phases 5 and 6).
