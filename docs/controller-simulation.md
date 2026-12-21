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
6. `ActivateRobot`, `Home`, then `SetMonitoringInterval` (activation restores its default).
7. Final verification: activated, homed, real-time simulation, watchdog enabled, no error, and
   a controller real-time timestamp that advances. Then state `READY`.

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

## Configuration

Precedence, lowest to highest (D28): `meca500_driver/config/driver.yaml` (timeouts,
monitoring) < `meca500_bringup/config/simulation.yaml` (`robot_ip`) < launch argument
`robot_ip:=...`. Values are validated at startup (unknown keys, wrong types, invalid IP and
out-of-range values stop the node) and are read-only while it runs (D29).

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

## Assumptions

Confirmed on firmware 11.3.3:

- The JSON status is sent and `simMode` distinguishes real-time (1) from fast (2) (M6).
- `RobotSafetyStatus.stop_mask` is populated and reports an active E-STOP (M4).
- `SetMonitoringInterval(0.01)` is accepted (every run reached `READY`).
- Simulation persists across disconnection (M3 and later runs).

Still unverified:

- That the confirmed watchdog disable is what prevents the connection-dropped stop (above).
- That `stop_mask` covers the post-reboot reset condition (reboot not tested).
- End-of-block after `ClearMotion` indicates "stopped" (no motion in phase 3, so trivially
  true here; revisited with motion in phases 5 and 6).
