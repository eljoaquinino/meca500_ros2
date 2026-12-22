# Meca500 path planning with ROS 2 and MoveIt 2

**Design baseline · 17 December 2026 · Simulation only**  
Target workspace `~/meca500_ros2/` · Ubuntu 26.04 · ROS 2 Jazzy via Pixi and RoboStack · Meca500 R4

**Goal.** Set a target in RViz, plan with MoveIt, and execute the plan in the Meca500 controller’s real-time simulation. RViz and MecaPortal should show the same simulated arm. Record enough data to explain any difference between the planned and executed motion.

The existing mock demo works. The controller integration described here has yet to be implemented or tested. The 39 decisions below capture the agreed design. D01 supersedes the original preference for untimed execution. D39 records the final agreement on implementation phases. Suggested details and open checks are identified separately.

[Execution architecture](#execution-architecture) · [Decision record](#decision-record) · [Runtime behavior](#runtime-behavior) · [Workspace](#workspace) · [Implementation plan](#implementation-plan) · [Deferred work](#deferred-work) · [References](#references)

## Execution architecture

The user verified visualization, interactive target placement, planning and mock execution in the original demo. The new workspace preserves this offline baseline. In controller simulation, the Python driver owns the control connection. MecaPortal connects independently in **monitoring** mode. It displays what the controller executes. The RViz planning animation is a preview. The current robot display must follow feedback.

```mermaid
flowchart TD
    R[RViz] -->|Plan or execute| M[MoveIt move_group]
    M -->|FollowJointTrajectory| A{Selected launch mode}
    A -->|Mock| J[Joint Trajectory Controller]
    A -->|Controller simulation| P[Python driver]
    J --> H[GenericSystem mock hardware]
    H --> B[Joint State Broadcaster]
    P -->|mecademicpy commands| S[Meca500 real-time simulation]
    S -->|Monitoring stream| P
    S -->|Monitor only| V[MecaPortal]
    B --> T["/joint_states"]
    P --> T
    T --> M
    T --> F[Robot State Publisher]
    F -->|TF| R
```

The launch file selects one branch before startup. The diamond represents a configuration choice. There is no runtime router. Exactly one provider serves the arm action and one publishes the arm joint states. TF carries the coordinate transforms that place each link in RViz.

### Why bypass ros2_control in controller simulation?

In the current demo, the controller manager runs a 100 Hz read–update–write loop. The Joint Trajectory Controller receives a complete timed goal, interpolates it and produces position targets every 10 ms. The mock hardware mirrors position commands into state. The Joint State Broadcaster publishes the resulting joint states. This tests the ROS pipeline without reproducing Mecademic’s motion behavior.

Replacing just that hardware plugin would give it instantaneous targets. Our chosen execution strategy needs the **whole trajectory** so it can translate each original time interval into a queued Mecademic movement. A conventional Jazzy hardware plugin would also introduce C++ and an integration boundary with Python. The upstream C++ driver streams `MoveJointsVel`. Our Python action server instead receives MoveIt’s existing goal directly.

| Capability | Consequence of the Python path |
|---|---|
| Planning, kinematics, scene, collision checks and RViz | Retained. MoveIt still owns planning. Its collision checks apply to the planned path. Blending may change the executed path. |
| Trajectory interpolation | Mecademic generates motion between joint targets. MoveIt velocities and accelerations remain reference data. Matching timestamps and derivatives exactly is unproven. |
| Standard action server | We implement validation, feedback, cancellation, terminal results, tolerance handling, timeouts and rejection of overlapping goals. |
| Joint state broadcaster | We publish fresh controller measurements in ROS joint order and units. Stale or fabricated state must never appear current. |
| Controller manager | We assume connection lifecycle, startup ordering, exclusive command ownership, diagnostics and recovery. We give up built-in controller switching and resource arbitration. |
| Hardware abstraction | Mock and controller modes share a ROS contract but have different backends. EtherCAT or high-rate control would merit revisiting the hardware interface. |
| Periodic control loop | Python submits queued moves. The 100 Hz loop observes execution. It provides no hard real-time scheduling guarantee. |

The main engineering risks are silent divergence from the plan, stale state, wrong success reports and cancellation races. A second controller or a second writer would create new coordination problems. The single worker and explicit fault state address those risks. Neither ROS nor this driver provides a safety-rated interlock.

## Decision record

### Planning and motion

| ID | Decision | Why and tradeoff |
|---|---|---|
| D01 | **Timed execution first.** Preserve MoveIt’s geometric path and intended timing as closely as the controller permits. | Timing gives a measurable reference. The original untimed choice would let Mecademic choose the speed profile and lose that reference. |
| D02 | Keep offline mock and onboard controller simulation. Exclude physical execution. | Mock enables offline work. Controller simulation exercises the actual interface and MecaPortal. Both launch paths need testing. |
| D03 | Automatically connect, check deactivation, enable normal real-time simulation, verify it, then activate and home in simulation. | Repeatable startup with no manual mode selection. Refuse activation or homing if simulation cannot be positively confirmed. |
| D04 | Require a manual controller reset when indicated. | Keeps fault recovery under operator control. Startup can fail after a reboot until the operator intervenes. |
| D05 | Use a Python `FollowJointTrajectory` action server with `mecademicpy` in controller mode. | Gives direct access to complete goals and avoids the upstream driver. We inherit the responsibilities above. |
| D06 | Separate the action server from the execution strategy. Implement timed execution and leave a named TODO for untimed execution. | Both strategies can reuse validation, feedback and cancellation. The unimplemented option must not be selectable as working. |
| D07 | Use original waypoint times and positions. No additional resampling initially. | Avoid an extra interpolation step. Validate actual spacing, including a shorter last interval. Never assume uniform 100 ms spacing. |
| D08 | Start with `SetMoveMode(1)`, configurable `SetBlending(100)`, `SetMoveDurationCfg(4)` and segment durations from timestamp differences. | Full blending favors continuity. It can round corners. Severity 4 exposes infeasible durations as errors. Timing still requires measurement. |
| D09 | Measure planned versus simulated joint motion and timing. | Makes blending and timing choices testable. Requires coordinated timestamps and storage. |
| D10 | Submit the complete validated command sequence asynchronously with one final checkpoint. | Removes rolling-buffer bookkeeping. Validate size before submission, reject oversized plans and handle command-rate limits. Submission is interruptible and non-atomic. |

### Execution, faults and feedback

| ID | Decision | Why and tradeoff |
|---|---|---|
| D11 | Reject a new goal while another is active, including cancellation. | Prevents starting from an invalid predicted pose. Cancel, wait for fresh state and replan to change course. |
| D12 | Independently compare the first planned joint positions to fresh controller state using configurable per-joint tolerances. | Catches stale plans and protects clients beyond MoveIt. Tight tolerances may reject otherwise usable goals. |
| D13 | Record and warn on ordinary tracking deviations. Reserve configurable abort-on-deviation for later. | Establish a baseline before choosing abort thresholds. This provides no guarantee of path adherence. Explicit action tolerances need separate handling below. |
| D14 | Require the final checkpoint, final joint positions within tolerance and stationary velocity feedback. | A checkpoint alone cannot establish goal accuracy. Missing or stale feedback prevents success. |
| D15 | Use a scaled timeout plus fixed allowance, coordinated with MoveIt. | Adapts to trajectory length. Poorly coordinated deadlines can cause premature client cancellation. |
| D16 | Subscribe to periodic Mecademic monitoring through the Python API. | Avoid per-sample request traffic. Cached measurements require freshness checks. |
| D17 | On stale feedback, stop submission, attempt to clear motion, abort, discard the goal and require explicit reinitialization. | Prevents silent resumption. A lost connection can leave the controller state unknown. |
| D18 | One configurable 100 Hz target for monitoring and ROS state publication. | Matches the mock loop and simplifies configuration. Independently scheduled clocks may repeat or skip samples. |
| D19 | Support CSV and ROS bag recording. | CSV simplifies numerical analysis. Bags retain ROS context for replay. Both consume storage. |
| D20 | Enable both by default during development, with independent startup overrides. | Captures evidence automatically. Either output can be disabled to manage overhead. |

### Software and repository

| ID | Decision | Why and tradeoff |
|---|---|---|
| D21 | One custom Python ROS node, split into testable classes. Run rosbag2 separately. | Keeps the connection local and avoids internal ROS message plumbing. A separate recorder could isolate failures and support reuse, but would need cross-node timing and goal correlation. |
| D22 | Hybrid concurrency with exactly one dedicated command worker. | Keeps ROS responsive and serializes all application-issued motion and controller state changes. Requires synchronized events, bounded waits and clean shutdown. |
| D23 | One Git repository contains the Pixi environment definition, colcon workspace and all packages. | One checkout and lockfile reproduce the whole project. Packages share a release history. |
| D24 | Four packages for description, MoveIt configuration, driver and bringup. | Separates model, planning, execution and launch concerns. An extra package keeps system launches independent of Setup Assistant regeneration. |
| D25 | Create a new independent repository with fresh history. Leave the fork untouched. | Import only useful assets and preserve licenses, attribution and provenance. Upstream changes must be reviewed manually. |
| D26 | Name it `meca500_ros2` and use `~/meca500_ros2/` as the common repository, Pixi and colcon root. | One working directory for builds and launches. Keep generated directories out of Git. |
| D27 | Separate `mock.launch.py` and `simulation.launch.py` with shared launch helpers. | Makes the presence of a controller connection explicit. Test both entry points to prevent drift. |
| D28 | Keep most settings in YAML. Allow a small set of launch overrides. | Reproducible defaults with convenient experiment controls. Clearly document precedence. |
| D29 | Validate configuration at startup and keep it fixed for the driver lifetime. | Prevents changing an experiment mid-run. Tuning requires a restart. |

### Lifecycle, testing and delivery

| ID | Decision | Why and tradeoff |
|---|---|---|
| D30 | On orderly shutdown, stop submissions, clear motion, verify stopped, deactivate and disconnect. Never request simulation disablement. | Leaves no intended work pending. Simulation persistence across disconnection is unverified. Recheck on every connection. |
| D31 | Enable the API’s automatic connection watchdog alongside stale-feedback detection. | Controller-side protection addresses loss of contact. Automatic refresh may continue during an application stall. It cannot prove the worker is healthy. |
| D32 | Support restart and `/meca500/reinitialize` using `std_srvs/srv/Trigger`. | Recovery can preserve RViz and MoveIt. Both paths must apply the same validation and manual-reset policy. |
| D33 | Use a Python enum and explicit permitted state transitions. | More testable than independent flags. Avoids ROS lifecycle integration while requiring us to maintain transitions. |
| D34 | Log transitions and publish `/meca500/driver_state` as `std_msgs/msg/String`. Retain the latest value for compatible late subscribers. | Easy to inspect with ROS tools. Strings lack a typed schema. Reconsider custom status messages later. |
| D35 | Record controller and ROS timestamps separately, with explicit names and units. Preserve planned time relative to trajectory start. | Enables timing analysis. Independent clock origins require alignment before comparison. |
| D36 | Start with unit tests and offline ROS integration tests. Add automated connected-controller tests only after a working simulation baseline. | Reproducible offline coverage cannot validate firmware behavior. Manual simulation checks remain part of development. |
| D37 | Mock individual API calls and use a lightweight fake robot backend for integration tests. | Mock mode bypasses our driver. The fake exercises it without reproducing Mecademic physics or interpolation. |
| D38 | Prepare reproducible Pixi tasks for build, test, lint and check. Defer the hosted CI pipeline. | A future runner can use the same lockfile and tasks. Until then, checks are invoked locally. Include explicit TODOs. |
| D39 | Deliver eight independently verifiable phases, with tests throughout, a walkthrough, verification procedure and Git commit per phase. | Keeps the system understandable and defects easier to isolate. Requires deliberate checkpoints in development. |

## Runtime behavior

### ROS interfaces

Names assume the root namespace and the existing MoveIt controller configuration. The same action name allows MoveIt to use either launch mode.

| Interface | Type | Owner and meaning |
|---|---|---|
| `/meca_arm_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Mock controller or Python driver receives goals, sends progress and returns one terminal result. |
| `/joint_states` | `sensor_msgs/msg/JointState` | Selected backend reports actual positions and velocities in radians and radians per second. |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | Robot State Publisher and any required static transform publisher place the links. Avoid duplicate transforms. |
| `/meca500/driver_state` | `std_msgs/msg/String` | Python driver publishes enum names on transition. Use transient-local durability and depth one for compatible subscribers. |
| `/meca500/reinitialize` | `std_srvs/srv/Trigger` | Requests explicit recovery. Return success and a diagnostic message. Reject while executing or cancelling. |

### State and recovery

```mermaid
stateDiagram-v2
    [*] --> Disconnected
    Disconnected --> Initializing
    Initializing --> Ready : Simulation verified and feedback fresh
    Ready --> Executing : Valid goal
    Executing --> Ready : Goal verified
    Executing --> Cancelling : Cancel or timeout
    Cancelling --> Ready : Cleared and stopped
    Initializing --> Fault : Initialization failed
    Ready --> Fault : Connection or feedback failure
    Executing --> Fault : Controller error or stale feedback
    Cancelling --> Fault : Stop unconfirmed
    Fault --> Initializing : Explicit recovery
    Ready --> Disconnected : Shutdown
    Fault --> Disconnected : Shutdown
```

- **Startup.** Connect and inspect controller state before changing it. If reset is required, report it and stop. If already active or the mode is ambiguous, refuse normal startup. From deactivated, enable and positively verify normal real-time simulation before activation or homing. Verify ready state, watchdog, monitoring and current joint data before accepting goals. Keep MecaPortal in monitoring mode.
- **Cancellation.** Signal the worker, stop sending further commands and issue `ClearMotion()`. Verify cleared motion, stationary fresh feedback and no pending work. Only then restore readiness with `ResumeMotion()` while simulation remains verified. A discarded checkpoint is expected during a clear. Report cancellation only after confirmation. A timeout uses the same cleanup but ends as an aborted goal.
- **Fault.** Block new goals and invalidate the old one. If communication or mode verification fails, report that stopping is unconfirmed. Never infer a stop from silence. A returning feedback stream alone cannot restore readiness.
- **Recovery.** Reconnect as needed, verify simulation before resuming any controller operation, reconcile any active simulated session, clear residual motion and check stopped state. Revalidate activation and homing, reestablish monitoring and publish fresh joint state. Return to Ready only after all checks pass. Never silently reset errors or replay an interrupted plan.
- **Shutdown from any state.** Reject new work first. Route active execution through cancellation, then perform D30 where the controller state permits. Use bounded waits. Report unsuccessful cleanup, finish recordings and stop the worker. Unexpected process termination is a separate failure case.

### One goal from RViz to completion

1. **Validate before sending.** Require Ready, confirmed simulation, fresh data, the six unique expected joints and valid finite arrays. Map by joint name into `meca_axis_1` through `meca_axis_6`. Check limits, the start match, increasing timestamps and command count. Reject unsupported goals before any partial submission.
2. **Translate timed waypoints.** Keep the original ROS trajectory for feedback and recording. Use a time-zero first point as the start reference. For each subsequent point, convert joint positions from radians to degrees and compute `dt = time_from_start[i] - time_from_start[i-1]`. Specify a policy before accepting a nonzero first timestamp. Never turn a zero interval into a zero-duration motion command.
3. **Queue once.** Apply D08 settings. Set the first duration and update it when the interval changes. Queue each `MoveJoints` target without waiting for the previous movement. Append one final checkpoint. Do not sleep for each interval or implement a rolling window.
4. **Observe while executing.** Track fresh joint data, publish action feedback, warn on configured tracking deviations and check deadlines. Use the planned timeline to estimate desired state between samples for analysis. This comparison must not change submitted waypoints.
5. **Finish exactly once.** Match the checkpoint to the active goal. Verify final position and velocity from fresh feedback before success. If still outside tolerance, continue only within the allowed deadline. Resolve competing completion, cancel and fault events once. Prevent a delayed event from completing a later goal.

**Worked example.** A plan at 0, 100, 200 and 260 ms yields three target moves. Request 0.100 s for the first two and 0.060 s for the last. The first point anchors validation. A single checkpoint follows the third move. The 260 ms plan is the measurement reference. Acceleration, deceleration and blending make actual duration an experimental result.

### Limits that affect correctness

| Concern | Design treatment and verification |
|---|---|
| Time-based movement | Mecademic excludes acceleration and deceleration phases from the requested duration. Blending overlaps transitions and may round the path. Compare both timing and geometry. Full blending does not establish zero drift. |
| Queue capacity | The manual’s cyclic `FifoSpace` field lists 13,000 commands. TCP/IP separately reports buffer-full error 1000. Verify capacity on the target firmware before choosing the application cap. Count settings, duration changes, moves and checkpoint. Checkpoint IDs 1–8,000 are reusable identifiers. |
| Throughput | The TCP/IP manual cautions about sustained rates above 250 commands/s. This is distinct from queue depth. Test burst submission, cancellation latency and feedback continuity. On partial failure, stop and clear rather than retrying blindly. |
| Timeout | Use `T_limit = k × T_planned + margin` with a monotonic deadline. Select and document the timer origin, scale and margin. Coordinate MoveIt’s own deadline so the driver can report its result. |
| Action contract | D13 governs our diagnostic thresholds. Do not silently ignore explicit path or goal tolerances requested by an action client. Before implementation, define which requests can be honored and reject unsupported ones. Specify feedback, error codes and cancellation outcomes in tests. |
| Feedback fidelity | A 10 ms timer reading a 10 ms cache can miss or duplicate samples. Detect repeated controller timestamps, record gaps and measure freshness from the last genuinely new sample. Never refresh the stale-data timer just because the cache was read. Phase 4 publishes on the controller's cycle instead (see Concurrency), which removes timer beating but still detects repeats and gaps. |

### Concurrency and recording

The ROS executor handles short callbacks for goal admission, cancellation, recovery requests and the stale-feedback watchdog. One dedicated Python worker owns application-issued controller mutations. The SDK manages communication and its automatic watchdog. Keep shared state small, protect transitions and signal the worker with events. Do not hold locks across network calls, file writes or blocking waits.

**Amended in phase 4 (measured).** `/joint_states` is published from the SDK's end-of-cycle callback thread, once per new controller sample, so publication follows the controller's monitoring clock instead of a second 100 Hz timer. That thread only reads the SDK cache and never sends commands. The executor is a `SingleThreadedExecutor`. rclpy's `MultiThreadedExecutor` was measured busy-polling and competing for the GIL with mecademicpy's Python receive and callback threads: with one in-process 100 Hz subscriber the feed dropped to 27–57 of 100 cycles/s at about one full core, against 100 cycles/s and about 5 % single-threaded. Two rules keep the watchdog's delay bounded by the longest driver callback:

- **Driver callbacks never block.** They validate, signal the worker and return. The action server's execute callback is `async` and awaits the worker instead of blocking the executor.
- **Heavy computation never runs in the driver process.** Perception, learned models, planning and analysis run in their own nodes and processes. They share the machine's CPUs but not the driver's executor or GIL. If machine load delays the whole driver process, executor choice cannot help: use the stale threshold, measurements and, if needed, process priority or CPU affinity.

The worker checks cancellation between commands and while waiting for the final checkpoint. A cancellation callback must never clear motion independently while another thread keeps submitting targets. ROS must remain responsive while an action is outstanding. Confirm callback-group assignments and executor thread count with cancellation and starvation tests.

Collect CSV samples in memory during execution and flush outside timing-sensitive callbacks. Preserve failed and cancelled runs with their outcomes. Keep rosbag2 independent. Identify each run consistently across the plan, measurements and bag. The exact file naming, topic selection and retention policy remain open.

| Field | Units and meaning |
|---|---|
| `planned_time_from_start_s` | Seconds relative to MoveIt’s trajectory origin, from each original waypoint. |
| `controller_time_s` | Controller timestamp of the measurement, normalized to seconds while preserving the controller clock origin. |
| `ros_time_s` | ROS clock in seconds when the driver processes the measurement. |
| Joint positions and velocities | Named by joint, explicitly labeled planned or executed, in rad and rad/s. Preserve planned derivatives when provided. |

Record the association between goal start and the controller timeline. Do not subtract raw clocks to claim one-way network latency. Compare measured positions to the plan at matched elapsed times and separately assess distance from the geometric path. A delayed arm can follow the right path while showing a large time-aligned position error.

**Recording scope to confirm.** The driver can see an accepted trajectory directly in controller mode. Offline mock runs bypass it. Define the source for mock-mode CSV parity if required. For bags, verify capture of the accepted plan, joint states, transforms, status and outcome. Ordinary topic recording alone may omit the actual action goal. Never substitute a preview for the accepted trajectory.

## Workspace

The repository is planned as a fresh project. Its intended home for this document is `docs/design.md`. The existing fork is a reference and import source. No repository changes are part of this design delivery.

| Path relative to the workspace root | Purpose |
|---|---|
| `pixi.toml`, `pixi.lock` | Commit the manifest and resolved environment. Target Linux x86-64, RoboStack Jazzy and conda-forge, with `mecademicpy` from PyPI. Verify the Python 3.12 pin, MoveIt, rosbag2, build and test dependencies in the lockfile. |
| `README.md`, `LICENSE`, attribution records, `.gitignore`, `docs/` | Setup, provenance, operating limits, decisions and milestone verification. |
| `src/meca500_description/` | Reuse reviewed R4 Xacro, meshes, visualization resources and model launch. Remove dangling references to excluded plugins. Verify link frames, axes, collision geometry and limits. |
| `src/meca500_moveit_config/` | Rename the user-generated `meca500_r4_moveit_config` and update references. Keep SRDF, planning settings, KDL, joint limits, RViz, controller mapping, mock hardware and component launches. |
| `src/meca500_driver/` | New Python package with ROS node, strategy interface, timed executor, robot connection, state feedback, execution monitor, recorder, configuration and tests. |
| `src/meca500_bringup/` | New system entry points and launch configuration. Reuse component launches and keep system orchestration separate from generated MoveIt files. |
| `.pixi/`, `build/`, `install/`, `log/`, `recordings/` | Generated locally and ignored by Git. |

The URDF describes links, joints, limits and geometry. The SRDF adds MoveIt semantics. In the supplied model, planning group `meca_arm` runs from `base_link` to `link_6` and includes named configurations `zero` and `ready`. Review disabled collision pairs. Confirm the modeled tip matches the intended planning frame.

**Selective import.** Exclude the upstream C++ hardware package, old MoveIt configuration, original bringup, development container and unused USD assets. Omit the standalone URDF only after confirming equivalence. Preserve source notices and record imported versions. The archive contains Apache 2.0 material and the generated MoveIt package declares BSD-3-Clause. Check individual mesh and file terms before redistribution. The new project’s own license remains open.

### Launch and configuration

| System entry point | Components |
|---|---|
| `ros2 launch meca500_bringup mock.launch.py` | MoveIt, RViz by default, Robot State Publisher, mock hardware, controller manager, trajectory controller and state broadcaster. No robot connection. |
| `ros2 launch meca500_bringup simulation.launch.py` | MoveIt, RViz by default, Robot State Publisher and the Python driver. Open MecaPortal separately in monitoring mode. Exclude mock action and state publishers. |

Use the same planning model and action mapping in both modes. The generated demo starts a complete mock stack. Reuse individual launch components for controller simulation to avoid accidentally starting both backends.

- `meca500_driver/config/driver.yaml` holds motion settings, monitoring rate, watchdog settings, stale thresholds, timeout factors, per-joint tolerances and validated command-count limits.
- `meca500_bringup/config/simulation.yaml` holds controller IP, recording choices and paths, and RViz enablement. Keep common recording defaults available to both launches.
- Proposed launch overrides are `robot_ip`, `use_rviz`, `record_csv` and `record_bag`. Explicit overrides take precedence over YAML. Apply only relevant settings in each mode. Keep physical motion unavailable.
- Retain `colcon build --symlink-install` behind `pixi run build`. Provide `pixi run test`, `pixi run lint` and `pixi run check` for repeatable offline checks. Ensure the installed workspace overlay is active for tests and launches. These are target commands for implementation.

## Implementation plan

**Every phase** includes an explanation of what changed and why, a repeatable verification procedure with expected and observed outcomes, relevant tests, and a Git commit. Document any unverified assumptions before proceeding. The following verification checks are proposed acceptance criteria.

| Phase | Deliverable | How to verify |
|---|---|---|
| 1 | Fresh repository, Pixi environment and four package skeletons | Resolve the locked environment, confirm all four packages are discoverable and build without system-wide installs. |
| 2 | Restore the mock baseline | In RViz, display the model, manipulate the target, plan and execute. Confirm the mock backend alone owns the action and joint feedback. |
| 3 | Connection, simulation initialization and shutdown | First test with a fake. Then manually confirm mode and startup in MecaPortal, including reset-required refusal and verified shutdown. |
| 4 | Live simulated feedback | Compare RViz and MecaPortal poses. Inspect joint order, units, timestamp freshness and measured publication rate. |
| 5 | Action server and timed executor | Verify command translation on known trajectories, then observe a short simulated RViz plan through final checkpoint and measured goal validation. |
| 6 | Cancellation, monitoring, faults and recovery | Exercise cancellation during submission and waiting, timeout, stale feedback, controller errors and explicit recovery. Check no stale goal resumes. |
| 7 | Recording and fidelity evaluation | Compare planned and executed traces for speed changes, corners and unequal intervals. Measure total drift, tracking error, geometric deviation and dropped samples. Confirm CSV and bag settings independently. |
| 8 | Integration validation and documentation | Run clean offline checks and repeat both launch workflows. Document measured limits, troubleshooting, unresolved issues and remaining TODOs. |

Establish simulation checks and a working stop path before the first connected execution in phase 5. Phase 6 completes and tests the full failure policy. A successful mock run cannot certify controller behavior.

### Test coverage

- **Unit tests** cover joint ordering and units, malformed inputs, interval calculation, size checks, timing boundaries, state transitions, warning thresholds and terminal results. Mock individual SDK calls, including failures.
- **Offline integration tests** exercise both the existing mock pipeline and the actual Python action server with a test-only fake backend. Simulate stale timestamps, failed mode confirmation, checkpoint discard, cancellation races, controller errors, optional recording and explicit recovery. Include a headless path for future CI.
- **Connected manual checks** establish the real-time simulation baseline. Record firmware, API version, effective YAML settings, input plan and outcomes. Compare observations before changing defaults. Automated tests requiring the controller come later.

## Deferred work

These are backlog items. Place the indicated TODO comments in the corresponding implementation files when they are created.

| Item | Location and trigger |
|---|---|
| Untimed execution | Executor strategy interface. Add a TODO for speed-based waypoint execution using shared validation, feedback and cancellation. |
| Abort on tracking deviation | Execution monitor. Add a TODO to calibrate thresholds after collecting timing and blending data. |
| Typed driver status | ROS publisher and interface documentation. Add a TODO to evaluate a custom message if reason codes, timestamps or structured diagnostics are needed. |
| Connected automated tests | Test documentation and integration test configuration. Add a TODO to introduce an opt-in controller suite once manual simulation is repeatable. |
| Hosted CI | `pixi.toml` and README. Add a TODO to wire the locked `check` workflow into an approved runner, potentially GitHub Actions. No active hosted pipeline in the initial scope. |
| Independent recorder or analysis node | Revisit if isolation, reuse across backends or live analysis warrants added ROS interfaces and timestamp correlation. |

**Alternatives to revisit only with evidence.** Consider fixed or adaptive resampling if native waypoint spacing proves unsuitable, a rolling queue if measured capacity or throughput requires it, or independent feedback and publication rates if samples are lost. Reassess ros2_control for EtherCAT, high-rate velocity control or controller switching. Physical execution, mid-flight goal replacement, automatic fault reset, runtime configuration changes and a full controller emulator are outside this baseline.

**Open before declaring the design validated.** Establish the controller firmware and SDK versions, validated TCP queue cap and submission rate, cancellation latency, clock alignment, stale threshold, tolerance values, timeout parameters, actual MoveIt sampling intervals and bag contents. Determine simulation persistence across disconnection experimentally. Until then, always verify mode explicitly. Suggested defaults and design targets are not measurements.

## References

The original comparison used the supplied `mecademic-ros.zip`, the pasted Pixi manifest and the user-confirmed mock demo. Version-sensitive behaviors should be checked against the installed packages and robot firmware.

- [Original fork](https://github.com/eljoaquinino/mecademic-ros) and [upstream reference](https://github.com/maximeriera/mecademic-ros). The uploaded archive was used for current package names, Xacro, SRDF and controller settings.
- [Meca500 user manual, operating the robot](https://resources.mecademic.com/en/doc/MC-UM-MECA500/latest/manual/operating-the-robot-system.html) and [MecaPortal overview, connection modes](https://resources.mecademic.com/en/doc/MC-OM-MECA500/latest/manual/overview.html).
- [Programming manual, motion theory and blending](https://resources.mecademic.com/en/doc/MC-PM-MECA500/latest/manual/basic-theory-and-definitions.html), [SetMoveDuration](https://resources.mecademic.com/en/doc/MC-PM-MECA500/latest/manual/motion_commands/SetMoveDuration.html), [SetMoveDurationCfg](https://resources.mecademic.com/en/doc/MC-PM-MECA500/latest/manual/motion_commands/SetMoveDurationCfg.html) and [SetBlending](https://resources.mecademic.com/en/doc/MC-PM-MECA500/latest/manual/motion_commands/SetBlending.html).
- [TCP/IP performance and response codes](https://resources.mecademic.com/en/doc/MC-PM-MECA500/latest/manual/TCP-IP-communication.html), [cyclic MotionStatus and FifoSpace, manual PDF](https://resources.mecademic.com/en/doc/latest/Meca500/mc-pm-meca500.pdf#page=85) and [SetCheckpoint](https://resources.mecademic.com/en/doc/MC-PM-MECA500/latest/manual/motion_commands/SetCheckpoint.html).
- [ActivateSim](https://resources.mecademic.com/en/doc/MC-PM-MECA500/latest/manual/control_commands/ActivateSim.html), [ClearMotion](https://resources.mecademic.com/en/doc/MC-PM-MECA500/latest/manual/control_commands/ClearMotion.html) and [ResumeMotion](https://resources.mecademic.com/en/doc/MC-PM-MECA500/latest/manual/control_commands/ResumeMotion.html).
- [Mecademic Python API](https://github.com/Mecademic/mecademicpy) and [asynchronous sequence example](https://github.com/Mecademic/mecademicpy/blob/main/examples/complete_example.py).
- [MoveIt move_group](https://moveit.picknik.ai/main/doc/concepts/move_group.html), [controller configuration](https://moveit.picknik.ai/main/doc/examples/controller_configuration/controller_configuration_tutorial.html) and [time parameterization](https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html).
- [Jazzy controller manager](https://control.ros.org/jazzy/doc/ros2_control/controller_manager/doc/userdoc.html), [Joint Trajectory Controller](https://control.ros.org/jazzy/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html), [mock components](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/mock_components_userdoc.html) and [ROS 2 callback groups](https://docs.ros.org/en/jazzy/How-To-Guides/Using-callback-groups.html).
