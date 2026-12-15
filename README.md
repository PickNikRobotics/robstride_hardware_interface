# robstride_hardware_interface

<!-- Modified by PickNik Inc., 2026: fork setup, torque/thermal/feedforward contracts and source notices. -->

This fork retains the current reBot torque, retry and thermal behavior and
rebases bounded motion-mode feedforward onto it. See [NOTICE](NOTICE) for
source revisions. Use the matching PickNik SDK: it decodes Type 0x15 fault
words already; no driver-side byte-swap is needed.

## 1. Introduction

A [ros2_control](https://github.com/ros-controls/ros2_control) `hardware_interface::SystemInterface` plugin for [RobStride](https://www.robstride.com/) CAN actuators (RS00–RS06), built on [robstride_sdk](https://github.com/PickNikRobotics/RobstrideSDK) and [robstride_interfaces](https://github.com/kmj060703/robstride_interfaces).

`read()` and `write()` never block on CAN I/O — they touch only the SDK's lock-free per-motor state and batch outgoing frames through `sendmmsg()`. The achievable update rate is therefore bounded by CAN bus bandwidth rather than by request/response round trips; see §10.

## 2. Prerequisites

- ROS 2 Jazzy
- A SocketCAN adapter per bus (e.g. a canable/candlelight USB-CAN), RobStride motors, and a motor power supply
- `robstride_sdk` and `robstride_interfaces` in the same workspace

## 3. Installation

```bash
cd ~/${WORKSPACE}/src
git clone https://github.com/PickNikRobotics/RobstrideSDK.git
git clone https://github.com/PickNikRobotics/robstride_hardware_interface.git
# Select the reviewed matching revisions from your workspace's submodule pins.
# The fork default branches may not contain an unmerged integration branch.
git clone https://github.com/kmj060703/robstride_interfaces.git

cd ~/${WORKSPACE}
colcon build --packages-select robstride_sdk robstride_interfaces robstride_hardware_interface
source install/setup.bash
```

## 4. CAN interface setup

RobStride motors run at 1 Mbps. Bring each interface up before launching:

```bash
./scripts/setup_can.sh can0                 # 1 Mbps, txqueuelen 1000
./scripts/setup_can.sh can0 1000000 1000    # explicit bitrate / txqueuelen
```

The enable sequence (run_mode, watchdog, measured preload, Enable, hold) is paced one frame per motor per control cycle, so engage and recovery fit the kernel default `txqueuelen` of 10 on a seven-motor bus. A longer queue is optional headroom. `ENOBUFS`/`EAGAIN` from a short burst is treated as transient: unsent steps repeat on later cycles, and the bus blocks torque only if no complete send succeeds within 30 ms or the error is non-transient.

Many gs_usb/candlelight adapters do not support bus-off auto-recovery (`restart-ms`); the script detects this and continues without it. On those adapters a bus-off event needs a manual `down`/`up` cycle, or the adapter re-plugged. The symptom is `SendFrames()` failing with `ENOBUFS` for longer than the 30 ms retry budget while the interface still reports `UP`, which the plugin logs explicitly rather than letting it surface as every motor going silent.

## 5. Configuration

### Hardware parameters

| Param | Meaning | Default |
|---|---|---|
| `master_id` | Host CAN id used as the source address of outgoing frames | `253` (`0xFD`) |
| `number_of_joints` | Optional cross-check against the number of `<joint>` blocks | (unchecked) |
| `error_timeout_ms` | Time without fresh feedback before a joint counts as lost | `4000` |
| `motor_can_timeout_ms` | Each motor's own `CAN_TIMEOUT` watchdog (`0x7028`): after this long without a command the motor releases torque. `0` disables it, so when the bus dies a motor keeps holding the last target it received (the freeze hold). Motors that lose power still come back limp. A clean shutdown disables torque unless `hold_torque_on_deactivate` says otherwise | `error_timeout_ms` |
| `freeze_on_joint_loss` | See §6 | `true` |
| `torque_enable` | Whether activation engages torque. `false` brings the rig up readable but limp: joints report state and can be moved by hand until `~/set_torque` is called | `true` |
| `hold_torque_on_deactivate` | Whether `on_deactivate()` leaves torque engaged. `false` disables every motor, which drops a gravity-loaded arm wherever it is standing. `true` holds the pose through a clean stop, and then only while `motor_can_timeout_ms` is `0` — an armed motor watchdog releases torque that long after the bus goes quiet, whatever this is set to. `on_init()` warns on that combination | `false` |
| `relax_safe_poses_file` | Absolute path to the robot workspace's version-1 named relax-safe poses YAML. Parsed once at initialization; invalid configuration prevents startup. Without it, `~/relax` refuses. No pose, including HOME, is built into the driver | (unset) |

### Joints and gpios

Each motor is described twice, separating the two things that are otherwise easy to confuse:

- **`<joint>`** — the `ros2_control` contract: which motor id it drives, which command interface it is driven through, which states it reports.
- **`<gpio>`** — the motor as a device: model, bus, run mode and gains, plus interfaces for reading health and retuning gains at runtime.

The two are matched by id — a joint's `id` must equal some gpio's `ID`, and `on_init` refuses to start otherwise.

Joint params:

| Param | Meaning |
|---|---|
| `id` | Motor's CAN id. Must match a gpio's `ID`. |
| `velocity_deadband` | Optional, rad/s in the joint frame, default `0` (off). While the measured \|velocity\| is below it, the `velocity` state interface reports exactly `0`. See below. |

`velocity_deadband` hides the motor's velocity feedback noise at rest. On a reBot standing still under torque, the RS06 joints read velocity noise with a standard deviation of about 0.07 rad/s and the RS00 joints about 0.035 rad/s, with peaks above 0.3 and 0.15 rad/s, while the position stays within a few feedback quanta. A controller that seeds a new command from measured velocity, such as a velocity controller starting a fresh stream, otherwise takes that noise as real motion and moves the arm to brake it. Only the reported velocity changes: a reading at or above the deadband is passed through unchanged, position and effort are untouched, nothing that is commanded changes, and a non-finite reading stays non-finite. Choose a value above the joint's standstill noise; real motion slower than the deadband is reported as 0 as well. Must be finite and `>= 0`; `on_init` rejects anything else.

gpio params:

| Param | Meaning |
|---|---|
| `type` | `robstride` |
| `ID` | Motor's CAN id |
| `can_interface` | SocketCAN interface this motor is on. Motors may use different buses, e.g. one per quadruped leg. |
| `actuator_type` | `"00"`..`"06"`, `"0"`..`"6"`, or `"RS00"`..`"RS06"` |
| `control_mode` | `motion` (default), `position_pp`, `velocity`, `current`, `position_csp` |
| `kp`, `kd` | Initial gains, restored by every `~/engage` from OFF (§7). `motion` mode only; the other modes are closed by the motor's own loops. |
| `direction` | `1` (default) or `-1`. Joint frame = `direction` × motor frame for position, velocity and effort, so a motor mounted opposite to the URDF axis needs no model change. Raw parameter writes through `~/set_data_to_robstride` stay in the motor frame. |
| `max_feedforward_effort` | `motion` mode only. Bound (N·m, joint frame) on the torque feedforward taken from the joint's `effort` command. Defaults to a quarter of the model's torque range: 3.5 N·m on an RS00 and 9 N·m on an RS06, below their 5 and 11 N·m rated torque. |

gpio interfaces:

| Interface | Kind | Meaning |
|---|---|---|
| `kp`, `kd` | command | Retune gains while running. Same destination as `~/set_data_to_robstride`. |
| `temperature` | state | Motor temperature (°C) |
| `run_state` | state | `RunState` enum (`2` = torqued) |
| `fault_bits` | state | Latched fault word |

In `motion` mode a joint may also declare an `effort` command interface. It is the torque feedforward of the motor's impedance law, `torque = kp * (target - position) + kd * (target velocity - velocity) + effort`, clamped to `max_feedforward_effort`. A gravity compensation controller writes it while a trajectory controller keeps `position`. It reads 0 until something writes it, is reset to 0 on activation and whenever the joint is untorqued, and is dropped while the component is frozen (§6).

**The joint's command interface must match its gpio's `control_mode`**: `velocity` mode is driven through `velocity`, `current` through `effort`, and the position modes through `position`. `on_init` rejects any other pairing — a controller claiming an interface the joint's mode never writes would claim it successfully and then achieve nothing, with no error to explain why the joint does not move.

Only declared interfaces are exported, so a joint cannot be claimed through an interface it did not declare.

```xml
<ros2_control name="robstride" type="system">
  <hardware>
    <plugin>robstride_hardware_interface/RobstrideHardware</plugin>
    <param name="master_id">253</param>
    <param name="error_timeout_ms">4000</param>
  </hardware>

  <joint name="rs_joint1">
    <param name="id">1</param>
    <command_interface name="velocity"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
    <state_interface name="effort"/>
  </joint>

  <gpio name="rs1">
    <param name="type">robstride</param>
    <param name="ID">1</param>
    <param name="actuator_type">00</param>
    <param name="can_interface">can0</param>
    <param name="control_mode">velocity</param>
    <param name="kp">5.0</param>
    <param name="kd">0.3</param>
    <param name="direction">-1</param>
    <command_interface name="kp"/>
    <command_interface name="kd"/>
    <state_interface name="temperature"/>
    <state_interface name="run_state"/>
    <state_interface name="fault_bits"/>
  </gpio>
</ros2_control>
```

A joint driven through `velocity` should be `type="continuous"` in the URDF, not `revolute`. With command limit enforcement on, a `revolute` joint that ends up outside its position limits has its velocity clamped to zero in **both** directions, including the one that would bring it back, so any overshoot is unrecoverable without intervention. Position-commanded joints are unaffected: their commands are clamped to the limit rather than zeroed, which drives them back into range.

For a bench test without hardware, swap the `<hardware>` block for `mock_components/GenericSystem`.

## 6. Activation and joint loss

### Activation seeds targets from measured state

Activation is designed to engage torque at the measured position, not an old target.
It is not a physical no-motion guarantee: the Stop probes below release torque,
and a gravity-loaded arm without brakes can move or fall. Support it at its
verified rest pose before activation, reactivation or a readable-but-limp start. The closed-loop modes keep their target inside the motor, in RAM that survives a deactivate/reactivate cycle, so enabling with a stale `loc_ref` still loaded would make the motor servo back to wherever it was last aimed. `on_activate()` therefore preloads every target before any torque exists:

1. Open each bus and start its read thread.
2. Arm each motor's `CAN_TIMEOUT` watchdog and select its `run_mode`.
3. Send a Stop frame to every motor and wait for the reply. Stop is answered with the same Type-2 feedback as any other command, so this doubles as a position probe that does not command a new target — but it releases torque, including torque left on by a run that died before `on_deactivate`.
4. Preload each mode's target (`loc_ref` / `spd_ref` / `iq_ref`) from that measured position, and seed the command interfaces from the same reading.
5. If `torque_enable` is `false`, stop here: the motors stay readable and free to move.
6. Otherwise send Enable and wait up to `error_timeout_ms` for each motor to report `run_state == MOTOR`, resending every 200 ms since CAN frames are fire-and-forget.
7. If any joint never confirms, disable everything, tear down the buses and return `ERROR`.

If a joint reports no position in step 3, activation is refused rather than engaging torque against an unknown target. A status-only or truncated frame does not count as a position. With `torque_enable` `true`, activation is also refused, before any Enable frame, when a measured position (after the one-turn wrap below) lies outside that joint's URDF position limits by more than one Type-2 position quantum. With `torque_enable` `false` no Enable is sent, so the same check only logs an error naming the joint and the readable, limp activation still succeeds for commissioning. `~/set_torque` `true` is refused, with no Enable sent and a message naming the joint, while any measured position is outside its limits by that same margin. Activation never sends Set Zero: the measured position is used as reported.

### Losing a joint

A joint counts as lost when either:

- `error_timeout_ms` passes without fresh feedback, or
- with torque requested, it leaves the enabled state after having been confirmed enabled. A motor whose supply blips reboots with torque off and can answer again well inside `error_timeout_ms`, so staleness alone would miss it. A fault that drops the motor out of the enabled state counts the same way.

With `freeze_on_joint_loss` at its default of `true`, the component **freezes**:

- The lost joint is disabled and is **not** re-enabled. (Its own `CAN_TIMEOUT` watchdog has usually released torque already.)
- Every reachable joint keeps torque and holds the position it had at the moment of the loss.
- Controller commands are ignored, since the controllers are advancing setpoints against partly unknown state.
- `read()` returns `OK`, so nothing is torn down and no controllers are deactivated.

The freeze is latched. A recovered joint stays limp and control is **not** handed back: a rebooted motor's position may be a whole turn off, a link that dropped once can drop again, and the controllers' setpoints have moved on in the meantime. Only a fresh activation resumes control. Because a fault now freezes too, `~/reboot_robstride` clears the fault but does not by itself bring the joint back; reactivate afterwards.

Setting `freeze_on_joint_loss` to `false` restores the conventional behavior: `read()` returns `ERROR`, the framework deactivates the component, and torque is cut on every joint.

Independently of this, `write()` substitutes a Disable frame for any joint that is stale or reporting a fault, rather than continuing to drive it toward a possibly outdated target. While a joint is untorqued, `read()` tracks its command position to its measured position, so it re-engages targeting where it actually is.

### Deactivation

By default `on_deactivate()` disables every motor. That is right for a rig that can sit
unpowered, and wrong for an arm that gravity acts on: the joints release wherever they happen to
be standing and the arm drops onto whatever is below it.

`hold_torque_on_deactivate` makes a clean stop hold the pose instead. Nothing new is commanded
either way — the motors simply keep the target they were already holding. Two consequences worth
stating plainly:

- The arm stays **rigid** after the stack stops, until motor power is cut. There is no software
  path back to limp once the component is gone.
- It only holds while `motor_can_timeout_ms` is `0`. Deactivation closes the bus, so a motor
  whose own watchdog is armed releases torque that long afterwards no matter what this setting
  says. `on_init()` warns when it sees that combination.

A hard kill already behaves this way: the destructor stops and closes the buses without sending
Disable, so the motors hold until their own watchdog fires. Setting
`hold_torque_on_deactivate` makes the clean path agree with the crash path rather than
contradict it.

### Soft position limits

A joint may declare `soft_lower_limit`, `soft_upper_limit` and `soft_k_position` (1/s) as `<param>`s on its ros2_control `<joint>`. `write()` then applies a JointSoftLimiter-style rule to the position target: moving toward a soft limit, a step is at most `k * (distance left) * dt` (with `k*dt` capped at 1). The target slows and stops at the limit and never passes it; a target already past a soft limit cannot move further out, and may always move back in. Without these params a position command is sent unchanged (the driver itself never clamps a command). They are deliberately not read from URDF `<safety_controller>`, which MoveIt would also use to narrow its planning bounds.

### Position after a motor power cycle

A motor only knows its angle within one turn when it powers up, so after a power cycle its reading can come back offset by a whole multiple of 2π. The reported `position` is therefore wrapped into a one-turn window centered on the middle of the joint's URDF limits (0 for a joint without position limits), and `write()` adds the dropped turns back before sending a target. A joint whose range is narrower than a full turn reads the same after a power cycle as before it. A joint without position limits is treated as continuous: its targets take the shortest way round.

The window is applied **once**: at activation, and again only if the SDK restarts its position baseline (a step of more than pi between two cycles, which no real motion produces). In between, a joint with position limits reports its continuous angle, so a joint that runs past its window edge keeps counting instead of jumping a full turn, and every target stays in the same turn. (Folding on every read let a fast jaw overshoot cross the edge; the reading jumped by 2*pi and every later target landed one turn further open.) Joints without position limits keep folding on every read.

This recovers whole turns only. A mechanical zero the motor forgets across a power cycle shifts the reading by an arbitrary amount, and the wrapped value then looks plausible but is wrong. Make sure the zero is stored in the motor before relying on this.

**Position feedback wraps at ±4π** — a firmware characteristic, not something this driver adds. See [robstride_sdk's README](https://github.com/PickNikRobotics/RobstrideSDK/blob/main/README.md#5-actuator-models-and-limits) for what that means for continuously-rotating joints.

## 7. Services and active controllers

`~/set_torque` and `~/set_zero_robstride` talk only to the motor. Neither knows about, nor can override, whichever controller currently claims the command interface — an active `joint_trajectory_controller` keeps writing its own held setpoint every cycle regardless. Deactivate it first:

```bash
ros2 control switch_controllers --deactivate robstride_controller --controller-manager /robstride/controller_manager
ros2 service call /robstride/robstride_hardware_interface/set_torque std_srvs/srv/SetBool "{data: false}"
# ... move the joint by hand, call set_zero_robstride, etc ...
ros2 service call /robstride/robstride_hardware_interface/set_torque std_srvs/srv/SetBool "{data: true}"
ros2 control switch_controllers --activate robstride_controller --controller-manager /robstride/controller_manager
```

Controller activation alone is not a general measured-pose anchor. In particular,
MoveIt Pro's Joint Trajectory Admittance Controller can retain an earlier target.
Use the robot configuration's measured-pose anchoring procedure before restoring
spring gains; do not use this generic torque example as a reBot float/recovery
procedure. Neither a service acknowledgement nor an accepted goal proves a motor
has received a gain or reached a pose.

`~/set_zero_robstride` is the more dangerous of the two, for a different reason. It moves nothing itself, but it redefines what zero means at the joint's current position. If a controller is holding a setpoint of, say, `3.0` at that moment, the physical spot that used to read `3.0` now reads `0.0`, and the controller — still chasing the literal number — drives the motor somewhere new to match. The motion comes entirely from the controller reacting to the reference frame shifting underneath it.

### Safe relax / measured-pose engage

`~/relax` and `~/engage` are `std_srvs/srv/Trigger` services; they leave the driver
and controllers running. Use them for supported idle rest, not the broad
maintenance `~/set_torque` switch above. Motors have **no brakes**: a relax-safe
pose must have an attended torque-off/support/settle qualification before it is
added to the robot workspace. Collision-free is not the same as safe without torque.

The workspace supplies `relax_safe_poses_file` from its ros2_control xacro. The
version-1 schema has a `relax_safe_poses` list; each entry contains `name`,
`joints: {<joint>: {position_rad: <rad>, tolerance_rad: <rad>}, ...}` and
`stillness: {window_s: <s>, max_span_rad: <rad>, max_abs_velocity_rad_s: <rad/s>}`.
Every configured joint must occur exactly once. Pose names must be unique;
positions must be finite; tolerances/stillness thresholds must be finite and
positive; `window_s` is at most 10 s. `max_abs_velocity_rad_s` defaults to 0.01
when omitted. Unknown/duplicate keys, unsupported versions and multiple YAML
documents are rejected. Pose centres must be inside the URDF limits. A tolerance
box may overlap a limit because a supported pose can sit on it; runtime measured
bounds **intersect** the pose box, never widen the existing limit check.

Relax checks **all configured joints** (all seven on reBot) in the RT writer:

- Active, unfrozen hardware; clear thermal latch; complete Type-2 feedback at
  most `min(error_timeout_ms, 100)` ms old; finite measured state; no current
  fault, invalid run state or CAN transmit error. Historical `fault_bits` remain
  diagnostic history, not a new current fault after healthy Type-2 feedback.
- Every measured position matches one named pose within its own inclusive
  tolerance **and** passes the existing measured-URDF-bounds check.
- A complete healthy measured window has per-joint position span no greater
  than `max_span_rad`, and the window's least-squares measured-position slope is
  no greater than `max_abs_velocity_rad_s`. Raw motor velocity feedback is only
  required to be finite: at rest it reads up to about 0.15 rad/s while position
  stays within one feedback quantum, so it cannot gate stillness.
- Over the same window, each position command's span is at most 0.0001 rad
  and each velocity command is at most 0.0001 rad/s in absolute value. Effort-only
  gravity compensation is not treated as a motion producer. History overflow,
  activation, or an update gap greater than 100 ms requires a new full window.

A precondition refusal leaves desired torque unchanged. Once accepted, the
writer requests Disable for every motor; success waits for fresh all-OFF
feedback and names the matched pose. Changed position/velocity commands while
relaxed are ignored, warned about on the service executor, and **never** cause
automatic enable. `~/relaxed` reports a successfully confirmed safe relax;
false includes engaged, transitioning, and failed/unconfirmed states.

Engage checks fresh healthy feedback, the thermal/freeze gates and existing
measured bounds. From a readable all-OFF start or safe relax, it seeds position,
soft-limit state and hold from the measured pose, zeros velocity/effort, preloads
closed-loop motor targets before Enable, and waits for all motors to confirm
with post-target feedback. The measured hold stays latched **per joint** against
repeated obsolete controller setpoints (and the hardware's own reseed). Only a
new finite position/velocity command **after** confirmation releases that joint's
hold; a jaw command cannot release stale arm references. Effort alone cannot
release it. Engage from OFF also restores every motor's URDF `kp`/`kd`, discarding
runtime gain writes, including any queued while relaxed; the response then reports
`restored configured kp/kd`. A float mode that lowered stiffness therefore does
not outlive relax and re-engage. An already healthy, in-bounds all-ON request succeeds idempotently
without reseeding, changing gains or interrupting current motion. Partial enable, stale feedback
or timeout fails and requests all OFF with no automatic retry.

**Motion entry points must await `~/engage` success before issuing new motion.**
Complete/cancel trajectory or leader following before relax. Command stillness
is the driver's observable gate, not proof that no future trajectory is queued;
the driver cannot inspect arbitrary Objective/action status. Orchestration must
quiesce those producers. In particular, do not submit motion while relaxed and
expect engage to resume it. Reissue a new command after the successful response.

The service executor only submits an atomic mailbox and waits (0.5–2 s deadline,
plus 50 ms confirmation grace). `read()`/`write()` never wait for that callback,
parse YAML, format responses, or wait for a motor reply. Results report
`elapsed_ms` from submission to all-motor confirmation and `max_step_rad`, the
largest observed displacement from the engage seed through confirmation; this
is sampled feedback, not a physical no-motion certification. A stopped RT loop
expires queued requests so they cannot enable later; an already partial engage
is requested OFF when updates resume. A failed/unconfirmed state requires
inspection, not an assumption that every motor received Disable.

## 8. Topics and services

All under the hardware component's own node namespace (`~`):

| Name | Type | Description |
|---|---|---|
| `~/robstride_state` | `robstride_interfaces/msg/RobstrideState` | Per-joint id/enabled/run_state/fault_bits, published every `read()` cycle. `comm_state` is `-1` only when some joint's feedback is older than `error_timeout_ms` (link loss), including while the component is inactive and its buses are closed; a motor fault shows in that joint's `fault_bits` with `comm_state` `0` |
| `~/get_data_from_robstride` | `robstride_interfaces/srv/GetDataFromRobstride` | Read live telemetry for one motor |
| `~/set_data_to_robstride` | `robstride_interfaces/srv/SetDataToRobstride` | Set `kp`/`kd`, or write an arbitrary parameter index. A `kp`/`kd` success means the gain was queued for the next motion frame, not that the motor applied it: motion-mode gains have no motor readback, and `get_data_from_robstride` returns `result: false` for them |
| `~/set_zero_robstride` | `robstride_interfaces/srv/SetZeroRobstride` | Set a motor's mechanical zero |
| `~/set_torque` | `std_srvs/srv/SetBool` | Queue a maintenance enable/disable for all configured motors. Success means queued, not motor-state confirmation; enable bounds are rechecked by the writer |
| `~/relax` | `std_srvs/srv/Trigger` | Named-pose, healthy measured/commanded stillness gate; request all OFF and report the pose only after confirmation |
| `~/engage` | `std_srvs/srv/Trigger` | Bounds-checked measured-pose hold, all-ON confirmation, elapsed ms and max observed step |
| `~/relaxed` | `std_msgs/msg/Bool` | Confirmed safe-relax state, reliable/transient-local depth 1, published at 10 Hz on the service executor |
| `~/reboot_robstride` | `robstride_interfaces/srv/RebootRobstride` | Clear a motor's latched fault. Unconditional: the caller decides which faults are safe to clear. The joint re-enables only after the hardware is reactivated (see §6). |

See [robstride_interfaces' README](https://github.com/kmj060703/robstride_interfaces/blob/main/README.md) for field descriptions.

## 9. Threading model

This plugin inherits `rclcpp::Node` for the services above, so it has to spin itself. That spinning runs on its own executor thread (`service_executor_`, started in `on_init`), independent of the RT cycle.

An earlier version called `rclcpp::spin_some()` at the end of `read()` instead. That ran every callback synchronously inside the RT cycle, and a callback that blocked for a few seconds froze `read()`/`write()` for that whole duration — long enough for the resulting CAN silence to trip this plugin's own staleness check and force-deactivate the hardware.

The tradeoff is that state shared between a callback and the RT cycle is now touched by two genuinely concurrent threads. Service callbacks must not write the RT cycle's plain buffers directly; they park values in an atomic that `write()` picks up (see `pending_kp_`, `maintenance_torque_request_` and `torque_request_`). Safe torque requests are validated and confirmed by the RT writer, with results published through an atomic completion flag; only the service thread waits.

## 10. Bus bandwidth

A 1 Mbps CAN bus is shared by every motor on it. Each cycle needs `2 · N_motors` frames — one command out, one feedback frame back per motor — and an 8-byte extended frame takes roughly 130–190 µs on the wire depending on bit stuffing:

```
utilization ≈ 2 · N_motors · update_rate_hz · frame_time_s
```

Measure rather than trust the estimate:

```bash
canbusload can0@1000000 -r -t -b -e
```

If utilization is near saturation, or staleness errors appear under load, reduce `update_rate` or the number of motors per bus. Leave headroom: a bus at 100% has no margin for retries, parameter writes, or momentary noise, and starts intermittently missing the `error_timeout_ms` deadline.

## 11. Virtual CAN qualification

`test_fake_follower` drives the real lifecycle against seven fake RobStride motors (IDs 1–7, host 253) on a kernel `vcan` link: activation from measured state, out-of-bounds refusal, fault versus link loss, a silent joint and the latched freeze, failed and successful reactivation, the 100 °C latch, fault bit 14 under a static hold, gain write versus readback, transmit failure, truncated feedback, torque off, shutdown, position modes, the motor watchdog and per-joint velocity deadbands. `test_joint_coordinates` covers bounds, signs, whole-turn offsets, continuous wrap and the velocity deadband rule without CAN encoding. The fake is an independent wire implementation and is not a thermal, load or friction model.

`test_relaxation` covers strict configuration loading, every joint's tolerance,
measured/commanded stillness, missing/gapped/overrun history, nonfinite/health
refusals, and the per-joint measured hold. `test_relax_services` calls the actual
Trigger services against seven virtual motors: supported release, OFF/ON
confirmation, manual settle, an active controller's stale reference, jaw-only
and new motion, ignored-command warnings, bounds/health/thermal gates, partial
and expired enable, position-mode preloads, configured-gain restore after
runtime kp/kd writes, and timing/step evidence.

The tests open only a link whose kernel kind is `vcan`; a physical interface renamed `vcan0` is refused. `test/with_vcan.py` creates and removes the link and sets `ROBSTRIDE_REQUIRE_VCAN=1`, so a missing link fails instead of skipping. Run it in a separate network namespace with `CAP_NET_ADMIN`, for example a container started with `--network none --cap-add NET_ADMIN`:

```bash
python3 test/with_vcan.py -- colcon test --packages-select robstride_hardware_interface
```

Without a `vcan` link and without `ROBSTRIDE_REQUIRE_VCAN`, the CAN tests skip. `fake_robstride_motor.hpp` and `with_vcan.py` are installed under `share/robstride_hardware_interface/test` for downstream integration tests.

## 12. License

Apache License 2.0. The unmodified [LICENSE](LICENSE) and attribution/history
[NOTICE](NOTICE) are installed with the package.

## Thermal recovery handoff

`thermal_cutoff_c` is an optional ros2_control hardware parameter (degrees C;
finite and nonnegative, default 0 disables detection). At or above the threshold,
the driver latches `~/thermal_tripped` (`std_msgs/msg/Bool`, reliable,
transient-local depth 1, 10 Hz). Cooling alone and lifecycle transitions do not
clear it. Already-enabled motors keep accepting recovery commands; the trip itself
never sends Stop frames or returns a ros2_control error. New activation and
`~/set_torque=true` are rejected while latched; write() cannot automatically
re-enable a motor that drops out. Hot initial feedback prevents startup enable.

A runtime consumer must stop the active task, return to the robot's supported
rest pose, verify fresh measured rest, and only then use the existing
`~/set_torque` service to switch torque off. If recovery or state freshness
fails, keep torque engaged and report intervention required. The maintenance
torque switch has no knowledge of HOME; the safe `~/relax` service instead uses
configured named poses and refuses while the thermal latch is set. Existing
motor fault and communication-loss handling remains in force.

After successful recovery, the runtime may attest fresh measured rest through
`~/thermal_rest_verified` (`std_msgs/msg/UInt64`, reliable, volatile, depth 1).
The payload is the measured rest sample's same-host steady-clock timestamp in
nanoseconds. The control loop consumes the attestation only while that sample
is less than 100 ms old, so delayed delivery cannot authorize clear. It clears only
when torque is requested OFF, all configured motors report RESET/OFF without
faults, and every motor's complete Type-2 feedback is less than 500 ms old with
a finite nonnegative temperature strictly below `thermal_clear_c` (default
75 C). This hardware parameter must be finite, nonnegative and below the enabled
cutoff. Missing, invalid, future or stale feedback cannot clear; fault frames
cannot refresh temperature freshness. The runtime must never attest rest after
failed recovery or stale/off-rest measurements, and must refresh the attestation
while waiting for cooling. The thermal-rest attestation remains an external
recovery contract; the optional safe-relax configuration does not change its
clear rules.

Clearing publishes false and leaves torque requested OFF. Only an explicit
operator HOME-enable procedure and a newly started Objective may re-engage;
clearing never sends Enable or restarts following. This is a software protection
handoff, not an independent safety-rated overtemperature shutdown.
