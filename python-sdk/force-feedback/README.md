# Piper force-feedback script guide

[← Parent](../README.md)　|　🌐 **English** / [简体中文](README.zh.md)

**On this page:**

- [🧭 Leader and follower](#overview)
- [📦 Local URDF and model](#model)
- [⚙️ Inertia, friction and extensions](#dynamics)
- [📡 CAN, SDK and load estimation](#signals)
- [🧮 Complete calculation chain](#chain)
- [▶️ Feedback modes and running](#run)
- [✋ What HOLD does](#hold)
- [📋 All script parameters](#parameters)
- [🧪 Validation and code map](#validation)

<a id="overview"></a>

## 🧭 Leader and follower

This guide covers [piper_feedback.py](../piper_feedback.py), whose complete runtime logic is in one file. The **PiPER-Mate leader** is the device in your hand; the **Piper follower** manipulates objects. Leader angles command follower motion, while estimated follower load changes leader damping. Do not run the original [piper_pipermate.py](../piper_pipermate.py) at the same time: both use the same serial port.

The output is load-dependent resistance, not an exact reproduction of external force direction and magnitude. Nm describes a torque estimate; mW is a leader SDK power parameter. They are different physical quantities.

<a id="model"></a>

## 📦 Local URDF and model

**The URDF is stored locally:** [feedback-model/piper.urdf](../feedback-model/piper.urdf). It is not downloaded at each run. It derives from the official [AgileX Piper model](https://github.com/agilexrobotics/agx_arm_urdf/tree/main/piper) for Piper without a suffix. The stock gripper is merged and its moving joints fixed closed, retaining their masses and inertias. See the [source record](../feedback-model/SOURCE.txt) and [original license](../feedback-model/LICENSE).

The file contains mass, center-of-mass pose (`inertial/origin`), inertia matrices, joint origins, axes and limits. Inspection found 13 links, 11 inertial blocks and no joint `dynamics` blocks. Model mass totals 4.70955408133 kg; this is not a measured weight of your physical arm. Mesh references remain, but torque calculation does not load STL/DAE or require ROS.

The script locates the URDF relative to itself and checks its SHA256:

```text
25eabe478d6ed81b450433616974e337c815a75974a6a505f7567e44ca99276c
```

Gripper-only feedback does not create or read a URDF model. Arm feedback requires the local model. Supply a separately verified replacement with `--urdf PATH --model-sha256 HASH`.

<a id="dynamics"></a>

## ⚙️ Inertia, friction and extensions

**Link inertia is already included.** The implemented rigid-body inverse dynamics can be written as follows: `q` is joint angle, `qd` angular velocity and `qdd` angular acceleration. `M` is the configuration-dependent inertia matrix, `C` represents motion coupling, and `g` is gravity support torque. The code recursively sums rigid-body forces and moments instead of explicitly building M/C matrices.

```text
model_torque = M(q) * qdd + C(q, qd) * qd + g(q)
```

| Term | Current implementation | Source / gap |
| --- | --- | --- |
| 重力 / Gravity | Included | URDF masses, COMs and joint transforms |
| 连杆惯性 / Link inertia | Included | URDF inertia + mass distribution |
| 运动耦合 / Motion coupling | Included | Rigid-body velocity and acceleration terms |
| 摩擦 / Friction | Not identified or compensated | No dynamics entries; code does not parse them |
| 额外电机／减速器惯量 / Extra actuator inertia | Not separately identified | Must not double-count inertia already in the URDF |
| 额外工具／载荷 / Added tool or payload | Not modeled | Upright base, stock gripper, no added payload |

A friction/actuator-inertia extension can use the following form. Here `load_torque` means additional drive torque required because of external loading. The torque exerted by the environment on the robot has the opposite sign.

```text
drive_torque = M(q) * qdd + C(q, qd) * qd + g(q)
               + friction(qd) + J_extra * qdd + load_torque
friction(qd) = Fc * tanh(qd / v_s) + Fv * qd + offset
improved_residual = measured_drive_torque - model_torque
                    - friction(qd) - J_extra * qdd
```

`Fc` is Coulomb-friction magnitude, `Fv` viscous friction, `v_s` smoothing around reversal, `offset` bias, and `J_extra` extra joint-side inertia not already included in the URDF. This is a proposed extension, not an enabled feature. A simple tanh model cannot accurately represent all static friction.

To add it: first verify the current-to-joint-torque scale, sign and bias. Record unloaded motion in both directions at multiple speeds; subtract the existing model and fit per-axis friction. If acceleration-dependent error remains, identify extra inertia. Validate on separate unloaded trajectories and known external loads before adding parameters and subtraction to `JointFeedback.update()`. Reflected rotor inertia commonly involves the square of the gear ratio; do not substitute motor-side inertia directly or double-count it.

Add a permanently mounted tool to the model if it should count as part of the robot. If a grasped object's weight is the load you want the operator to feel, do not automatically subtract its entire effect: that would also remove the desired weight feedback.

The URDF format can store damping/friction in `dynamics`, but those fields do not guarantee measured friction parameters. [The URDF parser supports them](https://github.com/ros/urdfdom/blob/master/urdf_parser/src/joint.cpp). **Adding friction values to the URDF alone has no effect here: this script would also need parsing and computation changes.**

<a id="signals"></a>

## 📡 CAN, SDK and load estimation

Motor current relates to drive torque, so motor feedback can estimate drive torque. This is not an added joint torque sensor or a direct object-weight measurement. The Piper SDK [high-speed feedback implementation](https://github.com/agilexrobotics/piper_sdk/blob/master/piper_sdk/piper_msgs/msg_v2/feedback/arm_feedback_high_spd.py) converts current with fixed coefficients; [gripper feedback](https://github.com/agilexrobotics/piper_sdk/blob/master/piper_sdk/piper_msgs/msg_v2/feedback/arm_feedback_gripper.py) provides a torque field. This snippet only reads an already-connected `piper` object; it is not a complete launcher:

```python
high_speed = piper.GetArmHighSpdInfoMsgs()
tau_j1_nm = high_speed.motor_1.effort / 1000.0

gripper = piper.GetArmGripperMsgs()
tau_gripper_nm = gripper.gripper_state.grippers_effort / 1000.0
```

Divide these SDK fields by 1000 to obtain Nm. **Reading drive feedback through the SDK does not require URDF. Subtracting arm self-weight and motion torque does.** For example, a 4 Nm drive estimate minus a 3 Nm model prediction leaves 1 Nm that may relate to external loading, but also includes friction, model error and noise.

The actual script uses an independent python-can SocketCAN listener with per-frame reception timestamps so aggregate SDK caches cannot hide one stale axis. It estimates joint-side torque as current in A × K × B × C, using standard Piper constants from `piper_feedback.py`. Position and torque frames have separate freshness checks.

<a id="chain"></a>

## 🧮 Complete calculation chain

```text
model_torque = M(q) * qdd + C(q, qd) * qd + g(q)
residual = measured_drive_torque - model_torque

filtered = (1 - alpha) * previous_filtered + alpha * residual
alpha = sample_dt / (0.12 + sample_dt)

deadzone = base + moving_margin * min(1, abs(qd) / motion_scale)
           + acceleration_margin * abs(qdd)
excess = max(0, abs(filtered) - deadzone)
target_power_mw = max_power_mw * min(1, excess / full_scale)
```

Arm axes retain the formula above: signed residual filter 0.12 s, warmup 0.25 s, excess confirmation 0.10 s, power filter 0.06 s, rise limit 5000 mW/s and fall limit 10000 mW/s. Continuous excess indicates load, not a collision classification.

The gripper uses motor torque directly. `smooth-directional-v2` aims for early load response, smooth force buildup, lighter opening and heavier closing. Both directions continuously share the same torque estimate, differing from ordinary symmetric RS damping:

1. Increasing leader angle means opening. Direction requires at least **3 moving samples** in the same direction, at least **0.06 s** since the first moving sample, and at least **0.2°** accumulated travel. A single step followed by a pause cannot confirm direction. Reversal restarts the candidate; more than 0.10 s without valid motion clears it. Steps below 0.02° do not count; steps above 20° or input gaps above 0.15 s do not accumulate. Pausing retains the confirmed direction.
2. Both directions continuously update signed torque filtering. Switching does not clear `residual_nm`, `since`, `contact` or current power, and a single target-position difference no longer implies opening.
3. Torque filtering uses **0.03 s**. Load state establishes after **0.02 s** continuously above the effective deadzone and clears below 80% of that deadzone, reducing threshold chatter. Base deadzone remains **0.15 Nm**, motion margins are unchanged, and startup warmup remains **0.25 s**.
4. Excess full scale decreases from the previously suggested 1.0 Nm to **0.30 Nm**, producing more damping at the same load. `L` below is a mapped damping increment, not physical mechanical power:

```text
L = (max_power - base_power) * clip((abs(filtered_torque) - effective_deadzone) / 0.30, 0, 1)
closing_target = base_power + L
opening_target = base_power + min(opening_cap - base_power, 0.20 * L)
```

Defaults are **20 mW** baseline, **1500 mW** closing cap and **240 mW** opening cap. Stationary filtered torque 0.30 Nm produces about **760 mW** closing target and **168 mW** opening target. At approximately 0.45 Nm stationary torque, closing requests full output and opening caps at 240 mW. Both directions settle at 20 mW without load; baseline must be positive.

Both directions use a **0.03 s** power filter, **3500 mW/s** rise limit and **8000 mW/s** fall limit. At the default 100 Hz target, a 10 ms update allows up to 35 mW rise or 80 mW fall; filtering further limits the actual step. Fresh confirmed opening intent can smoothly reduce damping using retained load before a CAN wait. This preprocessing only decreases output and shares the output timestamp with later CAN processing, avoiding duplicate elapsed time. Cached CAN frames cannot increase output; invalid/stale-data guards can still immediately clear output.

Seven-axis teleoperation continues sending current targets, so leader opening still commands follower opening. Passive damping cannot actively open either device. The selected HOLD mode can freeze the follower gripper target or all follower targets. `LIGHT_LOAD` / `HEAVY_LOAD` are load indications, not collision or contact-sensor classifications. Defaults remain uncalibrated.

<a id="run"></a>

## ▶️ Feedback modes and running

```bash
# From python-sdk/
python -m pip install -r requirements.txt
python piper_feedback.py --help

# All six joints and gripper
python piper_feedback.py --part both --feedback-enable
# Gripper feedback only
python piper_feedback.py --part gripper --feedback-enable
# Six arm joints only
python piper_feedback.py --part joints --feedback-enable
# Enable gripper-only HOLD and keep the six arm joints following
python piper_feedback.py --part gripper --feedback-enable --gripper-hold-enable
# Explicitly enable global HOLD and target freezing
python piper_feedback.py --part gripper --feedback-enable --hold-enable
# Teleoperate and calculate ordinary damping without applying it
python piper_feedback.py --part both
```

| Mode | Ordinary feedback | Read URDF |
| --- | --- | --- |
| --part both | Six joints + gripper | Yes |
| --part gripper | Gripper only | No |
| --part joints | Six joints only, an additional option | Yes |

These cover the two main requested uses: all-joint feedback and gripper-only feedback. `both` includes six rotary joints plus the gripper, seven axes total. **Selecting gripper does not limit teleoperation to the gripper: all seven axes still move and require complete CAN/enable checks.** All dependencies are still imported at the file top.

**Both HOLD modes are off by default.** Use `--feedback-enable` with either `--gripper-hold-enable` for gripper HOLD or `--hold-enable` for RS global stall HOLD.

Without `--feedback-enable`, the program omits leader damping/HOLD but is not read-only: it still unlocks the leader, resets leader multi-turn counts and teleoperates the follower. Enable all follower joints and its gripper through your existing SDK/firmware procedure, and complete [connection setup](../../docs/README.md#connect).

<a id="hold"></a>

## ✋ What HOLD does

With `--gripper-hold-enable`, `GripperHold` uses fresh CAN samples and locks leader servo 6 after rounded gripper damping stays at 1500 mW for 1.5 s. The follower gripper retains its target while the six arm joints follow. Three small opening steps of about 0.2° on the leader release the lock. Closing or a single gripper-angle reading jump greater than 0.5° resets the gesture count. A brief leader gap resets gesture progress, and stale CAN data clears gripper HOLD. This mode still needs hardware validation.

The global stall HOLD flow runs only with explicit `--hold-enable`; its enabled criteria match RS. It cannot engage by default. Ordinary damping makes the leader harder to move as load becomes clearer. HOLD keeps the leader and freezes follower targets when the follower persistently cannot catch up, limiting further target advance. It is a separate criterion from the ordinary deadzone.

1. A selected axis needs at least 20° angle error and an independent raw-torque load ratio of at least 0.35.
2. Across two consecutive 0.5 s windows, progress toward the old target must not exceed 0.5° and error reduction must remain below 1°.
3. Any selected-axis trigger requests 1500 mW hold on all seven leader servos; the follower continues maintaining its frozen target.
4. Each trigger clears only after its error stays within 8° for 0.4 s. Ordinary damping resumes after every trigger clears.

**With `--hold-enable`, a gripper stall can lock all seven leader servos, even with `--part gripper`.** Changing leader input during HOLD does not advance the frozen target. Release checks the frozen target against actual follower position; simply letting go does not necessarily release it.

HOLD does not disable follower motors. Frozen targets continue being sent, so contact force may remain. It is not an emergency stop, unloading action or certified collision protection. A short leader gap pauses new targets. Global stall HOLD remains latched until its release conditions are met or the script exits. A leader timeout exits and attempts leader unlock. Exit neither homes nor disables the follower.

HOLD functions and their RS counterparts:

| Function in this script | Purpose | RS counterpart |
| --- | --- | --- |
| `StallHold.update()` | Raw-torque load filter, error/progress checks, trigger and release timing | `controller.Feedback.update()` |
| `StallHold.holding` | Global hold while any trigger remains | `controller.Feedback.holding` |
| `StallHold.interrupt(now)` | Clear observation/release windows, retain triggers and record current filter time | Gap timing in `controller.Feedback.refresh_damping()` |
| `IntegratedFeedback.command_for()` | Frozen target during actual HOLD; fresh input in observation mode | Target selection in `session.Session.send_action()` |
| `IntegratedFeedback.update()` | Latch the actual sent target at first trigger; clear after all triggers release | `held_action` update in `session.Session.send_action()` |
| `DampingOutput.apply()` | Request seven-axis 1500 mW hold, otherwise ordinary damping/unlock | `controller.Feedback.apply()` |

Section 8, `CheckedSerial` / `LeaderConnection`, is communication code, not HOLD detection. It propagates serial errors and parses fresh seven-axis replies. A missing axis returns `None`; the main loop decides whether to pause targets, update damping or time out. This adapts the Fashion Star SDK and is not line-for-line identical to the RS motorbridge serial wrapper.

<a id="parameters"></a>

## 📋 All script parameters

The following tables cover runtime, algorithm, guard and protocol parameters. Only the CLI table is directly configurable at launch; other values are currently in source. Link masses, COMs and six inertia entries are separate physical-model parameters in the [local URDF](../feedback-model/piper.urdf), not arbitrary feel gains.

Power is printed every 0.5 s, so intermediate smoothing may not appear. `gripper` states are `LIGHT_LOAD` / `HEAVY_LOAD`, `LIGHT_CONFIRM` / `HEAVY_CONFIRM`, `LIGHT_IDLE` / `HEAVY_IDLE`, `WARMUP` or `INVALID`. Logs also show `opening`, `raw_Nm`, `filtered_Nm`, `deadzone_Nm`, `target_mW` and `age_ms`. Startup reports `smooth-directional-v2`, actual script path and settings; HOLD defaults to false.

### Command-line parameters

| Parameter | Default / range | Purpose |
| --- | --- | --- |
| `--port` | /dev/ttyUSB0 | Leader serial port |
| `--can` | can0 | Piper SocketCAN interface |
| `--rate` | 100 Hz; 1–200 | Target loop rate; not a real-time guarantee |
| `--part` | both | both / gripper / joints; selects damping and HOLD trigger axes |
| `--feedback-enable` | False | Apply ordinary damping; omitted still teleoperates |
| `--hold-enable` | False | Opt into global stall HOLD and seven-axis target freezing; requires `--feedback-enable` |
| `--gripper-hold-enable` | False | Opt into gripper HOLD with `--part gripper` or `both`; requires feedback and a 1500 mW gripper cap |
| `--arm-max-power-mw` | 1200; 400–1500 mW | Ordinary arm damping cap |
| `--gripper-max-power-mw` | 1500; 400–1500 mW | Ordinary gripper damping cap |
| `--gripper-min-power-mw` | 20; >0, ≤ opening cap mW | Baseline in both directions |
| `--gripper-deadzone-nm` | .15; >0 Nm | Gripper base deadzone |
| `--gripper-full-scale-nm` | .30; >0 Nm | Excess torque for full output |
| `--gripper-rise-mw-s` | 3500; >0 mW/s | Gripper damping rise limit |
| `--gripper-open-step-deg` | .2; >0° | Accumulated leader movement for direction switching |
| `--gripper-open-ratio` | .20; 0<value<1 | Opening load-increment weight |
| `--gripper-open-max-power-mw` | 240; baseline–max mW | Opening target cap |
| `--gripper-direction-confirm-s` | .06; >0 s | Minimum direction-candidate duration |
| `--gripper-direction-samples` | 3; integer ≥2 | Same-direction moving samples |
| `--urdf` | feedback-model/piper.urdf | Default path is relative to the script |
| `--model-sha256` | MODEL_SHA256 | Expected model digest; required to accept a changed model |
| `--help` | — | Print help; no device connection |

### Per-axis ordinary damping

| Axis | Base deadzone Nm | Moving margin Nm | Excess full scale Nm | Motion scale rad/s | Acceleration coefficient Nm/(rad/s²) |
| --- | --- | --- | --- | --- | --- |
| J1 / ID 0 | .50 | .15 | .50 | .25 | .04 |
| J2 / ID 1 | .45 | .40 | 1.50 | .25 | .04 |
| J3 / ID 2 | .50 | .60 | 2.50 | .25 | .04 |
| J4 / ID 3 | .30 | .20 | 1.50 | .25 | .04 |
| J5 / ID 4 | .175 | .15 | .50 | .25 | .04 |
| J6 / ID 5 | .175 | .15 | .50 | .25 | .04 |
| Gripper / ID 6 | .15 | .08 | .30 | .50 | .01 |

The launcher defaults to 1200 mW for arm joints and 1500 mW for the gripper. Internally `AxisDamping` accepts 1–1500 mW, while CLI caps are restricted to 400–1500 mW.

### Filtering and motion guards

| Parameter | Value | Code location |
| --- | --- | --- |
| Velocity filter | .06 s | `AxisDamping.sample` |
| Acceleration filter | .10 s | `AxisDamping.sample` |
| Signed residual filter | Arm .12 s / gripper .03 s | `AxisDamping.damp` / `GripperFeedback.damp` |
| Estimator warmup | .25 s | `AxisDamping.damp` / `GripperFeedback.damp` |
| Continuous excess confirmation | Arm .10 s / gripper .02 s | `AxisDamping.damp` / `GripperFeedback.damp` |
| Power filter | Arm .06 s / gripper .03 s | `AxisDamping.damp` / `GripperFeedback.damp` |
| Maximum power rise | Arm 5000 / gripper 3500 mW/s | `AxisDamping.damp` / `GripperFeedback.damp` |
| Maximum power fall | Arm 10000 / gripper 8000 mW/s | `AxisDamping.damp` / `GripperFeedback.damp` |
| Arm raw position-derived speed guard | 4 rad/s | `AxisDamping.sample` |
| Arm single-sample step guard | 8° | `AxisDamping.sample` |
| Gripper raw position-derived speed guard | 8 rad/s | `GripperFeedback / sample` |
| Gripper single-sample step guard | 20° | `GripperFeedback / sample` |
| Gripper filtered speed guard | 6 rad/s | `GripperFeedback.update` |
| Gripper filtered acceleration guard | 60 rad/s² | `GripperFeedback.update` |
| Joint-limit release / rearm distance | 2° / 3° | `JointFeedback.update` |
| Near-home suppression / rearm | 3° / 5° | `JointFeedback.update` |
| Minimum direction-motion step | .02° | `GripperFeedback.note_leader` |
| Maximum direction-motion gap | .10 s | `GripperFeedback.note_leader` |
| Maximum direction-input gap / step | .15 s / 20° | `GripperFeedback.note_leader` |
| Load exit threshold factor | .8 × effective deadzone | `GripperFeedback.damp` |

The launcher enables the near-home policy: both J2/J3 below 3° suppress J2–J5; either reaching 5° rearms them. This comes from RS and is unverified as a Piper-specific need. Limit guards use the intersection of URDF and scripted soft limits.

### HOLD parameters

| Parameter | Value | Purpose |
| --- | --- | --- |
| `GRIPPER_HOLD_THRESHOLD_MW` | 1500 mW | Rounded damping threshold for gripper HOLD |
| `GRIPPER_HOLD_CONFIRM_S` | 1.5 s | Continuous time at threshold |
| `GRIPPER_HOLD_POWER_MW` | 1500 mW | Lock command power for leader servo 6 |
| `GRIPPER_HOLD_RELEASE_STEP_DEG` / `GRIPPER_HOLD_RELEASE_STEPS` | 0.2° / 3 | Small opening steps to release |
| `GRIPPER_HOLD_MAX_DELTA_DEG` | 0.5° | A larger one-sample jump resets release progress |
| HOLD_POWER_MW | 1500 mW | Hold all seven leader servos |
| lock error | 20° | At least this target/actual error |
| minimum load ratio | .35 | Independent normalized raw-torque channel |
| observation window | .5 s | Compare progress over this interval |
| confirmation windows | 2 | Consecutive non-progressing windows |
| toward-target progress | .5° | More progress than this prevents stall count |
| error convergence | 1° | At least this error reduction prevents stall count |
| release error | 8° | At or below this error to start release timing |
| release stability | .4 s | Continuous time within release error |
| raw torque filter | .12 s | Absolute torque is filtered separately from residual |
| first / maximum HOLD update dt | .033 / .1 s | Initial step / clamped subsequent step |

| Axes | Load floor Nm | Load reference Nm |
| --- | --- | --- |
| J1–J3 | .2 | 6. |
| J4–J6 | .1 | 1.5 |
| Gripper | .1 | 1. |

```text
load_ratio = clip((filtered_abs_raw_torque - floor) / (reference - floor), 0, 1)
```

### Freshness, faults and recovery

| Parameter | Value | Purpose |
| --- | --- | --- |
| SOURCE_AGE_S | .15 s | Older samples clear ordinary damping |
| GAP_S | .25 s | Estimator interval gap guard |
| CAN_TIMEOUT_S | .25 s | Missing CAN channel stops new targets and exits |
| LEADER_TIMEOUT_S | .25 s | Continuous leader gap timeout |
| STARTUP_TIMEOUT_S | 1 s | Wait for complete initial follower feedback |
| GRIPPER_RECOVERY_S | .10 s | Extra wait only for an isolated stale gripper |
| MAX_TEMPERATURE_C | 80°C | Leader / follower thermal rejection threshold |
| future timestamp tolerance | .02 s | Reject timestamps too far ahead |
| CAN drain bound | 4096 frames | Bound work per drain call |
| startup / gripper recovery poll | .005 s | Wait polling interval |

### Connection, protocol and display

| Parameter | Value |
| --- | --- |
| Serial baudrate / read / write timeout | 1000000 baud / 0 / .1 s |
| Leader per-read wait / extra retries | .04 s / 1 |
| Retry start budget | < LEADER_TIMEOUT_S / 2 = .125 s |
| Leader idle read polling | .0005 s |
| Sudden-zero confirmation / previous-angle gate | 3 samples / >1° |
| Invalid leader angle / turn sentinel | -235929599 / 0 |
| Leader raw angle unit / ID range | .1° / 0–6 |
| Leader thermistor model | ADC 4096; beta 3435; reference 298.15 K |
| Output update deadband / refresh | 10 mW / .5 s |
| Unlock mode / power argument | 0x10 / 900 |
| HOLD mode / power argument | 0x11 / 1500 mW |
| Gripper command effort / code / zero | 1000 raw = 1 Nm / 0x01 / 0 |
| Piper ModeCtrl arguments | ctrl_mode=0x01; move_mode=0x01; speed=100; is_mit_mode=0xAD |
| Gravity magnitude | 9.80665 m/s² |
| J1–J3 / J4–J6 joint-side torque coefficient | `1.18125 × 4 × 1` / `0.9576 × 1 × 0.813252` Nm/A |
| Terminal display interval | .5 s |

The unlock argument `900` follows the existing SDK usage; it does not mean ordinary damping remains at 900 mW. Actual power arguments are integers and zero damping sends explicit unlock. SDK damping uses `set_damping()`, not a signed joint-torque command.

| CAN ID | Data |
| --- | --- |
| 0x251–0x256 | J1–J6 current / high-speed state |
| 0x261–0x266 | J1–J6 temperature / fault / enable |
| 0x2A5–0x2A7 | Two joint positions per frame, .001° |
| 0x2A8 | Gripper stroke .001 mm, torque .001 Nm, status |
| 0x2A1 | Arm status / error code |

### Teleoperation directions and soft limits

| Axis | Leader ID | Direction | Follower angle limits, degrees |
| --- | --- | --- | --- |
| J1 | 0 | -1 | [-150, 150] |
| J2 | 1 | +1 | [0, 180] |
| J3 | 2 | +1 | [-170, 0] |
| J4 | 3 | -1 | [-100, 100] |
| J5 | 4 | +1 | [-70, 70] |
| J6 | 5 | -1 | [-120, 120] |
| Gripper | 6 | +1 | 45° → 80 mm |

Gripper conversion has no additional explicit clamp. The 45°/80 mm entry is a conversion scale, not a guarantee of mechanical travel. Startup multi-turn reset uses broadcast ID `0xFF`.

<a id="validation"></a>

## 🧪 Validation and code map

| Code section | Contents |
| --- | --- |
| 1 | Parameters, low-pass and power mapping |
| 2 | Shared per-axis processing |
| 3 | Gripper feedback |
| 4 | Rigid-body dynamics and arm feedback |
| 5 | CAN parsing, freshness and faults |
| 6 | Leader damping / HOLD / unlock output |
| 7 | Stall detection and target freezing |
| 8 | Fresh serial reads and teleoperation mapping |
| 9 | Initialization, full loop and cleanup |

```bash
# From python-sdk/
python -m unittest discover -s tests -v
```

Friction compensation is not enabled. Existing offline tests cover filters, mapping, model gravity/inertia, HOLD/release, target freezing, communication gates, simulated-device cleanup and real SDK packet packing / transmit-failure propagation. New tests cover HOLD off by default (including persistent high load / large angle error), explicit enablement and CLI constraints. `tests/test_rs_hold_parity.py` explicitly enables HOLD and reads the actual local RS source for six identical-input comparisons: persistent stall/stable release, progress/low load, independent multi-axis release, filter time after a gap, release-timer restart during HOLD gaps, and frozen-target selection in enabled/observation modes. Gap timing now matches RS by recording `now` instead of clearing the filter timestamp.

The default reference location is the local `Star-Arm-102/python-sdk/102-hd-to-b601-rs/single-pair`; other machines can set `RS_FEEDBACK_ROOT`. These comparisons explicitly skip when the reference is absent. Identical-input agreement validates control decisions, not identical serial timing, model fit or physical feel. **Physical communication, model identification, power calibration and feedback feel remain unverified.**


Gripper tests additionally cover rejecting a single direction step, timed multi-sample confirmation, load damping in both directions, preserved torque/confirmation history across reversal, bounded output changes, faster load response, smaller full scale, decrease-only leader preprocessing, cached/stale frames, and larger follower stroke from leader opening. Physical feel remains unverified.
