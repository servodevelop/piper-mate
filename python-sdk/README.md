# PiPER Mate and Piper integrated control

[← Parent](../README.md)　|　🌐 **English** / [简体中文](README.zh.md)

Read PiPER Mate leader angles over USB serial and control the Piper follower over CAN. Choose basic teleoperation, fixed damping, gripper feedback, or combined joint and gripper feedback with an optional browser monitor.

**On this page:**

- [🧭 Choose a script](#overview)
- [📦 Install dependencies](#setup)
- [🔌 Configure connections](#quick-start)
- [▶️ Run a controller](#run)
- [📈 Web feedback monitor](#web-feedback)
- [🦾 Dual-arm teleoperation (2 control 2)](#dual)
- [↔️ Shared mapping and control mode](#mapping)
- [🛠️ CAN utility scripts](#scripts)
- [🔧 Troubleshooting](#troubleshooting)
- [🛑 Operation and stopping](#safety)
- [📄 License](#license)
- [🤝 Contributing](#contributing)
- [📬 Contact](#contact)

<a id="overview"></a>

## 🧭 Choose a script

Each script independently provides leader-to-follower teleoperation. They differ in how leader damping is generated. **Run one controller at a time; do not start a separate teleoperation process first.**

<a id="features"></a>

| Script | Leader damping | Use |
| --- | --- | --- |
| [piper_pipermate.py](piper_pipermate.py) | Unlocks at startup; no load feedback | Basic position teleoperation |
| [mate_damping.py](mate_damping.py) | Fixed six-joint damping, independent of follower load | Teleoperation with constant resistance |
| [piper_gripper_feedback.py](piper_gripper_feedback.py) | Load-dependent gripper damping; heavier closing, lighter opening | Teleoperation with gripper-load feedback |
| [piper_feedback.py](piper_feedback.py) | Selectable joint, gripper or combined load damping; HOLD off by default | Seven-axis teleoperation with configurable feedback |
| [piper_feedback_web.py](piper_feedback_web.py) | Same feedback and HOLD modes as the combined controller | Seven-axis teleoperation with a live browser monitor or a hardware-free demo |

Complete installation and connection setup below, then choose a controller in the run section. Loop frequencies are software targets; achieved rate, tracking accuracy and damping feel require hardware validation.

<a id="setup"></a>

## 📦 Install dependencies

### Hardware

- PiPER Mate leader connected through USB serial.
- Piper follower connected through CAN.
- A SocketCAN-compatible USB–CAN adapter.
- Linux, for example Ubuntu 22.04; validate your SDK/firmware combination.

### Software dependencies

Run all commands below from the **repository root**. Install CAN utilities and use a Python virtual environment:

```bash
sudo apt update
sudo apt install ethtool can-utils python3-venv
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r python-sdk/requirements.txt
```

Dependencies include `pyserial`, `fashionstar-uart-sdk`, `piper-sdk`, `python-can`, `scipy` and `numpy`. This is not a hardware-qualified lockfile; record the environment with `python -m pip freeze` when reporting tests.

<a id="quick-start"></a>

## 🔌 Configure connections

Single-arm hardware modes use USB serial and CAN. This example configures interface `can0` at `1000000` bit/s:

```bash
bash find_all_can_port.sh
bash can_activate.sh can0 1000000
```

[USB/CAN setup and permissions](../docs/README.md#connect). Enable the follower through your SDK/firmware procedure before running any controller below; the scripts do not perform that enable procedure automatically.

<a id="run"></a>

## ▶️ Run a controller

Run commands from the **repository root**. Run one hardware controller per serial/CAN connection.

<a id="teleoperation"></a>

### 1. `piper_pipermate.py` — Teleoperation only

**Purpose**: read six leader joints and an optional gripper, then send follower position targets. No follower-load damping is applied to the leader.

**Run**:

```bash
python python-sdk/piper_pipermate.py
```

<a id="configure"></a>

**Configure**: edit these values in the script's `main()`; there are no corresponding CLI flags:

```python
PIPERMATE_PORT = "/dev/ttyUSB0"
PIPER_CAN_NAME = "can0"
GRIPPER_EXIST = True
UPDATE_RATE = 100.0
```

These specify the leader port, follower CAN interface, gripper switch and target rate in Hz. `UPDATE_RATE` sets a sleep after each read/write cycle; actual cycle time also includes the work.

<a id="damping"></a>

### 2. `mate_damping.py` — Teleoperation with fixed damping

**Purpose**: [mate_damping.py](mate_damping.py) adds **fixed damping** to six leader joints while retaining seven-axis position teleoperation. It does not adjust damping from follower torque and is not load feedback.

**Run**:

```bash
python python-sdk/mate_damping.py
```

**Configure**: Edit the port, CAN name, gripper switch and target rate in this script's `main()`, using the same four names shown above. Edit fixed damping at the initialization `set_damping()` calls; current settings are:

| Leader ID | Part | Fixed setting |
| --- | --- | --- |
| 0 | J1 | `set_damping(..., power=0)` |
| 1–2 | J2–J3 | 200 mW |
| 3–5 | J4–J6 | 100 mW |
| 6 | Gripper | No gripper damping applied |

Do not add `--feedback-enable`; this script has no corresponding CLI option. Values were checked against source; feel was not hardware-tested in this documentation change.

<a id="feedback"></a>

### 3. `piper_gripper_feedback.py` — Teleoperation with gripper feedback

**Purpose**: [piper_gripper_feedback.py](piper_gripper_feedback.py) integrates seven-axis teleoperation with **gripper-only load feedback** and optional gripper HOLD. Only leader gripper ID 6 receives damping and HOLD commands.

**Run**:

```bash
# Teleoperation + actual gripper damping
python python-sdk/piper_gripper_feedback.py --feedback-enable

# Teleoperation + gripper damping and HOLD
python python-sdk/piper_gripper_feedback.py --feedback-enable --hold-enable

# Set leader port, follower CAN interface and loop rate
python python-sdk/piper_gripper_feedback.py --port /dev/ttyUSB0 --can can0 --rate 30 --feedback-enable

# Teleoperation + calculation only; no gripper damping output
python python-sdk/piper_gripper_feedback.py
```

**Omitting `--feedback-enable` still teleoperates the follower**; it only suppresses gripper damping on the leader.

Processing: read Piper gripper CAN torque feedback → filter and deadzone/load confirmation → select a heavier closing or lighter opening target from leader motion → power filtering and slew limits → write leader gripper damping. Direction changes preserve torque filter history.

**Gripper HOLD** is off by default and requires both flags. When rounded damping reaches 1500 mW and stays there for 1.5 s with fresh feedback, the script locks leader gripper ID 6 and keeps the last follower gripper target. The six arm joints continue following. Open the leader gripper in three small steps of about 0.2° to unlock. Opening travel can accumulate from smaller readings. Closing motion or a single jump larger than 0.5° resets the gesture count. HOLD and gesture recognition still need hardware validation.

**Configure**: feel parameters are at the top of the file; restart after editing:

| Parameter | Current value | Purpose |
| --- | --- | --- |
| `DEFAULT_POWER_MW` | 1500 mW | Total closing damping cap |
| `GRIPPER_BASE_POWER_MW` | 20 mW | Baseline damping in both directions |
| `GRIPPER_DEADZONE_NM` | 0.15 Nm | Base load threshold |
| `GRIPPER_FULL_SCALE_NM` | 0.30 Nm | Excess torque for the full damping increment |
| `GRIPPER_OPEN_RATIO` | 0.20 | Opening fraction of the load-dependent increment |
| `GRIPPER_OPEN_MAX_POWER_MW` | 240 mW | Opening target cap |

Logs show states such as `HEAVY_LOAD` / `LIGHT_LOAD`, raw/filtered torque, effective deadzone, target and calculated output power. Nm describes feedback torque; mW is a leader SDK damping parameter. They are not interchangeable. Use the current script values when tuning feel. Load estimation, communication and physical feel remain uncalibrated on hardware.

<a id="full-feedback"></a>

### 4. `piper_feedback.py` — Teleoperation with joint/gripper feedback

**Purpose**: [piper_feedback.py](piper_feedback.py) combines the six-joint dynamics model, gripper feedback and optional HOLD. It independently teleoperates all seven axes; `--part` selects feedback coverage. No other controller above needs to run alongside it.

**Run**:

```bash
# Teleoperation + six-joint and gripper damping (default part=both)
python python-sdk/piper_feedback.py --feedback-enable

# Teleoperation + six-joint damping only
python python-sdk/piper_feedback.py --part joints --feedback-enable

# Teleoperation + gripper damping only
python python-sdk/piper_feedback.py --part gripper --feedback-enable

# Teleoperation + calculation only; no damping or HOLD output
python python-sdk/piper_feedback.py

# Enable gripper-only HOLD and keep the six arm joints following
python python-sdk/piper_feedback.py --part gripper --feedback-enable --gripper-hold-enable

# Explicitly enable global stall HOLD and target freezing
python python-sdk/piper_feedback.py --feedback-enable --hold-enable
```

`--part` **selects feedback coverage only; seven-axis teleoperation continues**. Omitting `--feedback-enable` still sends follower position targets, but applies no leader damping. Both HOLD modes default to off and require `--feedback-enable`. Use `--gripper-hold-enable` for the same 1500 mW, 1.5 s lock and three-step opening release as the standalone gripper script. Use `--hold-enable` for global stall HOLD, which can lock all seven leader servos and freeze all follower targets. Select one HOLD mode per run.

Joint processing is CAN current feedback → fixed-coefficient drive-torque estimate → subtract URDF rigid-body model torque → residual filtering, deadzone and confirmation → leader damping. Gripper processing uses the CAN torque field directly, with heavier closing and lighter opening. Residuals can still include friction, model error and noise; they are not accurate external-force measurements.

**Configure**: common CLI settings are below. Run `python python-sdk/piper_feedback.py --help` for the remaining gripper feel options.

| Parameter | Current default | Purpose |
| --- | --- | --- |
| `--port` | `/dev/ttyUSB0` | Leader serial port |
| `--can` | `can0` | Follower CAN interface |
| `--rate` | 100 Hz | Target loop frequency; accepts 1–200 Hz |
| `--part` | `both` | `joints` / `gripper` / `both` feedback coverage |
| `--feedback-enable` | Off | Apply actual damping output |
| `--hold-enable` | Off | Enable global stall HOLD; requires feedback enabled |
| `--gripper-hold-enable` | Off | Enable gripper HOLD with `--part gripper` or `both`; requires feedback and a 1500 mW gripper cap |
| `--arm-max-power-mw` | 1200 mW | Ordinary damping cap per arm axis; accepts 400–1500 mW |
| `--gripper-max-power-mw` | 1500 mW | Gripper closing damping cap; accepts 400–1500 mW |
| `--gripper-full-scale-nm` | 0.30 Nm | Gripper excess torque for full output |
| `--urdf` | `feedback-model/piper.urdf` | Default model relative to the script; read for joint feedback |

Joint feedback requires `numpy` and the bundled [Piper URDF](feedback-model/piper.urdf), modeled with an upright fixed base, stock gripper and no added payload. Preserve the [model source record](feedback-model/SOURCE.txt) and [original license](feedback-model/LICENSE). Loading the model checks SHA256; an independently verified replacement requires both `--urdf PATH --model-sha256 HASH`. `--part gripper` does not read the URDF, although the file still imports `numpy` at startup.

Both scripts default to a 1500 mW gripper cap and a 0.30 Nm gripper full scale. See the [feedback script guide](force-feedback/README.md) for the full algorithm, guards and parameter tables. Settings were checked against source; model fit, torque calibration, HOLD and physical feedback feel still require hardware validation.

<a id="web-feedback"></a>

### 5. `piper_feedback_web.py` — Teleoperation with a live browser monitor

The hardware mode runs seven-axis teleoperation and serves a read-only dashboard. Use the same dependencies and connection setup as the combined controller. Keep the dashboard HTML file next to the Web script. [Web controller](piper_feedback_web.py) · [Dashboard HTML](piper_feedback_web.html)

```bash
# Preview the dashboard with synthetic data and no hardware
python python-sdk/piper_feedback_web.py --demo

# Teleoperate and apply joint and gripper feedback
python python-sdk/piper_feedback_web.py --feedback-enable

# Teleoperate with gripper damping and gripper HOLD
python python-sdk/piper_feedback_web.py --part gripper --feedback-enable --gripper-hold-enable
```

Open [http://127.0.0.1:8765/](http://127.0.0.1:8765/) or the URL printed at startup. The dashboard shows target and measured positions, torque, filtered residual, deadzone, calculated damping, the last command's power parameter and feedback age. The chart displays the last 20 seconds for the selected axis. The control state distinguishes gripper HOLD from global HOLD.

Hardware mode sends follower position targets even when `--feedback-enable` is omitted. It uses the [combined controller's defaults](#full-feedback), including a 100 Hz loop target and a 1500 mW gripper cap. `--gripper-hold-enable` locks only the leader gripper after rounded damping stays at 1500 mW for 1.5 s. Three opening steps of about 0.2° release it. `--hold-enable` selects global stall HOLD. Select one HOLD mode and include `--feedback-enable`.

| Web option | Default | Purpose |
| --- | --- | --- |
| `--web-host` | `127.0.0.1` | HTTP listen address |
| `--web-port` | `8765` | HTTP port; use `0` to allocate an available port |
| `--demo` | Off | Serve simulated data without opening serial or CAN; incompatible with diagnostics and feedback/HOLD flags |

Press `Ctrl+C` in the terminal to stop the server and controller. Closing the browser tab leaves the script running. The demo page and data endpoint were tested locally, and hardware-mode HOLD was tested with simulated devices. Physical following and feedback feel still need hardware validation.

<a id="dual"></a>

## 🦾 Dual-arm teleoperation (2 control 2)

[piper_pipermate_dual.py](piper_pipermate_dual.py) extends the position mapping from `piper_pipermate.py`: two PiPER-Mate leaders independently control two Piper followers, including grippers by default. It unlocks the leaders and applies no force feedback or fixed damping. This is an additional dual-arm entry; the single-arm controllers above remain alternatives.

Connect two separate UART devices and two separate CAN interfaces. The example maps `/dev/ttyUSB0` → `can0` on the left and `/dev/ttyUSB1` → `can1` on the right. Confirm CAN adapter identities before activation; use stable `/dev/serial/by-id/…` leader paths when available. Enable both followers separately as described above, then run:

```bash
bash can_activate.sh can0 1000000
bash can_activate.sh can1 1000000
python python-sdk/piper_pipermate_dual.py \
  --left-port /dev/ttyUSB0 --left-can can0 \
  --right-port /dev/ttyUSB1 --right-can can1 \
  --rate 100
```

Use `--no-gripper` to read/control only six joints per side. `--rate` accepts 1–200 Hz; 100 Hz is the default software target. Each side retains the original six-joint limits/directions and 0–45° → 0–80 mm gripper conversion, without additional gripper clipping. Both complete finite leader samples and SDK CAN health are checked before either side is sent. Duplicate UART paths (including symlink aliases) and CAN names are rejected.

Raised I/O errors or reported CAN health failures end the process and attempt to close both sides. The SDK can swallow send errors; its health signals do not acknowledge each target or detect all link failures immediately. Left/right writes are sequential, with no hard synchronization guarantee. `Ctrl+C` closes connections; it does not disable followers, return them home or provide an emergency stop. Do not run another controller on these devices.

Simulation tests cover routing, mapping, incomplete/nonfinite reads, reported CAN faults and partial-startup/cleanup failures. Physical following, stopping, actual loop rate and communication-loss behavior still need hardware validation.

<a id="mapping"></a>

## ↔️ Shared mapping and control mode

### Joint-angle conversion

The single-arm controllers use this position mapping. IDs 0–5 correspond to J1–J6; transmitted joint units are 0.001°.

| Joint | Angle limits | Radian limits (approx.) | Direction |
| --- | --- | --- | --- |
| Joint1 | -150° ~ 150° | -2.6179 ~ 2.6179 | Reversed |
| Joint2 | 0° ~ 180° | 0 ~ 3.14 | Forward |
| Joint3 | -170° ~ 0° | -2.967 ~ 0 | Forward |
| Joint4 | -100° ~ 100° | -1.745 ~ 1.745 | Reversed |
| Joint5 | -70° ~ 70° | -1.22 ~ 1.22 | Forward |
| Joint6 | -120° ~ 120° | -2.09439 ~ 2.09439 | Reversed |

### Gripper control

ID 6 uses a 0–45° to 0–0.08 m conversion, then converts to micrometres for the gripper command. This conversion has no additional explicit clamp; check actual trigger travel before use. Gripper position commands and their fixed torque field do not implement gripper-load feedback.

### Control mode

The single-arm controllers pass `ctrl_mode=0x01`, `move_mode=0x01`, `move_spd_rate_ctrl=100` and `is_mit_mode=0xAD` to the Piper SDK. Interpret these values against the matching SDK/firmware.

<a id="scripts"></a>

## 🛠️ CAN utility scripts

These scripts are in the repository root.

| Script | Purpose |
| --- | --- |
| [can_activate.sh](../can_activate.sh) | Activate one interface, set bitrate, rename and match USB hardware addresses |
| [can_config.sh](../can_config.sh) | Single/multiple CAN configuration, USB port mapping and bitrate setup |
| [can_muti_activate.sh](../can_muti_activate.sh) | Multiple-device configuration, duplicate-name checks and interactive confirmation |
| [find_all_can_port.sh](../find_all_can_port.sh) | List CAN interfaces and USB port information |

<a id="troubleshooting"></a>

## 🔧 Troubleshooting

### Common issues

| Issue | Check |
| --- | --- |
| CAN interface missing | Check adapter connection, run `bash find_all_can_port.sh`, and verify USB mapping |
| Serial permission denied | Check device group ownership and `dialout` membership in the connection guide |
| PiPER Mate connection failure | Check `/dev/ttyUSB0`, device permissions and Fashion Star SDK installation |
| Follower does not track | Check CAN name, bitrate, follower enable state and firmware |

### Debug output

The original teleoperation script prints mapped joint/gripper targets and errors. These values are not independently measured follower positions; the original script does not report achieved frequency. Serial or OS errors can exit the loop; other read errors may return an empty state and continue.

[Connection and troubleshooting guide](../docs/README.md#connect).

<a id="safety"></a>

## 🛑 Operation and stopping

1. **Before motion**: check leader/follower starting poses, connections and available workspace.
2. **Stopping**: `Ctrl+C` requests exit and connection cleanup; it is not a hardware emergency stop. Scripts do not automatically disable or home the follower.
3. **Leader damping**: teleoperation only unlocks the leader at startup; the fixed-damping and gripper-feedback scripts change leader resistance.
4. **Joint limits**: soft limits constrain six joint targets; they do not guarantee collision, pinch or disconnection protection.
5. **Run one controller**: these scripts share serial/CAN connections and must not run together.

Hardware communication, stopping, tracking accuracy and feedback feel have not completed a common hardware validation procedure.

[First motion, stopping and validation status](../docs/README.md#operation).

<a id="license"></a>

## 📄 License

A project-wide software/hardware license is pending. See [LICENSE.md](../LICENSE.md) for existing component scopes. The older README statement of a blanket MIT license is not a project-wide license grant.

<a id="contributing"></a>

## 🤝 Contributing

Issues and pull requests are welcome. For control reports, include SDK/firmware versions, command, parameters and logs, and state whether hardware was tested.

<a id="contact"></a>

## 📬 Contact

[Contact maintainers through Issues](https://github.com/servodevelop/piper-mate/issues).
