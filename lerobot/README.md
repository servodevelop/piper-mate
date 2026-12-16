# PiPER-Mate and PiPER with LeRobot

[← Parent](../README.md)　|　🌐 **English** / [简体中文](README.zh.md)

**On this page:**

- [🧩 Compatibility and calibration](#scope)
- [📦 Install the framework and adapters](#install)
- [🦾 Teleoperate](#teleoperate)
- [🦾 Dual-arm teleoperation and recording](#dual)
- [📷 Add a camera and record](#record)
- [↩️ Replay a recorded episode](#replay)
- [🧠 Train an ACT policy](#train)
- [🤖 Evaluate your policy](#evaluate)

<a id="scope"></a>

## 🧩 Compatibility and calibration

This workflow uses the [Fashion Star LeRobot fork](https://github.com/servodevelop/lerobot) and the two adapters in this repository. The installation pins framework commit `549afd5f11c19281f9a93466624afd18998f98d2`, whose plugin discovery and CLI entry points were inspected. This is a reproducible source reference, **not a hardware-qualified release**. Python 3.10 on Ubuntu 22.04 is the documentation target; current upstream LeRobot and Jetson compatibility are not established here.

- [Leader package](lerobot_teleoperator_pipermate/): source version `0.0.5`; UART port and baudrate are configurable.
- [Follower package](lerobot_robot_piper/): source version `0.0.2`; the implementation honors `can_name`. Follower enabling times out after 10 seconds by default (`enable_timeout_s`).
- Both adapters return `True` from `is_calibrated` and have empty `calibrate()` methods. They do **not** guide you through calibration or save calibrated offsets.
- The leader unlocks IDs 0–6 and calls `ResetLoop` during connection. The follower enables itself during connection. Verify mechanical zero and joint directions before starting; review [first-motion guidance](../docs/README.md#operation).

The two adapters are installed from this checkout so the documentation and code refer to the same versions. Do not mix them with unknown versions installed from PyPI.

<a id="install"></a>

## 📦 Install the framework and adapters

Complete [USB and CAN setup](../docs/README.md#connect), install Conda, then run from the piper-mate repository root. The framework clone is a sibling directory:

```bash
conda create -n pipermate-lerobot python=3.10 -y
conda activate pipermate-lerobot
conda install -c conda-forge ffmpeg=7.1.1 -y
git clone https://github.com/servodevelop/lerobot.git ../lerobot-framework
git -C ../lerobot-framework checkout 549afd5f11c19281f9a93466624afd18998f98d2
python -m pip install -e ../lerobot-framework
python -m pip install -e ./lerobot/lerobot_robot_piper -e ./lerobot/lerobot_teleoperator_pipermate
python -m pip check
```

The adapter dependencies include `fashionstar-uart-sdk>=1.3.6`, `python-can` and `piper_sdk`. There is no fully pinned dependency lockfile yet. Save `python -m pip freeze` and the firmware versions with your test results.

<a id="teleoperate"></a>

## 🦾 Teleoperate

The follower may move as soon as the command connects. Begin without a payload and keep the stop control reachable:

```bash
lerobot-teleoperate \
  --robot.type=lerobot_robot_piper \
  --robot.can_name=can0 \
  --robot.id=piper_follower \
  --teleop.type=lerobot_teleoperator_pipermate \
  --teleop.port=/dev/ttyUSB0 \
  --teleop.id=pipermate_leader
```

Leader joints are direction-corrected and clamped. The trigger angle is multiplied by 2 and clamped to 0–100 before the follower conversion. This differs from the direct Python workflow; verify your follower gripper range.

<a id="dual"></a>

## 🦾 Dual-arm teleoperation and recording

The same two installed packages also register `lerobot_robot_piper_dual` and `lerobot_teleoperator_pipermate_dual`. Re-run the editable-install command after updating this checkout. No framework source edits or extra adapter package are needed. Configure two distinct UART devices and activate two distinct CAN interfaces at 1000000 bit/s using the connection guide above. Left controls left and right controls right; neither leader receives force feedback.

```bash
lerobot-teleoperate \
  --robot.type=lerobot_robot_piper_dual \
  --robot.left_can_name=can0 \
  --robot.right_can_name=can1 \
  --robot.id=piper_dual_follower \
  --teleop.type=lerobot_teleoperator_pipermate_dual \
  --teleop.left_port=/dev/ttyUSB0 \
  --teleop.right_port=/dev/ttyUSB1 \
  --teleop.id=pipermate_dual_leader
```

There are 14 position features: `left_Joint_1.pos` through `left_Joint_6.pos`, `left_Gripper.pos`, and the corresponding `right_` features. Each side uses the single-arm LeRobot mapping above, including trigger ×2 clipped to 0–100. This differs from the direct Python gripper mapping. Leader connection unlocks and resets both leaders; follower connection enables both followers with a configurable `--robot.enable_timeout_s=10` timeout per arm. Verify both mechanical zeroes before connection.

To record one dataset with both arms and a shared front camera:

```bash
lerobot-record \
  --robot.type=lerobot_robot_piper_dual \
  --robot.left_can_name=can0 \
  --robot.right_can_name=can1 \
  --robot.id=piper_dual_follower \
  --robot.cameras="{front: {type: opencv, index_or_path: /dev/video0, width: 640, height: 480, fps: 30}}" \
  --teleop.type=lerobot_teleoperator_pipermate_dual \
  --teleop.left_port=/dev/ttyUSB0 \
  --teleop.right_port=/dev/ttyUSB1 \
  --teleop.id=pipermate_dual_leader \
  --display_data=true \
  --dataset.repo_id=local/pipermate-dual-pick \
  --dataset.single_task="Pick up the cube with both arms" \
  --dataset.num_episodes=10 \
  --dataset.episode_time_s=30 \
  --dataset.reset_time_s=30 \
  --dataset.push_to_hub=false
```

Camera names belong to the combined robot and must not collide with motor feature names. Recording, replay, training and evaluation require this same 14-axis schema; single-arm datasets/policies are not interchangeable. For dual replay/evaluation use the dual robot type and both CAN flags above, with the dual dataset/checkpoint and matching camera configuration.

Both sides' action completeness, finite values and SDK CAN health are checked before sending either target. Writes are sequential, without a hard synchronization guarantee. The SDK may swallow send errors; health checks do not acknowledge delivery or detect all failures immediately. On a raised connection error, startup attempts to close both arms and cameras. Disconnect closes ports without disabling followers; `Ctrl+C` is not an emergency stop.

Adapters return clamped command values, not measured achieved positions. The pinned framework records the action before `send_action`, ignoring its return; check policy/action processing before using out-of-range targets. Leader teleoperation outputs are already clamped. Automated tests exercise the framework factory and simulated UART/CAN/cameras; physical teleoperation, camera capture, dataset collection and achieved timing remain unverified.

<a id="record"></a>

## 📷 Add a camera and record

Find a camera and replace `/dev/video0` with the actual path. Keep its name, resolution, viewpoint and lighting consistent between collection and evaluation:

```bash
lerobot-find-cameras opencv
```

The following example records 10 episodes locally and does not upload a dataset. `local/pipermate-pick` is an example dataset identifier:

```bash
lerobot-record \
  --robot.type=lerobot_robot_piper \
  --robot.can_name=can0 \
  --robot.id=piper_follower \
  --robot.cameras="{front: {type: opencv, index_or_path: /dev/video0, width: 640, height: 480, fps: 30}}" \
  --teleop.type=lerobot_teleoperator_pipermate \
  --teleop.port=/dev/ttyUSB0 \
  --teleop.id=pipermate_leader \
  --display_data=true \
  --dataset.repo_id=local/pipermate-pick \
  --dataset.single_task="Pick up the cube" \
  --dataset.num_episodes=10 \
  --dataset.episode_time_s=30 \
  --dataset.reset_time_s=30 \
  --dataset.push_to_hub=false
```

Use the recording UI to complete or discard episodes. Check the recorded images and joint trajectories before collecting a larger dataset. Ten episodes demonstrate the workflow; they do not imply sufficient training coverage.

<a id="replay"></a>

## ↩️ Replay a recorded episode

Replay commands move the follower without live leader guidance. Clear the workspace and confirm the recorded initial pose before running:

```bash
lerobot-replay \
  --robot.type=lerobot_robot_piper \
  --robot.can_name=can0 \
  --robot.id=piper_follower \
  --dataset.repo_id=local/pipermate-pick \
  --dataset.episode=0
```

<a id="train"></a>

## 🧠 Train an ACT policy

Use a CUDA-capable training environment. If the CUDA check returns `False`, follow the [official PyTorch installation instructions](https://pytorch.org/get-started/locally/) for your platform before training:

```bash
python -c "import torch; print(torch.cuda.is_available())"
lerobot-train \
  --dataset.repo_id=local/pipermate-pick \
  --policy.type=act \
  --policy.device=cuda \
  --policy.push_to_hub=false \
  --output_dir=outputs/train/act_pipermate_pick \
  --job_name=act_pipermate_pick \
  --wandb.enable=false
```

Resume from a saved checkpoint:

```bash
lerobot-train \
  --config_path=outputs/train/act_pipermate_pick/checkpoints/last/pretrained_model/train_config.json \
  --resume=true
```

This repository does not distribute a tested PiPER-Mate pretrained policy. Training duration and success rate depend on the dataset, hardware and environment.

<a id="evaluate"></a>

## 🤖 Evaluate your policy

Use the same camera layout and task as training. The following command runs the policy on the physical follower and records evaluation data locally:

```bash
lerobot-record \
  --robot.type=lerobot_robot_piper \
  --robot.can_name=can0 \
  --robot.id=piper_follower \
  --robot.cameras="{front: {type: opencv, index_or_path: /dev/video0, width: 640, height: 480, fps: 30}}" \
  --dataset.repo_id=local/eval_pipermate-pick \
  --dataset.single_task="Pick up the cube" \
  --dataset.num_episodes=10 \
  --dataset.push_to_hub=false \
  --policy.path=outputs/train/act_pipermate_pick/checkpoints/last/pretrained_model
```

Validate under supervision, with the stop control ready. See [current validation status](../docs/README.md#validation) and the [LeRobot documentation](https://huggingface.co/docs/lerobot/index) for the framework context.
