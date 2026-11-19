# PiPER-Mate 与 PiPER 的 LeRobot 使用指南

[← Parent](../README.zh.md)　|　🌐 [English](README.md) / **简体中文**

**本页导航：**

- [🧩 兼容性与校准](#scope)
- [📦 安装框架与适配器](#install)
- [🦾 遥操作](#teleoperate)
- [🦾 双臂遥操作与采集](#dual)
- [📷 添加相机并采集](#record)
- [↩️ 回放采集回合](#replay)
- [🧠 训练 ACT 策略](#train)
- [🤖 评估策略](#evaluate)

<a id="scope"></a>

## 🧩 兼容性与校准

本路径使用 [Fashion Star LeRobot 分支](https://github.com/servodevelop/lerobot)及本仓库中的两个适配器。安装命令固定到框架提交 `549afd5f11c19281f9a93466624afd18998f98d2`，其插件发现机制和命令入口已核对。这是可复现的源码参考，**不是经过实机验证的发布版本**。文档目标环境为 Ubuntu 22.04、Python 3.10；尚未确认与最新上游 LeRobot 或 Jetson 的兼容性。

- [主臂包](lerobot_teleoperator_pipermate/)：源码版本 `0.0.5`，可配置 UART 端口及波特率。
- [从臂包](lerobot_robot_piper/)：源码版本 `0.0.2`；实现按 `can_name` 打开接口。从臂使能默认在 10 秒后超时（`enable_timeout_s`）。
- 两个适配器的 `is_calibrated` 都返回 `True`，`calibrate()` 都为空，**不会**引导校准或保存校准偏移。
- 主臂连接时解锁 ID 0–6 并调用 `ResetLoop`；从臂连接时自动使能。开始前必须核对机械零位与关节方向，并阅读[首次运动说明](../docs/README.zh.md#operation)。

两个适配器从当前工作区安装，保证文档与源码版本对应。不要与来源不明的 PyPI 安装版本混用。

<a id="install"></a>

## 📦 安装框架与适配器

先完成 [USB 与 CAN 设置](../docs/README.zh.md#connect)并安装 Conda，然后在 piper-mate 仓库根目录执行。框架克隆到同级目录：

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

适配器依赖包括 `fashionstar-uart-sdk>=1.3.6`、`python-can` 和 `piper_sdk`。目前没有完全锁定的依赖文件；请随测试结果记录 `python -m pip freeze` 和固件版本。

<a id="teleoperate"></a>

## 🦾 遥操作

命令连接成功后从臂可能立即运动。请先空载运行，并确保能随时操作停止装置：

```bash
lerobot-teleoperate \
  --robot.type=lerobot_robot_piper \
  --robot.can_name=can0 \
  --robot.id=piper_follower \
  --teleop.type=lerobot_teleoperator_pipermate \
  --teleop.port=/dev/ttyUSB0 \
  --teleop.id=pipermate_leader
```

主臂关节会进行方向转换及限幅。手柄角度乘以 2 并限制在 0–100 后，再由从臂换算。这与直接 Python 路径不同，请核对实际从臂夹爪行程。

<a id="dual"></a>

## 🦾 双臂遥操作与采集

同样两个已安装的包还会注册 `lerobot_robot_piper_dual` 和 `lerobot_teleoperator_pipermate_dual`。更新仓库后重新执行可编辑安装命令，无需修改框架源码或额外安装适配器包。按前述连接指南配置两个不同串口，并以 1000000 bit/s 激活两个不同 CAN 接口。左主臂控制左从臂，右主臂控制右从臂；两侧均不向主臂输出力反馈。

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

共 14 个位置特征：`left_Joint_1.pos` 至 `left_Joint_6.pos`、`left_Gripper.pos`，以及对应的 `right_` 特征。每侧沿用上述单臂 LeRobot 映射，包含手柄角度 ×2 并限制在 0–100；这与直接 Python 的夹爪映射不同。连接时会解锁并重置两个主臂，从臂连接时自动使能，每臂超时可通过 `--robot.enable_timeout_s=10` 设置。连接前核对两侧机械零位。

把双臂和共享前置相机采集到同一个数据集：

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

相机名称属于组合机器人，不能与电机特征名称冲突。采集、回放、训练和评估须保持相同的 14 轴结构，单臂数据集／策略不能直接混用。双臂回放／评估时使用上述双臂机器人类型和两个 CAN 参数，并使用双臂数据集／检查点及匹配的相机配置。

发送任一目标前，会先检查两侧动作完整性、有限数值及 SDK CAN 健康状态。左右顺序写入，不保证硬同步。SDK 可能吞掉发送错误；健康检查不代表送达确认，也无法立即识别全部故障。启动期间抛出连接异常时，会尝试关闭双臂及相机。断开仅关闭端口，不关闭从臂使能；`Ctrl+C` 不等于硬件急停。

适配器返回限幅后的指令值，不是实测达到的位置。固定版本框架记录 `send_action` 前的动作，忽略其返回值；使用越界目标前须检查策略／动作处理过程。主臂遥操作输出已限幅。自动化测试覆盖框架工厂和模拟 UART／CAN／相机；实体遥操作、相机采集、数据集录制及实际时序仍未验证。

<a id="record"></a>

## 📷 添加相机并采集

查找相机，并用实际路径替换 `/dev/video0`。采集和评估时保持相机名称、分辨率、视角及照明一致：

```bash
lerobot-find-cameras opencv
```

以下示例在本地采集 10 个回合，不上传数据集。`local/pipermate-pick` 为示例数据集标识：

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

通过采集界面完成或丢弃回合。扩大数据规模前先检查图像与关节轨迹。10 个回合用于说明流程，不代表训练数据已经充分。

<a id="replay"></a>

## ↩️ 回放采集回合

回放时从臂会按记录运动，不再由主臂实时引导。运行前清理工作区并确认记录的初始姿态：

```bash
lerobot-replay \
  --robot.type=lerobot_robot_piper \
  --robot.can_name=can0 \
  --robot.id=piper_follower \
  --dataset.repo_id=local/pipermate-pick \
  --dataset.episode=0
```

<a id="train"></a>

## 🧠 训练 ACT 策略

使用支持 CUDA 的训练环境。若 CUDA 检查返回 `False`，先按 [PyTorch 官方安装说明](https://pytorch.org/get-started/locally/)为你的平台配置环境：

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

从已保存的检查点继续训练：

```bash
lerobot-train \
  --config_path=outputs/train/act_pipermate_pick/checkpoints/last/pretrained_model/train_config.json \
  --resume=true
```

本仓库没有发布经过验证的 PiPER-Mate 预训练策略。训练时间和成功率取决于数据集、硬件与环境。

<a id="evaluate"></a>

## 🤖 评估策略

沿用训练时的相机布局和任务。以下命令在实体从臂上执行策略，并在本地保存评估数据：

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

评估时需要现场监控，并准备停止装置。请查看[当前验证状态](../docs/README.zh.md#validation)，框架背景参阅 [LeRobot 文档](https://huggingface.co/docs/lerobot/index)。
