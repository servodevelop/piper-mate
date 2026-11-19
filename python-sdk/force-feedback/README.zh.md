# Piper 力反馈脚本说明

[← Parent](../README.zh.md)　|　🌐 [English](README.md) / **简体中文**

**本页导航：**

- [🧭 认识主臂与从臂](#overview)
- [📦 本地 URDF 与模型](#model)
- [⚙️ 惯性、摩擦与扩展方法](#dynamics)
- [📡 CAN、SDK 与负载估计](#signals)
- [🧮 完整计算链条](#chain)
- [▶️ 反馈模式与运行](#run)
- [✋ HOLD 的作用](#hold)
- [📋 全部脚本参数](#parameters)
- [🧪 验证状态与代码定位](#validation)

<a id="overview"></a>

## 🧭 认识主臂与从臂

本说明对应 [piper_feedback.py](../piper_feedback.py)，全部运行逻辑都在该单文件内。你手里操作的是 **PiPER-Mate 主臂**，实际抓取物体的是 **Piper 从臂**。主臂角度控制从臂运动；从臂负载估计信号反过来调整主臂阻尼。原 [piper_pipermate.py](../piper_pipermate.py) 不需要同时运行，否则会抢占同一个串口。

当前输出是随负载变化的阻力，不是把外力方向和大小原样传回。Nm 是力矩估计单位，mW 是主臂 SDK 的功率参数，两者不是同一物理量。

<a id="model"></a>

## 📦 本地 URDF 与模型

**URDF 已存放在本地：** [feedback-model/piper.urdf](../feedback-model/piper.urdf)。不是每次运行时联网下载。它来自官方 [AgileX Piper 模型](https://github.com/agilexrobotics/agx_arm_urdf/tree/main/piper)，对应无后缀 Piper，合并标准夹爪并将其移动关节固定在闭合位置；质量和惯量仍保留。参见[来源记录](../feedback-model/SOURCE.txt)及[原始许可](../feedback-model/LICENSE)。

文件中有质量 `mass`、质心位置及姿态 `inertial/origin`、惯量矩阵 `inertia`、关节位置／轴／限位。实际检查为 13 个 link、11 个惯性块、0 个关节 `dynamics` 块。质量参数总和为 4.70955408133 kg，是模型合计值，不是对你的实物称重结果。网格引用仍在文件中，但力矩计算不加载 STL/DAE，也不需要 ROS。

脚本相对自身路径读取 URDF，并校验 SHA256：

```text
25eabe478d6ed81b450433616974e337c815a75974a6a505f7567e44ca99276c
```

仅夹爪反馈不创建或读取 URDF 模型。只要启用六关节反馈，就需要本地 URDF。更换经核对的模型可用 `--urdf PATH --model-sha256 HASH`。

<a id="dynamics"></a>

## ⚙️ 惯性、摩擦与扩展方法

**当前没有忽略连杆惯性。** 已实现的刚体逆动力学可写成下式；`q` 是角度、`qd` 是角速度、`qdd` 是角加速度，`M` 是随姿态变化的惯性矩阵，`C` 描述运动耦合，`g` 是重力支撑力矩。代码通过递归刚体受力求和计算，不显式生成 M/C 矩阵。

```text
model_torque = M(q) * qdd + C(q, qd) * qd + g(q)
```

| 项目 | 当前实现 | 来源／缺口 |
| --- | --- | --- |
| 重力 / Gravity | 已包含 | URDF 质量、质心、关节变换 |
| 连杆惯性 / Link inertia | 已包含 | URDF inertia + 质量分布 |
| 运动耦合 / Motion coupling | 已包含 | 刚体速度、角速度、加速度项 |
| 摩擦 / Friction | 未辨识、未补偿 | 当前文件无 dynamics；代码也不解析该字段 |
| 额外电机／减速器惯量 / Extra actuator inertia | 未单独辨识 | 不得与 URDF 已包含的惯性重复计算 |
| 额外工具／载荷 / Added tool or payload | 未建模 | 默认正装基座、标准夹爪、无额外载荷 |

如果考虑摩擦和额外传动惯量，可扩展为以下形式。这里 `load_torque` 定义为“外载使电机额外付出的力矩”；若使用“环境施加给机器人”的力矩定义，符号相反。

```text
drive_torque = M(q) * qdd + C(q, qd) * qd + g(q)
               + friction(qd) + J_extra * qdd + load_torque
friction(qd) = Fc * tanh(qd / v_s) + Fv * qd + offset
improved_residual = measured_drive_torque - model_torque
                    - friction(qd) - J_extra * qdd
```

`Fc` 是库仑摩擦幅值，`Fv` 是黏性摩擦系数，`v_s` 控制换向平滑，`offset` 是偏置，`J_extra` 是尚未包含在 URDF 中、折算到关节侧的额外惯量。这是候选扩展，不是当前已启用功能；简单 tanh 模型也不能准确描述所有静摩擦。

添加步骤：先核对电流到关节力矩的比例、正负号和偏置；再记录空载的正反向多速度运动，扣掉现有模型后拟合每轴摩擦；如仍有加减速相关误差，再辨识额外惯量。用未参与拟合的空载轨迹和已知外载验证，最后才将参数及其减法加入 `JointFeedback.update()`。电机转子折算惯量常含减速比平方关系，不能把电机侧惯量直接作为关节侧惯量，也不能重复计入。

固定加装的工具如果要视为机器人本体，应补入模型；正在抓取的物体如果正是你希望感受到的负载，就不应自动把它的全部影响扣掉，否则会同时消除希望保留的重量反馈。

URDF 格式可以存 `dynamics` 中的 damping/friction，但这不代表其中有经过实机测量的摩擦模型。[URDF 解析器支持这些字段](https://github.com/ros/urdfdom/blob/master/urdf_parser/src/joint.cpp)。**只往 URDF 填摩擦数值不会让本脚本自动使用它们，还需要改解析与计算代码。**

<a id="signals"></a>

## 📡 CAN、SDK 与负载估计

电机电流与输出力矩有关，因此电机驱动状态可用于估计驱动力矩。这里不是额外安装的关节力矩传感器，也不是直接读取物体重量。Piper SDK 的[高速反馈实现](https://github.com/agilexrobotics/piper_sdk/blob/master/piper_sdk/piper_msgs/msg_v2/feedback/arm_feedback_high_spd.py)用固定系数换算电流；[夹爪反馈](https://github.com/agilexrobotics/piper_sdk/blob/master/piper_sdk/piper_msgs/msg_v2/feedback/arm_feedback_gripper.py)则提供力矩字段。下面只演示读取已经连接的 `piper` 对象，不是完整启动程序：

```python
high_speed = piper.GetArmHighSpdInfoMsgs()
tau_j1_nm = high_speed.motor_1.effort / 1000.0

gripper = piper.GetArmGripperMsgs()
tau_gripper_nm = gripper.gripper_state.grippers_effort / 1000.0
```

SDK 返回的这两个字段要除以 1000 才得到 Nm。**SDK 读驱动状态不需要 URDF；六关节要从驱动力矩中扣掉自重和运动部分，才需要 URDF。** 举例：电机估计输出 4 Nm，当前姿态和运动模型需要 3 Nm，剩余 1 Nm 可能与外载有关，但也混有摩擦、参数误差和噪声。

本脚本实际使用独立 python-can SocketCAN 监听，逐帧记录真实接收时间，避免 SDK 汇总缓存掩盖某一轴断帧。按 `piper_feedback.py` 中的标准版 Piper 参数，用电流 A × K × B × C 估算关节侧力矩。位置帧、力矩帧分别检查时间，不能拿旧力矩配新位置冒充新反馈。

<a id="chain"></a>

## 🧮 完整计算链条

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

六关节仍按上面的公式计算：有符号残差滤波 0.12 s，预热 0.25 s，连续超死区确认 0.10 s，功率滤波 0.06 s，上升限制 5000 mW/s、下降限制 10000 mW/s。持续超死区是负载信号，不等于碰撞。

夹爪不减模型，直接使用电机力矩。`smooth-directional-v2` 的目标是“接触较快感知、力感平滑建立、张开较轻、合拢较重”，两种方向持续使用同一份力矩滤波信息，与 RS 原来的双向普通阻尼不同：

1. 主臂角度增大表示张开。必须同方向至少 **3 个运动样本**、从首个运动样本起持续至少 **0.06 s**、累计位移至少 **0.2°**，才确认方向。单次跳变后停手不确认；反向运动会重建候选，超过 0.10 s 无有效运动会清候选。单步小于 0.02°不算运动，单步大于 20°或输入间隔超过 0.15 s 不累计。停手保留已确认方向。
2. 张开和合拢都持续更新有符号力矩滤波；方向切换不清 `residual_nm`、`since`、`contact` 或当前功率，也不根据单次目标位置差判断张开。
3. 力矩滤波时间常数为 **0.03 s**。超过有效死区持续 **0.02 s** 后建立负载状态；低于有效死区的 80% 才退出，减少门槛附近反复切换。基础死区仍为 **0.15 Nm**，运动余量不变；启动仍预热 **0.25 s**。
4. 额外满量程从上一版建议的 1.0 Nm 缩小到 **0.30 Nm**，使同样负载产生更明显的阻尼。下式的 `L` 是力矩映射得到的阻尼增量，不是物理机械功率：

```text
L = (max_power - base_power) * clip((abs(filtered_torque) - effective_deadzone) / 0.30, 0, 1)
closing_target = base_power + L
opening_target = base_power + min(opening_cap - base_power, 0.20 * L)
```

默认基础功率 **20 mW**、合拢上限 **1500 mW**、张开上限 **240 mW**。静止滤波力矩 0.30 Nm 时，合拢目标约 **760 mW**，张开目标约 **168 mW**；静止达到约 0.45 Nm 时合拢满输出，张开目标封顶 240 mW。无负载时两种方向均趋近 20 mW，基础功率必须大于 0。

两个方向都经过 **0.03 s** 功率滤波，上升限制 **3500 mW/s**、下降限制 **8000 mW/s**。默认目标频率为 100 Hz，单次更新间隔为 10 ms 时最多上升 35 mW、下降 80 mW；实际步长还受滤波限制。新鲜主臂输入确认张开后，可在等 CAN 前根据保留的负载估计先平滑减阻；这条预处理只减不增，与 CAN 后续计算共用输出时间戳，避免同一轮重复计算时间。缓存 CAN 帧不能提高输出；无效／过旧帧等保护仍允许立即清零。

七轴遥控继续发送当前目标，主臂张开仍控制从臂张开。被动阻尼不会主动推开任一设备。启用 HOLD 后，根据所选模式冻结从臂夹爪目标或全部从臂目标。`LIGHT_LOAD`／`HEAVY_LOAD` 只是负载判据，不是碰撞或接触传感器结论；这些默认值仍需实机标定。

<a id="run"></a>

## ▶️ 反馈模式与运行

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

| 模式 | 普通反馈 | 是否读取 URDF |
| --- | --- | --- |
| --part both | 六关节＋夹爪 | 是 |
| --part gripper | 仅夹爪 | 否 |
| --part joints | 仅六关节，作为额外选项 | 是 |

这满足“全部关节反馈”和“单单夹爪反馈”两种主要用法。`both` 的全部关节包含六个旋转关节和夹爪，共七轴。**选择 gripper 不等于只遥控夹爪：七轴遥控仍继续，整机七轴 CAN／使能检查也仍需要。** 所有依赖仍从文件开头导入。

**两种 HOLD 默认关闭。** 在 `--feedback-enable` 的基础上，用 `--gripper-hold-enable` 启用夹爪 HOLD，或用 `--hold-enable` 启用 RS 全轴堵转 HOLD。

不加 `--feedback-enable` 只是不给主臂施加普通阻尼／HOLD，不是只读模式，仍会解锁主臂、复位主臂多圈计数并遥控从臂。运行前按原 SDK／固件流程使能从臂六轴和夹爪，并完成[连接设置](../../docs/README.zh.md#connect)。

<a id="hold"></a>

## ✋ HOLD 的作用

使用 `--gripper-hold-enable` 时，`GripperHold` 用新鲜 CAN 帧计时。取整后的夹爪阻尼达到 1500 mW 并维持 1.5 秒后，锁定主臂舵机 ID 6，保持从臂夹爪目标，六个关节继续跟随。主臂夹爪沿张开方向移动三次，每次约 0.2° 即可解锁。合拢或单次角度读数跳变超过 0.5° 会清零计数。主臂短暂缺帧会清除手势进度，CAN 数据过期会解除夹爪锁定。此模式仍需实机验证。

全轴堵转 HOLD 流程仅在显式添加 `--hold-enable` 后运行，启用后的判据与 RS 对齐；默认不会进入。普通阻尼的意思是“负载越明显，主臂越难推动”；HOLD 的作用是“从臂持续跟不上时，保持主臂并冻结从臂目标，限制继续推进目标”。它不是同一个死区判据。

1. 对选中反馈轴，角差至少 20°且独立原始力矩负载比至少 0.35。
2. 连续两个 0.5 s 窗口内，朝原目标前进没有超过 0.5°，且角差缩小不足 1°，才认为持续无明显进展。
3. 任一选中轴触发，全部七个主臂舵机请求 1500 mW 保持，从臂继续维持冻结目标。
4. 每个触发轴角差回到 8°以内并持续 0.4 s，才解除该轴触发；所有触发都解除后恢复普通阻尼。

**使用 `--hold-enable` 时，即使选了 `--part gripper`，夹爪堵转也可锁定七个主臂舵机。** 保持期间改变主臂输入不会推进冻结目标；释放检查比较的是冻结目标与从臂实际位置，不是简单“松手就释放”。

HOLD 不会关闭从臂电机，仍会重复发送冻结目标，从臂仍可能对障碍物施力；不是急停、卸力或经过认证的碰撞保护。主臂短暂缺帧会暂停新目标，全轴堵转 HOLD 持续到满足解锁条件或程序退出。主臂超时后程序退出并尝试解锁主臂。退出不自动从臂回零，也不关闭从臂使能。

HOLD 函数与 RS 原逻辑的对应关系：

| 本脚本函数 | 作用 | RS 对应位置 |
| --- | --- | --- |
| `StallHold.update()` | 原始力矩负载滤波、角差／进展检查、触发与释放计时 | `controller.Feedback.update()` |
| `StallHold.holding` | 任意触发轴存在时返回全局保持状态 | `controller.Feedback.holding` |
| `StallHold.interrupt(now)` | 清空观察／释放计时窗口，保留触发轴并记录当前滤波时间 | `controller.Feedback.refresh_damping()` 的缺帧计时处理 |
| `IntegratedFeedback.command_for()` | 实际 HOLD 时返回冻结目标；观察模式继续使用新输入 | `session.Session.send_action()` 的目标选择 |
| `IntegratedFeedback.update()` | 首次触发锁存实际发送目标，全部触发解除后清除 | `session.Session.send_action()` 的 `held_action` 更新 |
| `DampingOutput.apply()` | 全局 HOLD 请求七轴 1500 mW 保持，否则使用普通阻尼／卸力 | `controller.Feedback.apply()` |

第 8 段 `CheckedSerial` / `LeaderConnection` 是通信层，不做 HOLD 判定。它把实际串口错误向上传递，解析本轮真实七轴回包；缺一轴返回 `None`，由主循环决定暂停目标、更新阻尼或超时退出。它适配的是 Fashion Star SDK，不与 RS 的 motorbridge 串口封装逐行相同。

<a id="parameters"></a>

## 📋 全部脚本参数

以下列出脚本运行、算法、保护和协议参数；只有命令行表中的项目能直接用启动参数修改，其余当前写在源码中。URDF 的各连杆质量、质心和六项惯量属于另一组物理模型参数，请查看[本地模型](../feedback-model/piper.urdf)，不能作为手感增益随意修改。

日志每 0.5 s 显示一次功率，可能看不到中间平滑变化。`gripper` 状态为 `LIGHT_LOAD`／`HEAVY_LOAD`、`LIGHT_CONFIRM`／`HEAVY_CONFIRM`、`LIGHT_IDLE`／`HEAVY_IDLE`、`WARMUP` 或 `INVALID`；同时显示 `opening`、`raw_Nm`、`filtered_Nm`、`deadzone_Nm`、`target_mW` 和 `age_ms`。启动显示 `smooth-directional-v2`、实际脚本路径及参数，默认 `HOLD启用=False`。

### 命令行参数

| 参数 | 默认值／范围 | 作用 |
| --- | --- | --- |
| `--port` | /dev/ttyUSB0 | 主臂串口 |
| `--can` | can0 | Piper 的 SocketCAN 接口 |
| `--rate` | 100 Hz; 1–200 | 目标循环频率，不保证实时达到 |
| `--part` | both | both / gripper / joints；选择普通阻尼和 HOLD 触发轴 |
| `--feedback-enable` | False | 实际施加普通阻尼；不加仍进行遥控 |
| `--hold-enable` | False | 显式开启全轴堵转 HOLD 并冻结七轴目标，需同时启用反馈 |
| `--gripper-hold-enable` | False | 夹爪 HOLD，需启用反馈、选择 `--part gripper` 或 `both`，且夹爪阻尼上限为 1500 mW |
| `--arm-max-power-mw` | 1200; 400–1500 mW | 六关节普通阻尼上限 |
| `--gripper-max-power-mw` | 1500; 400–1500 mW | 夹爪普通阻尼上限 |
| `--gripper-min-power-mw` | 20; >0, ≤ opening cap mW | 两种方向的基础阻尼 |
| `--gripper-deadzone-nm` | .15; >0 Nm | 夹爪基础死区 |
| `--gripper-full-scale-nm` | .30; >0 Nm | 超过死区后达到满功率的额外力矩 |
| `--gripper-rise-mw-s` | 3500; >0 mW/s | 夹爪阻尼上升限制 |
| `--gripper-open-step-deg` | .2; >0° | 主臂方向切换累计位移 |
| `--gripper-open-ratio` | .20; 0<value<1 | 张开时负载阻尼增量权重 |
| `--gripper-open-max-power-mw` | 240; baseline–max mW | 张开目标功率上限 |
| `--gripper-direction-confirm-s` | .06; >0 s | 方向候选最短持续时间 |
| `--gripper-direction-samples` | 3; integer ≥2 | 同方向有效运动样本数 |
| `--urdf` | feedback-model/piper.urdf | 默认路径相对脚本定位 |
| `--model-sha256` | MODEL_SHA256 | 期望的模型摘要；接受变更模型时需提供对应值 |
| `--help` | — | 显示帮助，不连接设备 |

### 七轴普通阻尼参数

| 轴 | 基础死区 Nm | 速度余量 Nm | 额外满量程 Nm | 速度标尺 rad/s | 加速度系数 Nm/(rad/s²) |
| --- | --- | --- | --- | --- | --- |
| J1 / ID 0 | .50 | .15 | .50 | .25 | .04 |
| J2 / ID 1 | .45 | .40 | 1.50 | .25 | .04 |
| J3 / ID 2 | .50 | .60 | 2.50 | .25 | .04 |
| J4 / ID 3 | .30 | .20 | 1.50 | .25 | .04 |
| J5 / ID 4 | .175 | .15 | .50 | .25 | .04 |
| J6 / ID 5 | .175 | .15 | .50 | .25 | .04 |
| Gripper / ID 6 | .15 | .08 | .30 | .50 | .01 |

主入口的普通阻尼上限默认为六关节 1200 mW、夹爪 1500 mW。`AxisDamping` 内部接受 1–1500 mW，但命令行入口限制为 400–1500 mW。

### 滤波与运动保护

| 参数 | 值 | 源码位置 |
| --- | --- | --- |
| 速度滤波 | .06 s | `AxisDamping.sample` |
| 加速度滤波 | .10 s | `AxisDamping.sample` |
| 有符号残差滤波 | 手臂 .12 s / 夹爪 .03 s | `AxisDamping.damp` / `GripperFeedback.damp` |
| 估计器预热 | .25 s | `AxisDamping.damp` / `GripperFeedback.damp` |
| 连续超死区确认 | 手臂 .10 s / 夹爪 .02 s | `AxisDamping.damp` / `GripperFeedback.damp` |
| 功率滤波 | 手臂 .06 s / 夹爪 .03 s | `AxisDamping.damp` / `GripperFeedback.damp` |
| 功率上升速率 | 手臂 5000 / 夹爪 3500 mW/s | `AxisDamping.damp` / `GripperFeedback.damp` |
| 功率下降速率 | 手臂 10000 / 夹爪 8000 mW/s | `AxisDamping.damp` / `GripperFeedback.damp` |
| 手臂原始位置差分速度保护 | 4 rad/s | `AxisDamping.sample` |
| 手臂单样本角度跳变保护 | 8° | `AxisDamping.sample` |
| 夹爪原始位置差分速度保护 | 8 rad/s | `GripperFeedback / sample` |
| 夹爪单样本角度跳变保护 | 20° | `GripperFeedback / sample` |
| 夹爪滤波速度保护 | 6 rad/s | `GripperFeedback.update` |
| 夹爪滤波加速度保护 | 60 rad/s² | `GripperFeedback.update` |
| 关节限位释放／恢复距离 | 2° / 3° | `JointFeedback.update` |
| 近零抑制／恢复 | 3° / 5° | `JointFeedback.update` |
| 方向最小有效单步 | .02° | `GripperFeedback.note_leader` |
| 方向运动间隔上限 | .10 s | `GripperFeedback.note_leader` |
| 方向输入间隔／跳变上限 | .15 s / 20° | `GripperFeedback.note_leader` |
| 负载退出阈值系数 | .8 × 有效死区 | `GripperFeedback.damp` |

近零策略在主入口启用：J2/J3 都低于 3°时抑制 J2–J5，任一达到 5°恢复。它来自 RS，尚未验证为 Piper 特有需求。限位使用 URDF 与脚本软限位的交集。

### HOLD 参数

| 参数 | 值 | 作用 |
| --- | --- | --- |
| `GRIPPER_HOLD_THRESHOLD_MW` | 1500 mW | 取整后的夹爪阻尼触发门槛 |
| `GRIPPER_HOLD_CONFIRM_S` | 1.5 s | 阻尼连续达到门槛的时间 |
| `GRIPPER_HOLD_POWER_MW` | 1500 mW | 主臂舵机 ID 6 的锁定指令功率 |
| `GRIPPER_HOLD_RELEASE_STEP_DEG` / `GRIPPER_HOLD_RELEASE_STEPS` | 0.2° / 3 | 解锁需要的张开步长和步数 |
| `GRIPPER_HOLD_MAX_DELTA_DEG` | 0.5° | 单帧跳变超过此值清零解锁进度 |
| HOLD_POWER_MW | 1500 mW | 保持全部七个主臂舵机 |
| lock error | 20° | 目标与实际角差至少达到此值 |
| minimum load ratio | .35 | 独立的原始力矩归一化通道 |
| observation window | .5 s | 按此时间窗口比较从臂进展 |
| confirmation windows | 2 | 连续无明显进展的窗口数 |
| toward-target progress | .5° | 朝原目标前进超过此值不累计堵转 |
| error convergence | 1° | 角差缩小至少此值不累计堵转 |
| release error | 8° | 角差不大于此值开始释放计时 |
| release stability | .4 s | 持续处于释放角差以内的时间 |
| raw torque filter | .12 s | 对原始力矩绝对值单独滤波，不使用动态残差 |
| first / maximum HOLD update dt | .033 / .1 s | 首次步长／后续步长上限 |

| 轴 | 负载下限 Nm | 负载参考 Nm |
| --- | --- | --- |
| J1–J3 | .2 | 6. |
| J4–J6 | .1 | 1.5 |
| Gripper | .1 | 1. |

```text
load_ratio = clip((filtered_abs_raw_torque - floor) / (reference - floor), 0, 1)
```

### 时效、故障与恢复

| 参数 | 值 | 作用 |
| --- | --- | --- |
| SOURCE_AGE_S | .15 s | 更旧样本清空普通阻尼 |
| GAP_S | .25 s | 估计器相邻样本／更新间隔保护 |
| CAN_TIMEOUT_S | .25 s | 任一所需 CAN 通道缺失时停止新目标并退出 |
| LEADER_TIMEOUT_S | .25 s | 主臂连续缺帧超时 |
| STARTUP_TIMEOUT_S | 1 s | 等待启动时完整从臂反馈 |
| GRIPPER_RECOVERY_S | .10 s | 仅夹爪过期时额外等待恢复 |
| MAX_TEMPERATURE_C | 80°C | 主臂／从臂温度拒绝阈值 |
| future timestamp tolerance | .02 s | 拒绝过度超前的时间戳 |
| CAN drain bound | 4096 frames | 每次收取队列的处理上限 |
| startup / gripper recovery poll | .005 s | 等待时的轮询间隔 |

### 连接、协议和显示

| 参数 | 值 |
| --- | --- |
| 串口波特率／读／写超时 | 1000000 baud / 0 / .1 s |
| 主臂每次读取等待／额外重试 | .04 s / 1 |
| 开始补读的时间预算 | < LEADER_TIMEOUT_S / 2 = .125 s |
| 主臂空闲读轮询 | .0005 s |
| 突然归零确认／先前角度门槛 | 3 samples / >1° |
| 无效主臂角度／圈数标记 | -235929599 / 0 |
| 主臂原始角度单位／ID 范围 | .1° / 0–6 |
| 主臂热敏换算 | ADC 4096; beta 3435; reference 298.15 K |
| 输出更新功率死区／刷新 | 10 mW / .5 s |
| 卸力模式／功率参数 | 0x10 / 900 |
| 保持模式／功率参数 | 0x11 / 1500 mW |
| 夹爪指令力矩／控制码／置零 | 1000 raw = 1 Nm / 0x01 / 0 |
| Piper ModeCtrl 参数 | ctrl_mode=0x01; move_mode=0x01; speed=100; is_mit_mode=0xAD |
| 重力加速度 | 9.80665 m/s² |
| J1–J3／J4–J6 关节侧力矩换算系数 | `1.18125 × 4 × 1`／`0.9576 × 1 × 0.813252` Nm/A |
| 终端显示间隔 | .5 s |

卸力指令的 `900` 是沿用现有脚本的 SDK 参数，不表示仍施加 900 mW 普通阻尼。所有实际功率为整数；零阻尼发送显式卸力。SDK 阻尼调用使用独立的 `set_damping()` 命令，不是发送一个带方向的关节力矩。

| CAN ID | 数据 |
| --- | --- |
| 0x251–0x256 | J1–J6 电流／高速状态 |
| 0x261–0x266 | J1–J6 温度／故障／使能 |
| 0x2A5–0x2A7 | 每帧两个关节位置，0.001° |
| 0x2A8 | 夹爪行程 .001 mm、力矩 .001 Nm、状态 |
| 0x2A1 | 整臂状态／错误码 |

### 遥控方向与软限位

| 轴 | 主臂 ID | 方向系数 | 从臂角度限位，度 |
| --- | --- | --- | --- |
| J1 | 0 | -1 | [-150, 150] |
| J2 | 1 | +1 | [0, 180] |
| J3 | 2 | +1 | [-170, 0] |
| J4 | 3 | -1 | [-100, 100] |
| J5 | 4 | +1 | [-70, 70] |
| J6 | 5 | -1 | [-120, 120] |
| Gripper | 6 | +1 | 45° → 80 mm |

夹爪换算没有额外显式限幅；表中的 45°/80 mm 是换算标尺，不保证机械行程。多圈计数启动复位 ID 为 `0xFF`（广播）。

<a id="validation"></a>

## 🧪 验证状态与代码定位

| 源码段落 | 内容 |
| --- | --- |
| 1 | 参数、低通和功率映射 |
| 2 | 共用单轴处理 |
| 3 | 夹爪反馈 |
| 4 | 刚体动力学和六关节反馈 |
| 5 | CAN 解析、时效和故障 |
| 6 | 主臂阻尼／保持／卸力输出 |
| 7 | 堵转检测与目标冻结 |
| 8 | 可靠串口读取与遥控映射 |
| 9 | 设备初始化、完整循环与清理 |

```bash
# From python-sdk/
python -m unittest discover -s tests -v
```

当前未添加摩擦补偿。现有离线测试验证滤波、映射、模型重力／惯量、HOLD／释放、目标冻结、通信状态门控、模拟设备清理及真实 SDK 的协议打包／发送失败传播。新增测试覆盖默认关闭 HOLD（包括持续高负载／大角差）、显式启用及命令行约束。`tests/test_rs_hold_parity.py` 显式开启 HOLD，再额外读取本机 RS 原始源码作六组同输入对照，覆盖持续堵转／稳定释放、正常追赶／低负载、多轴分别释放、缺帧后的滤波时间、HOLD 中断帧重启释放计时，以及实际输出／观察模式的冻结目标选择。缺帧处理已对齐 RS：记录 `now`，而不是把滤波时间清为空值。

参考源码默认位于本机 `Star-Arm-102/python-sdk/102-hd-to-b601-rs/single-pair`；其他机器可设置 `RS_FEEDBACK_ROOT`，参考不存在时这些对照测试会明确跳过。同输入一致仅验证控制决策，不证明串口时序、模型匹配或实机手感一致。**尚未完成实机通信、模型辨识、功率标定和手感验证。**


夹爪测试额外覆盖单次角度跳变不切换、时间和多样本确认、张开／合拢均有负载阻尼、方向切换保留力矩和确认历史、输出连续限速、较快负载响应、较小满量程、主臂预处理只减不增、缓存帧和过旧帧保护，以及主臂张开对应从臂开口增大。实机手感未验证。
