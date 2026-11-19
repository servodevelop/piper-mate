#!/usr/bin/env python3
"""PiPER-Mate / Piper：单文件遥控、连续阻尼、全轴或夹爪 HOLD（实验性）。

运行：python piper_feedback.py --feedback-enable
观察：python piper_feedback.py              # 仍发送遥控目标，只不施加阻尼/HOLD。
仅运行此脚本。无需导入原遥控脚本或其他反馈模块；模型仍读取 feedback-model/piper.urdf。

阅读顺序与真实计算链一致：
1. 参数和算式；2. 单轴滤波；3. 夹爪；4. 六关节模型与反馈；
5. CAN 监听；6. 主臂输出；7. 堵转 HOLD；8. 串口读取/遥控映射；9. 主循环。

残差 = 测量力矩 - 模型力矩（夹爪不减模型）。单位 Nm，不是准确接触力。
死区不是“四区”：小于门槛的信号不建立普通阻尼。
连续超死区只表示负载信号持续存在，不等于碰撞。
全轴堵转 HOLD 使用角差、负载和进展判据。夹爪 HOLD 使用持续高阻尼判据。
"""
# ==================== 所有导入集中在开头 ====================
import argparse
from dataclasses import dataclass
import hashlib
import math
from pathlib import Path
import struct
import sys
import time
import xml.etree.ElementTree as ET

import can
import fashionstar_uart_sdk as uservo  # 与 mate_demo.py 相同的舵机 SDK。
import numpy as np
from piper_sdk import C_PiperInterface_V2
import serial

# ==================== 1. 参数：RS 共用参数与夹爪独立参数 ====================
SOURCE_AGE_S = .15       # 估计器：样本超过 150 ms 就清空普通阻尼。
GAP_S = .25              # 相邻测量间隔保护。
CAN_TIMEOUT_S = .25      # can通信：缺帧超过 250 ms，不再发送新目标并退出。
LEADER_TIMEOUT_S = .25   #主臂通信超时 250 ms
STARTUP_TIMEOUT_S = 1.    #启动等待时间为 1 秒
GRIPPER_RECOVERY_S = .10     #夹爪恢复时间为 100 ms
MAX_TEMPERATURE_C = 80.      #电机温度上限80
DEFAULT_POWER_MW = 1200      #阻尼上限设置成1200 mW
HOLD_POWER_MW = 1500        # 普通阻尼上限；HOLD 单独使用 1500 mW。
DEFAULT_RATE_HZ = 100.        # 程序默认目标控制频率为 100 Hz。
# 六轴增强反馈起点：原 RS 死区/额外满输出力矩减半，未实机标定。
ARM_DEADZONE_NM = [.5, .45, .5, .15, .175, .05]
ARM_FULL_SCALE_NM = [.5, 1.5, 2.5, 0.9, .5, .25]
# 普通版 Piper 的关节侧力矩换算，输入电流 A，输出 Nm；不适用于 H/L/X。
# 官方 pyAgxArm/api/constants.py：高速反馈 torque = current * K * B * C。
# https://github.com/agilexrobotics/pyAgxArm/blob/master/pyAgxArm/api/constants.py
PIPER_TORQUE_K = (1.18125, 1.18125, 1.18125, .9576, .9576, .9576)
PIPER_TORQUE_B = (4., 4., 4., 1., 1., 1.)
PIPER_TORQUE_C = (1., 1., 1., .813252, .813252, .813252)
# 夹爪独立参数：实验起点，未实机标定。与六关节参数分开。
GRIPPER_PROFILE = 'smooth-directional-v2'
GRIPPER_MAX_POWER_MW = 1500  # 与 piper_gripper_feedback.py 的夹紧阻尼上限一致。
GRIPPER_BASE_POWER_MW = 20
GRIPPER_DEADZONE_NM = .15
GRIPPER_FULL_SCALE_NM = .30
GRIPPER_RISE_MW_S = 3500.
GRIPPER_FALL_MW_S = 8000.
GRIPPER_OPEN_STEP_DEG = .2
GRIPPER_DIRECTION_CONFIRM_S = .06
GRIPPER_DIRECTION_SAMPLES = 3
GRIPPER_OPEN_RATIO = .2
GRIPPER_OPEN_MAX_POWER_MW = 240
GRIPPER_TORQUE_FILTER_S = .03
GRIPPER_CONTACT_CONFIRM_S = .02
GRIPPER_POWER_FILTER_S = .03
GRIPPER_MOTION_EPS_DEG = .02
GRIPPER_DIRECTION_GAP_S = .10
GRIPPER_HOLD_THRESHOLD_MW = 1500  # Minimum rounded damping command for HOLD (mW).
GRIPPER_HOLD_CONFIRM_S = 1.5  # Continuous high damping required to lock (s).
GRIPPER_HOLD_POWER_MW = 1500  # Servo power parameter in lock mode (mW).
GRIPPER_HOLD_RELEASE_STEP_DEG = .2  # Opening travel per release step (deg).
GRIPPER_HOLD_RELEASE_STEPS = 3
GRIPPER_HOLD_MAX_DELTA_DEG = .5  # Reject larger jumps in an opening gesture (deg).
MODEL_PATH = Path(__file__).with_name('feedback-model') / 'piper.urdf'
MODEL_SHA256 = '25eabe478d6ed81b450433616974e337c815a75974a6a505f7567e44ca99276c'
JOINT_SIGNS = [-1., 1., 1., -1., 1., -1.]
JOINT_LIMITS_DEG = [(-150., 150.), (0., 180.), (-170., 0.),
                    (-100., 100.), (-70., 70.), (-120., 120.)]


def lowpass(previous, measured, dt, time_constant):
    """一阶低通：新值 = (1-alpha)*旧值 + alpha*本次测量。

    alpha=dt/(时间常数+dt)。例如 dt=.03、时间常数=.12，则 alpha=.2：
    新值=.8*旧值+.2*测量。测量一直为 10 时，结果会逐渐趋近 10，而非永远乘 .2。
    """
    alpha = dt / (time_constant + dt)
    return previous + alpha * (measured - previous)


def map_power(filtered_residual_nm, deadzone_nm, full_scale_nm, max_power_mw):
    """⑤ 功率映射：单位从 Nm 的负载信号，变为 mW 的主臂阻尼参数。

    excess=max(0, |滤波残差|-死区)，ratio=min(1, excess/额外满输出力矩)。
    target_power=max_power*ratio；ratio 是无量纲比例，不是测得的机械功率。
    通用算例（非当前夹爪默认值）：残差 .45 Nm，死区 .35，标尺 .25，上限 1200 mW：
    excess=.10，ratio=.4，目标=480 mW（上限的 40%）。这里没有另乘 .8 的增益。
    持续确认通过后才调用；真正发给舵机的功率还要经过⑥功率滤波和限速。
    """
    excess = max(0., abs(filtered_residual_nm) - deadzone_nm)
    ratio = min(1., excess / full_scale_nm)
    return max_power_mw * ratio


# ==================== 2. 共用单轴处理：每个轴各有独立状态 ====================
class AxisDamping:
    """两路共用的单轴处理器，不负责串口或 CAN 通信。

    sample() 由位置估算速度/加速度；damp() 把力矩残差映射为阻尼功率。
    对夹爪，残差直接取夹爪电机力矩；对六关节，残差为测量减模型力矩。
    """

    def __init__(self, max_power, deadzone, moving_margin, full_scale,
                 motion_scale=.25, acceleration_margin=.04, max_speed=4., max_step_deg=8.):
        """设置单轴参数。

        max_power：阻尼功率上限，mW。
        deadzone：静态基础死区，Nm。
        moving_margin：速度附加死区的最大值，Nm。
        full_scale：超出死区后，达到满功率所需的额外力矩，Nm。
        motion_scale：速度死区达到上限时的速度，rad/s。
        acceleration_margin：加速度死区系数，Nm/(rad/s²)。
        max_speed/max_step_deg：位置差分的跳变判定阈值，rad/s 和度。
        """
        if not isinstance(max_power, int) or not 1 <= max_power <= 1500:
            raise ValueError('max_power must be an integer within 1..1500 mW')
        self.max_power = max_power
        self.base_deadzone, self.moving_margin = deadzone, moving_margin
        self.full_scale, self.motion_scale = full_scale, motion_scale
        self.acceleration_margin = acceleration_margin
        self.max_speed, self.max_step = max_speed, math.radians(max_step_deg)
        self.reset()

    def reset(self):
        """丢弃历史并将计算功率归零；实际解锁由入口的 DampingOutput 完成。"""
        # last：最近一次接受新测量的循环时间；started：本轮预热起点。
        # previous_time：上个位置样本的接收时间；since：持续超死区的起点。
        self.last = self.started = self.previous_q = self.previous_time = self.since = None
        self.velocity = self.acceleration = self.residual_nm = self.power = 0.
        self.deadzone_nm = self.base_deadzone

    def sample(self, q, now, received_at):
        """接受位置样本，成功返回 (dt, h)，否则返回 None。

        q：rad；夹爪传入的是由行程换算的主臂等效 rad。
        now：当前 monotonic 秒；received_at：样本在相同时钟下的接收时间。
        dt：距上次有效算法更新的时间，用于功率变化。
        h：相邻位置测量的时间差，用于运动差分和残差滤波。
        None 可表示首次预热、缓存帧或数据无效；功率是否清零取决于分支。
        """
        # 允许最多 20 ms 的时钟换算偏差；过旧、明显未来或非有限值均无效。
        if (not all(math.isfinite(x) for x in (q, now, received_at))
                or not -.02 <= now - received_at <= SOURCE_AGE_S):
            self.reset()
            return None
        if self.last is not None and not 0 < now - self.last <= GAP_S:
            self.reset()
        if self.previous_q is None:
            # 第一帧只建立差分基准，不能凭空估算速度/加速度。
            self.previous_q, self.previous_time = q, received_at
            self.last = self.started = now
            return None
        dt = now - self.last
        h = received_at - self.previous_time
        if h == 0:
            # 不刷新 last：下个新帧的 dt 应累计真实等待时间，
            # 否则高频轮询缓存会让功率释放速度变慢。
            return None  # 缓存 CAN 帧不能让功率继续上升。
        measured = (q - self.previous_q) / h if h > 0 else float('inf')
        if not 0 < h <= GAP_S or abs(measured) > self.max_speed or abs(q - self.previous_q) > self.max_step:
            self.reset()
            return None
        self.last = now
        prior = self.velocity
        # 一阶低通 alpha=h/(时间常数+h)。先平滑速度，再由速度差分求加速度。
        # 速度时间常数 0.06 s，加速度时间常数 0.10 s，减少差分放大噪声。
        self.velocity = lowpass(prior, measured, h, .06)
        self.acceleration = lowpass(self.acceleration, (self.velocity - prior) / h, h, .10)
        self.previous_q, self.previous_time = q, received_at
        return dt, h

    def damp(self, residual, now, dt, h):
        """输入有符号力矩残差 Nm，更新并返回非负阻尼功率 mW。
           处理力矩残差，生成阻尼功率"""
        if not math.isfinite(residual):   #如果不是有限值
            self.reset()
            return 0.
        # 先对有符号残差做 0.12 s 低通，后面再取绝对值。
        # 若先取绝对值，正负交替的测量噪声也可能被误认为持续负载。
        # ② 对应用户问的 filtered=.8*filtered+.2*residual；实际系数由 h 决定。
        self.residual_nm = lowpass(self.residual_nm, residual, h, .12)
        # 有效死区 = 基础死区 + 速度余量 + 加速度余量。
        # 运动越快时适当提高门槛，减少正常运动/模型误差导致的额外阻尼。
        # ③ 死区：滤波残差的绝对值不超过此门槛时，不建立普通阻尼。
        self.deadzone_nm = (self.base_deadzone + self.moving_margin *
                            min(1., abs(self.velocity) / self.motion_scale) +
                            self.acceleration_margin * abs(self.acceleration))
        if now - self.started < .25:
            # 新建/重建估计器后预热 0.25 s；期间不建立输出。
            return 0.
        excess = abs(self.residual_nm) - self.deadzone_nm
        target = 0.
        if excess > 0:
            if self.since is None:
                self.since = now
            # ④ 连续超出死区 0.10 s，不是“检测到碰撞”的证明。
            if now - self.since >= .10:
                # 必须持续超出死区 0.10 s，再按额外力矩占满量程的比例输出。
                # 比例最多为 1，因此目标功率不会超过 max_power。
                target = map_power(self.residual_nm, self.deadzone_nm, self.full_scale, self.max_power)
        else:
            # 回到死区内即取消确认，目标功率归零，再按后续滤波逐渐释放。
            self.since = None
        # 功率再做 0.06 s 低通，然后限制每秒上升/下降幅度。
        # 上升最多 5000 mW/s，下降最多 10000 mW/s，最终钳制到合法范围。
        # ⑥ 是的：这是让最终传给 set_damping() 的功率逐步变化。
        proposed = lowpass(self.power, target, dt, .06)
        rate = 5000. if proposed > self.power else 10000.
        self.power = min(self.max_power, max(0., self.power +
                         max(-rate * dt, min(rate * dt, proposed - self.power))))
        return self.power



# ==================== 3. 夹爪反馈 ====================
class GripperFeedback(AxisDamping):
    """夹紧较重、张开较轻，两种方向始终更新同一份力矩估计。

    方向改变只改变目标阻尼的权重，不清空接触历史。确认方向后输出仍经过
    功率低通及升降速率限制，正常切换不会直接跳到基础功率。
    数据过旧、非法、运动跳变等保护仍允许立即清零。
    """
    def __init__(self, max_power=GRIPPER_MAX_POWER_MW, base_power_mw=GRIPPER_BASE_POWER_MW,
                 deadzone_nm=GRIPPER_DEADZONE_NM, full_scale_nm=GRIPPER_FULL_SCALE_NM,
                 rise_mw_s=GRIPPER_RISE_MW_S, open_step_deg=GRIPPER_OPEN_STEP_DEG,
                 open_ratio=GRIPPER_OPEN_RATIO, open_max_power_mw=GRIPPER_OPEN_MAX_POWER_MW,
                 direction_confirm_s=GRIPPER_DIRECTION_CONFIRM_S,
                 direction_samples=GRIPPER_DIRECTION_SAMPLES):
        if (not isinstance(base_power_mw, int) or not isinstance(open_max_power_mw, int)
                or not 0 < base_power_mw <= open_max_power_mw <= max_power):
            raise ValueError('gripper powers require 0 < baseline <= opening cap <= max_power')
        if not all(math.isfinite(x) and x > 0 for x in
                   (deadzone_nm, full_scale_nm, rise_mw_s, open_step_deg, direction_confirm_s)):
            raise ValueError('gripper thresholds and rise rate must be finite and positive')
        if not math.isfinite(open_ratio) or not 0 < open_ratio < 1:
            raise ValueError('gripper opening ratio must be within 0..1 exclusively')
        if not isinstance(direction_samples, int) or direction_samples < 2:
            raise ValueError('direction confirmation requires at least two moving samples')
        self.base_power = base_power_mw
        self.rise_rate = rise_mw_s
        self.open_step = open_step_deg
        self.open_ratio = open_ratio
        self.open_cap = open_max_power_mw
        self.direction_confirm = direction_confirm_s
        self.direction_samples = direction_samples
        super().__init__(max_power, deadzone_nm, .08, full_scale_nm, .5, .01,
                         max_speed=8., max_step_deg=20.)

    def reset(self):
        # 只在启动或数据保护重建时清历史，方向切换不调用本函数。
        super().reset()
        self.leader_angle = self.leader_time = self.last_motion = None
        self.candidate = self.candidate_count = 0
        self.candidate_start = None
        self.candidate_travel = 0.
        self.opening = self.contact = False
        self.load_power = 0.
        self.output_time = None
        self.target_power = 0.
        self.state = 'WARMUP'

    def clear_candidate(self):
        self.candidate = self.candidate_count = 0
        self.candidate_start = None
        self.candidate_travel = 0.

    def note_leader(self, angle, now):
        """同方向至少3个运动样本、持续60ms且累计0.2°，才确认方向。
        单次跳变后停手不会凑够运动样本；静止、反向抖动、重复时间戳、
        缺帧不能拼成一次方向确认。确认后停手保留当前轻/重权重。
        """
        if angle is None:
            return
        if not all(math.isfinite(x) for x in (angle, now)):
            raise FeedbackError('Non-finite leader gripper angle/time')
        if self.leader_time is not None and now <= self.leader_time:
            return  #启动判断

        previous, previous_time = self.leader_angle, self.leader_time
        self.leader_angle, self.leader_time = angle, now
        if previous is None or now - previous_time > SOURCE_AGE_S:
            self.clear_candidate()
            return
        delta = angle - previous
        if abs(delta) > 20.:
            self.clear_candidate()
            return
        if self.last_motion is not None and now - self.last_motion > GRIPPER_DIRECTION_GAP_S:
            self.clear_candidate()
        if abs(delta) < GRIPPER_MOTION_EPS_DEG:
            return
        direction = 1 if delta > 0 else -1
        self.last_motion = now
        if direction != self.candidate:
            self.candidate = direction
            self.candidate_start = now
            self.candidate_count = 0
            self.candidate_travel = 0.
        self.candidate_count += 1
        self.candidate_travel += abs(delta)
        if (self.candidate_count >= self.direction_samples
                and now - self.candidate_start + 1e-9 >= self.direction_confirm
                and self.candidate_travel + 1e-9 >= self.open_step):
            self.opening = direction > 0
            # 保留 residual_nm、since、contact 和现有 power，不产生方向切换清零。

    def desired_power(self):
        if self.opening:
            # 张开仍有随负载变化的阻尼，但增量更小且有独立上限。
            return self.base_power + min(self.open_cap - self.base_power,
                                         self.open_ratio * self.load_power)
        #张开上限-base 与比例系数的乘积
        return self.base_power + self.load_power

    #让阻力平滑上升。闭合缓慢，功率较小；张开快改变功率
    def render_power(self, now, dt=None, *, only_reduce=False):
        # 单独记录输出时间，主臂预处理和CAN处理同一轮不会重复消费时间步长。
        elapsed = dt if self.output_time is None else now - self.output_time
        if elapsed is None or elapsed <= 0:
            return self.power
        elapsed = min(elapsed, GAP_S)
        target = self.desired_power()
        if only_reduce and target >= self.power:
            # 没有实际减阻时不消耗输出时间；后续新CAN负载仍可正常建立轻阻尼。
            return self.power
        self.target_power = target
        proposed = lowpass(self.power, target, elapsed, GRIPPER_POWER_FILTER_S)
        rate = self.rise_rate if proposed > self.power else GRIPPER_FALL_MW_S
        self.power = min(self.max_power, max(0., self.power +
                         max(-rate * elapsed, min(rate * elapsed, proposed - self.power))))
        self.output_time = now
        return self.power

    #检测到张开的意图，就平滑减阻
    def relax_for_leader(self, now):
        # 新鲜主臂意图可以先平滑减阻，但不能利用旧CAN数据增加阻尼。
        if (self.opening and self.started is not None and now - self.started >= .25
                and self.previous_time is not None and 0 <= now - self.previous_time <= SOURCE_AGE_S):
            self.render_power(now, only_reduce=True)

    def damp(self, residual, now, dt, h):
        # 两种方向都更新有符号力矩，不因张开而丢掉真实负载信息。
        self.residual_nm = lowpass(self.residual_nm, residual, h, GRIPPER_TORQUE_FILTER_S)
        self.deadzone_nm = (self.base_deadzone + self.moving_margin *
                            min(1., abs(self.velocity) / self.motion_scale) +
                            self.acceleration_margin * abs(self.acceleration))   #v a越大，死区越大
        magnitude = abs(self.residual_nm)
        if magnitude > self.deadzone_nm:
            if self.since is None:
                self.since = now
            if now - self.since >= GRIPPER_CONTACT_CONFIRM_S: #负载大于死区，同时持续时间大，判断接触
                self.contact = True
        elif magnitude < .8 * self.deadzone_nm:
            # 进入/退出阈值不同，减少门槛附近反复切换；不代表碰撞分类。
            # 当前负载小于80%死区，判定为不接触
            self.since = None
            self.contact = False
        elif not self.contact:
            self.since = None

        #判断接触之后，映射成阻尼。（额外的阻尼，后面要加基础阻尼）
        self.load_power = (map_power(self.residual_nm, self.deadzone_nm, self.full_scale,
                                     self.max_power - self.base_power) if self.contact else 0.)
        if now - self.started < .25:
            self.state = 'WARMUP'
            return self.power
        self.state = ('LIGHT' if self.opening else 'HEAVY') + (
            '_LOAD' if self.contact else '_CONFIRM' if self.since is not None else '_IDLE')
        return self.render_power(now, dt)

    def update(self, q, torque_nm, now, received_at, *, leader_angle_deg=None):
        sample = self.sample(q, now, received_at)
        self.note_leader(leader_angle_deg, now)
        if not math.isfinite(torque_nm) or abs(self.velocity) > 6 or abs(self.acceleration) > 60:
            self.reset()
        if self.previous_q is None or self.started is None:
            self.state = 'INVALID'
            return self.power
        if sample is not None:
            self.damp(torque_nm, now, *sample)
        else:
            self.relax_for_leader(now)
        return self.power


# ==================== 4. 六关节动力学模型与反馈 ====================
def rotation(axis, angle):
    """Rodrigues 公式：单位轴 axis 绕 angle rad 的主动旋转矩阵。"""
    x, y, z = axis
    c, s, h = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return np.array([[c+x*x*h, x*y*h-z*s, x*z*h+y*s],
                     [y*x*h+z*s, c+y*y*h, y*z*h-x*s],
                     [z*x*h-y*s, z*y*h+x*s, c+z*z*h]])


def origin(element):
    """读取 URDF origin，返回 (局部坐标系旋转矩阵, 原点平移向量 m)。"""
    if element is None:
        return np.eye(3), np.zeros(3)
    xyz = np.array([float(x) for x in element.get('xyz', '0 0 0').split()])
    rpy = [float(x) for x in element.get('rpy', '0 0 0').split()]
    if len(xyz) != 3 or len(rpy) != 3 or not np.isfinite([*xyz, *rpy]).all():
        raise ValueError('Invalid URDF origin')
    r, p, y = rpy
    # URDF 的 roll/pitch/yaw：组合为 Rz(yaw) @ Ry(pitch) @ Rx(roll)。
    return rotation((0, 0, 1), y) @ rotation((0, 1, 0), p) @ rotation((1, 0, 0), r), xyz


class PiperDynamics:
    """世界坐标系刚体逆动力学；指爪固定在闭合位置，保留其质量和惯量。"""

    def __init__(self, path=MODEL_PATH):
        """加载质量、质心、惯量及关节树；不加载 STL/DAE 网格。"""
        tree = ET.parse(path).getroot()
        # bodies[link] = (质量 kg, link 坐标系下的质心 m, 质心处惯量 kg·m²)。
        # children[parent] 保存到每个子 link 的关节变换和旋转轴。
        self.bodies, self.children = {}, {}
        self.limits = [None] * 6
        for link in tree.findall('link'):
            inertial = link.find('inertial')
            mass, com, inertia = 0., np.zeros(3), np.zeros((3, 3))
            if inertial is not None:
                mass = float(inertial.find('mass').get('value'))
                r, com = origin(inertial.find('origin'))
                el = inertial.find('inertia')
                xx, xy, xz, yy, yz, zz = [float(el.get(k)) for k in ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz')]
                # URDF 惯量表达在 inertial 坐标系中；先转到 link 坐标系。
                # 惯量仍关于质心，不在这里做平行轴平移。
                inertia = r @ np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]) @ r.T
            if mass < 0 or not np.isfinite([mass, *com, *inertia.flat]).all():
                raise ValueError('Invalid URDF inertia')
            self.bodies[link.get('name')] = mass, com, inertia
        self.total_mass = sum(body[0] for body in self.bodies.values())
        descendants = set()
        for joint in tree.findall('joint'):
            name, kind = joint.get('name'), joint.get('type')
            parent, child = joint.find('parent').get('link'), joint.find('child').get('link')
            # 只把 joint1..joint6 映射到输入向量下标，其余关节必须固定。
            # 标准夹爪虽不参与运动求解，但其质量仍会影响手臂支撑力矩。
            index = int(name[5:]) - 1 if name in [f'joint{i}' for i in range(1, 7)] else None
            if parent not in self.bodies or child not in self.bodies or child in descendants:
                raise ValueError('Invalid URDF tree')
            if index is not None:
                if kind != 'revolute' or self.limits[index] is not None:
                    raise ValueError('Expected six distinct revolute arm joints')
                limit = joint.find('limit')
                self.limits[index] = float(limit.get('lower')), float(limit.get('upper'))
            elif kind != 'fixed':
                raise ValueError('Only joint1..joint6 may move; supply a fixed-gripper URDF')
            axis_el = joint.find('axis')
            # 旋转轴位于关节局部坐标系。URDF 缺省轴为 x 轴，使用前归一化。
            axis = np.array([float(x) for x in ('1 0 0' if axis_el is None else axis_el.get('xyz')).split()])
            norm = np.linalg.norm(axis)
            if axis.shape != (3,) or not math.isfinite(norm) or norm == 0:
                raise ValueError('Invalid URDF joint axis')
            self.children.setdefault(parent, []).append((child, index, origin(joint.find('origin')), axis / norm))
            descendants.add(child)
        roots = set(self.bodies) - descendants
        if len(roots) != 1 or any(limit is None for limit in self.limits):
            raise ValueError('URDF must contain one root and joint1..joint6')
        self.root = roots.pop()
        # 初始化即遍历一次，及早发现断开的树或非法连接。
        self.evaluate([0.] * 6, [0.] * 6, [0.] * 6)

    def evaluate(self, q, velocity, acceleration):
        """返回维持指定运动所需的六个有符号模型力矩，单位 Nm。

        q/velocity/acceleration 顺序均为 joint1..joint6，单位 rad、rad/s、rad/s²。
        使用 Piper 本身的关节坐标，不套用主臂遥操作的反向映射。
        静止时主要得到重力支撑力矩；运动时还包含刚体惯性/速度项。
        """
        if any(len(v) != 6 or not np.isfinite(v).all() for v in (q, velocity, acceleration)):
            raise ValueError('Six finite positions, velocities and accelerations required')
        tau, axes, pivots, visited = np.zeros(6), {}, {}, set()

        def walk(link, r, p, w, alpha, a, ancestors):
            # r/p：该 link 在世界坐标系的姿态和原点位置。
            # w/alpha：世界坐标系下的角速度/角加速度。
            # a：link 原点的线加速度，不含重力；ancestors：上游旋转关节下标。
            if link in visited:
                raise ValueError('Cyclic URDF')
            visited.add(link)
            mass, com, local_inertia = self.bodies[link]
            lever = r @ com
            center = p + lever
            # 刚体质心加速度 = 原点加速度 + 角加速度切向项 + 向心项。
            ac = a + np.cross(alpha, lever) + np.cross(w, np.cross(w, lever))
            # 支撑/驱动该刚体需要 F=m(a-g)，世界重力方向为 -z。
            force = mass * (ac - np.array([0., 0., -9.80665]))
            inertia = r @ local_inertia @ r.T
            # 质心处的转动力矩：I*alpha + w×(I*w)。
            moment = inertia @ alpha + np.cross(w, inertia @ w)
            for i in ancestors:
                # 把质心处力矩与力的力臂矩，投影到每个上游关节轴。
                # 所有后代刚体的贡献累加后，就是该关节的模型力矩。
                tau[i] += axes[i] @ (moment + np.cross(center - pivots[i], force))
            for child, i, (lr, lp), axis in self.children.get(link, []):
                # 先传播固定的关节 origin 变换及该原点的线加速度。
                offset = r @ lp
                rr, pp = r @ lr, p + offset
                aa = a + np.cross(alpha, offset) + np.cross(w, np.cross(w, offset))
                ww, al, branch = w, alpha, ancestors
                if i is not None:
                    # 活动关节在固定变换后叠加自己的转角、角速度、角加速度；
                    # cross(w, velocity[i]*axes[i]) 是旋转轴随父体运动的贡献。
                    axes[i], pivots[i] = rr @ axis, pp
                    ww = w + velocity[i] * axes[i]
                    al = alpha + acceleration[i] * axes[i] + np.cross(w, velocity[i] * axes[i])
                    rr = rr @ rotation(axis, q[i])
                    branch = ancestors + (i,)
                walk(child, rr, pp, ww, al, aa, branch)

        zero = np.zeros(3)
        # 正装固定基座：根坐标系等于世界坐标系，基座速度和加速度为零。
        walk(self.root, np.eye(3), zero, zero, zero, zero, ())
        if visited != set(self.bodies):
            raise ValueError('Disconnected URDF')
        return tau.tolist()


class JointFeedback:
    """六轴耦合模型 + 六个独立单轴阻尼器；不接管夹爪反馈状态。"""

    def __init__(self, model, max_power=DEFAULT_POWER_MW, home_guard=False):
        self.model = model
        self.home_guard = home_guard
        self.home_blocked = False
        # 三组数值依次为 J1..J6 的基础死区、速度余量、额外满输出力矩，单位 Nm。
        # 关节各有一套滤波/持续确认/功率历史；基础死区/满输出量程为 RS 原值一半。
        self.axes = [AxisDamping(max_power, d, m, f) for d, m, f in
                     zip(ARM_DEADZONE_NM, [.15, .4, .6, .15, .15, .10], ARM_FULL_SCALE_NM)]
        self.blocked = set()
        # blocked 保存接近限位、暂时不施加阻尼的轴；使用进入/退出滞回。
        self.powers = [0.] * 6
        self.model_tau = None

    def reset(self):
        """六关节模型失效时清空全部六轴估计；夹爪由另一个对象管理。"""
        for axis in self.axes:
            axis.reset()
        self.powers = [0.] * 6
        self.model_tau = None

    def diagnostics(self, now, torque_nm):
        """逐轴显示负载估计与抑制原因；顺序 J1..J6，不改变控制状态。"""
        gates = []
        for i, axis in enumerate(self.axes):
            if axis.started is None or now - axis.started < .25:
                gate = 'WARMUP'
            elif i in self.blocked:
                gate = 'LIMIT'
            elif self.home_guard and self.home_blocked and i in (1, 2, 3, 4):
                gate = 'HOME'
            elif abs(axis.residual_nm) <= axis.deadzone_nm:
                gate = 'DEADZONE'
            elif axis.since is None or now - axis.since < .10:
                gate = 'CONFIRM'
            else:
                gate = 'ACTIVE'
            gates.append(gate)
        model = None if self.model_tau is None else [round(float(x), 3) for x in self.model_tau]
        return (f'arm(J1..6) measured_Nm={[round(x, 3) for x in torque_nm]}'
                f' model_Nm={model}'
                f' filtered_residual_Nm={[round(a.residual_nm, 3) for a in self.axes]}'
                f' deadzone_Nm={[round(a.deadzone_nm, 3) for a in self.axes]}'
                f' gate=[{", ".join(gates)}]')

    def update(self, q, torque_nm, now, received_at, *, torque_received_at=None):
        """处理六轴状态并返回 J1..J6 的阻尼功率 mW。

        received_at 是各轴位置帧时间，torque_received_at 是各轴力矩帧时间。
        两者分开检查时效；运动差分只采用位置帧时间。
        六轴模型相互耦合，所以任一轴缺帧时整套手臂阻尼释放。
        """
        torque_times = received_at if torque_received_at is None else torque_received_at
        if (any(len(v) != 6 for v in (q, torque_nm, received_at, torque_times)) or
                not all(math.isfinite(x) for x in [now, *q, *torque_nm, *received_at, *torque_times]) or
                any(not -.02 <= now - t <= SOURCE_AGE_S for t in [*received_at, *torque_times])):
            self.reset()
            return self.powers
        # 从位置差分得到平滑速度/加速度；缓存位置不会重复推动功率更新。
        samples = [axis.sample(q[i], now, received_at[i]) for i, axis in enumerate(self.axes)]
        # 任一轴重建运动估计时，整个六轴模型重建；不影响独立夹爪。
        if any(axis.previous_q is None for axis in self.axes):
            self.reset()
            return self.powers
        # 计算自重和运动所需的模型力矩，再从测量力矩中减去。
        # 剩余量可能包含外部负载，也包含摩擦、参数误差等未建模部分。
        model_tau = self.model.evaluate(q, [a.velocity for a in self.axes], [a.acceleration for a in self.axes])
        self.model_tau = model_tau
        # 与 RS 相同的近零保护：J2/J3 均小于 3°时抑制 J2–J5；任一达到 5°恢复。
        # 这是移植的保守策略，不表示已经证明 Piper 在此区域模型失效。
        home_distance = max(abs(q[1]), abs(q[2]))
        if home_distance < math.radians(3):
            self.home_blocked = True
        elif home_distance >= math.radians(5):
            self.home_blocked = False
        for i, axis in enumerate(self.axes):
            lo, hi = self.model.limits[i]
            distance = min(q[i] - lo, hi - q[i])
            # 距任一限位小于 2° 就释放该轴；恢复到至少 3° 才允许重新建立阻尼。
            # 1° 的滞回避免在边界附近反复开关，其他轴可以继续正常反馈。
            if distance < math.radians(2):
                self.blocked.add(i)
            elif distance >= math.radians(3):
                self.blocked.discard(i)
            if i in self.blocked or (self.home_guard and self.home_blocked and i in (1, 2, 3, 4)):
                # 保留位置/速度历史，只清输出/残差/确认，避免限位附近干扰其他轴模型。
                axis.power = axis.residual_nm = 0.
                axis.since = None
            elif samples[i] is not None:
                # 保持符号相减；abs() 在 AxisDamping 的残差滤波之后执行。
                axis.damp(torque_nm[i] - model_tau[i], now, *samples[i])
        self.powers = [axis.power for axis in self.axes]
        return self.powers


# ==================== 5. Piper CAN 状态采集 ====================
class FeedbackError(RuntimeError):
    """通信/设备故障：禁止发送新从臂目标，主循环会进入 finally 清理。"""


class FeedbackStaleError(FeedbackError):
    def __init__(self, channels):
        self.channels = channels
        super().__init__('Piper feedback missing/stale: ' + ', '.join(channels))


@dataclass
class Snapshot:
    q: list
    torque: list
    position_times: list
    torque_times: list


class CANFeedback:
    """独立 CAN 接收 socket，逐帧保存时戳，避免 SDK 汇总时戳掩盖单轴缺帧。

    CAN 布局沿用 piper_sdk protocol_v2；关节力矩采用官方 pyAgxArm 普通版
    K*B*C 系数，保持与模型的关节侧 Nm 一致。电流按有符号 int16 解析。
    """

    def __init__(self):
        # 以下列表下标 0..5 均对应 Piper joint1..joint6，位置q rad，力矩torque Nm。
        self.q, self.torque = [0.] * 6, [0.] * 6
        # 位置和电流来自不同 CAN 帧，必须分别检查时效。
        # 用 -inf 表示“从未接收”；初始零值不能被当成有效测量。
        self.position_times = [float('-inf')] * 6
        self.torque_times = [float('-inf')] * 6
        self.gripper_q = self.gripper_torque = 0.
        self.gripper_time = float('-inf')
        self.gripper_fault = self.arm_fault = False
        self.arm_status_time = float('-inf')
        self.temperature_times = [float('-inf')] * 6
        self.latched_fault = None
        self.last_by_id = {}

    def ingest(self, can_id, data, received_at):
        """解析一帧反馈；received_at 为换算到 monotonic 时钟的原始接收时间。"""
        # 当前使用的反馈协议均为 8 字节经典 CAN 数据帧。
        if len(data) != 8:
            return
        if not math.isfinite(received_at) or received_at < self.last_by_id.get(can_id, float('-inf')):
            return  # 旧帧不能覆盖新状态，也不能用旧的正常帧清除故障。
        self.last_by_id[can_id] = received_at
        if 0x251 <= can_id <= 0x256:
            # 高速驱动反馈：每个关节单独一帧。
            # > 表示大端；h/h/i 分别为 int16 转速、int16 电流、int32 位置。
            # 本算法从关节角度帧估算运动，故这里只使用电流字段。
            i = can_id - 0x251
            _, current, _ = struct.unpack('>hhi', data)
            # 电流 mA -> A，再按普通版 K*B*C 换算为关节侧 Nm。
            # 不能只乘 K 后减去完整的模型关节力矩，否则自重会留下虚假残差。
            # 保留电流正负号，后续才能与有符号模型力矩相减。
            self.torque[i] = current / 1000. * PIPER_TORQUE_K[i] * PIPER_TORQUE_B[i] * PIPER_TORQUE_C[i]
            self.torque_times[i] = received_at
        elif 0x2A5 <= can_id <= 0x2A7:
            # 0x2A5、0x2A6、0x2A7 分别包含 J1/J2、J3/J4、J5/J6。
            # 原始位置单位为 0.001°；先换成度，再换成动力学使用的 rad。
            i = 2 * (can_id - 0x2A5)
            self.q[i:i+2] = [math.radians(x / 1000.) for x in struct.unpack('>ii', data)]
            self.position_times[i:i+2] = [received_at] * 2
        elif can_id == 0x2A8:
            # int32 行程（0.001 mm）、int16 力矩（0.001 Nm）、状态、保留字节。
            stroke, torque, status, _ = struct.unpack('>ihBB', data)
            # 对应原遥控的 0..45° → 0..80 mm；是等效角度，不是电机转角。
            self.gripper_q = stroke / 80000. * math.radians(45.)
            self.gripper_torque = torque / 1000.
            # 低六位表示电压、温度、过流、传感器/驱动故障；
            # 高两位是使能/回零状态，不作为这里的故障位。
            self.gripper_fault = bool(status & 0x3F)
            self.gripper_time = received_at
            if self.gripper_fault or not status & 0x40:
                self.latched_fault = f'Piper gripper fault/not enabled: 0x{status:02x}; enable follower before starting'
        elif can_id == 0x2A1:
            # 整臂状态码或错误码异常时，不继续施加六关节阻尼。
            self.arm_fault = bool(data[1] or int.from_bytes(data[6:8], 'big'))
            self.arm_status_time = received_at
            if self.arm_fault:
                self.latched_fault = 'Piper arm status/error code abnormal'
        elif 0x261 <= can_id <= 0x266:
            # Piper 低速状态包含驱动器温度、电机温度和故障位。
            i = can_id - 0x261
            _, driver_temp, motor_temp, status, _ = struct.unpack('>HhbBH', data)
            self.temperature_times[i] = received_at
            if status & 0xBF or not status & 0x40 or max(driver_temp, motor_temp) >= MAX_TEMPERATURE_C:
                self.latched_fault = f'Piper J{i+1}: status=0x{status:02x}, temperature={max(driver_temp, motor_temp)}C'

    def drain(self, bus):
        """非阻塞读完当前队列，保留各通道的最新值，不主动发送 CAN 指令。"""
        # CAN 时间戳是 Unix 时间，换算成 monotonic。排队旧帧不能伪装成新帧。
        # 限制单次处理量，持续拥塞时退出，避免反馈循环永远卡在收帧。
        for _ in range(4096):
            msg = bus.recv(timeout=0)
            if msg is None:
                return
            if msg.is_error_frame or msg.is_remote_frame or msg.is_extended_id:
                continue
            received_at = time.monotonic() - (time.time() - msg.timestamp)
            if not -.02 <= time.monotonic() - received_at <= CAN_TIMEOUT_S:
                continue
            self.ingest(msg.arbitration_id, bytes(msg.data), received_at)
        raise RuntimeError('CAN receive backlog: stopping feedback')

    def snapshot(self, now):
        """此检查必须放在每次发送运动目标之前；故障锁存后不会自动恢复。"""
        if self.latched_fault:
            raise FeedbackError(self.latched_fault)
        channels = {f'J{i+1} position': stamp for i, stamp in enumerate(self.position_times)}
        channels.update({f'J{i+1} torque': stamp for i, stamp in enumerate(self.torque_times)})
        channels.update({f'J{i+1} temperature/status': stamp for i, stamp in enumerate(self.temperature_times)})
        channels.update(gripper=self.gripper_time, arm_status=self.arm_status_time)
        missing = [name for name, stamp in channels.items() if not -.02 <= now - stamp <= CAN_TIMEOUT_S]
        if missing:
            raise FeedbackStaleError(missing)
        return Snapshot(self.q[:] + [self.gripper_q], self.torque[:] + [self.gripper_torque],
                        self.position_times[:] + [self.gripper_time],
                        self.torque_times[:] + [self.gripper_time])

    def checked_snapshot(self, bus, startup=False):
        """仅夹爪过期时等最多 0.10 s；等待期间不下发任何新运动目标。"""
        self.drain(bus)
        try:
            return self.snapshot(time.monotonic())
        except FeedbackStaleError as error:
            if startup or error.channels != ['gripper'] or not math.isfinite(self.gripper_time):
                raise
        deadline = time.monotonic() + GRIPPER_RECOVERY_S
        while time.monotonic() < deadline:
            self.drain(bus)
            try:
                return self.snapshot(time.monotonic())
            except FeedbackStaleError as error:
                if error.channels != ['gripper']:
                    raise
            time.sleep(.005)
        raise FeedbackStaleError(['gripper'])



# ==================== 6. 写入主臂 SDK：普通阻尼 / HOLD / 释放 ====================
class DampingOutput:
    """把算法输出的 mW 功率写入 PiPER-Mate；只接管所选舵机 ID。"""

    def __init__(self, servo: uservo.UartServoManager, ids, enabled=True):
        # 原控制器的 PortHandler 继承自 UartServoManager，支持 mate_demo.py
        # 使用的直接 SDK 方法；复用此对象，不另建串口或第二个舵机管理器。
        self.servo, self.ids, self.enabled = servo, ids, enabled
        # servo_id → (上次模式, 上次功率参数, 上次成功写入时间)。
        self.sent = {}

    def apply(self, powers, now, holding=False, *, gripper_holding=False):
        """powers 的顺序必须与 ids 一致；观察模式跳过实际阻尼写入。"""
        if not self.enabled:
            return
        for servo_id, power in zip(self.ids, powers):
            if not math.isfinite(power) or not 0 <= power <= 1500: #检查数字合理性
                raise ValueError('Invalid damping power')
            power = round(power)  #取整函数，最接近的数字
            # 零功率有特殊固件含义，零输出必须显式解锁。
            lock_power = HOLD_POWER_MW if holding else None
            if gripper_holding and servo_id == 6 and lock_power is None:
                lock_power = GRIPPER_HOLD_POWER_MW
            mode, value = ('locked', lock_power) if lock_power is not None else (
                ('unlocked', 900) if power == 0 else ('damping', power))
            previous = self.sent.get(servo_id)
            # 首次发送、模式变化、功率变化至少 10 mW 或距上次发送 0.5 s，
            # 才写串口，减少通信负担。阻尼降至零时会立即切换为解锁模式。
            if (previous is None or previous[0] != mode or abs(previous[1] - value) >= 10
                    or now - previous[2] >= .5):
                #发送的四个条件，1.第一次发送；2.模式变换；3。功率参数相差10；4.时间过了0.5s
                # 与 mate_demo.py 一样，直接调用 SDK 的阻尼/卸力接口。
                if mode == 'locked':
                    self.servo.stop_on_control_mode(servo_id, method=0x11, power=value)
                elif power == 0:
                    self.servo.stop_on_control_mode(servo_id, method=0x10, power=900)  #解锁
                else:
                    self.servo.set_damping(servo_id, power=power)
                self.sent[servo_id] = mode, value, now

    def close(self):
        """逐个尝试释放已选择的主臂舵机，返回解锁失败的 ID。"""
        failures = []
        if self.enabled:
            for servo_id in self.ids:
                try:
                    self.servo.stop_on_control_mode(servo_id, method=0x10, power=900)  #卸力10
                except Exception:
                    # 一个舵机失败不能阻止后续舵机尝试卸力。
                    failures.append(servo_id)
        return failures


# ==================== 7. 独立堵转检测：不是普通死区判据 ====================
class StallHold:
    """对应 RS controller.Feedback 的堵转部分，所有角差都在主臂“度”坐标比较。

    负载比足够大 + 角差 >=20° + 连续两个 .5 s 窗口无明显进展 -> HOLD。
    任意选中轴触发，就保持全部七个主臂舵机；角差 <=8°持续 .4 s 才解除触发。
    负载比来自原始力矩的独立滤波/归一化，不是普通阻尼的动力学残差。
    """
    def __init__(self, indices=range(7)):
        self.indices = tuple(indices)
        self.filtered, self.windows, self.counts, self.releases = {}, {}, {}, {}
        self.triggers = set()
        self.last = None
        self.loads = [0.] * 7

    @property
    def holding(self):
        return bool(self.triggers)

    def interrupt(self, now=None):
        # 缺帧前后的确认时间不可拼起来，但不能自行解除已建立的 HOLD。
        self.windows.clear()
        self.counts.clear()
        self.releases.clear()
        self.last = now

    def update(self, target_deg, actual_deg, torque_nm, now):
        dt = .033 if self.last is None else min(.1, max(0., now - self.last))
        self.last = now
        floors = [.2, .2, .2, .1, .1, .1, .1]
        references = [6., 6., 6., 1.5, 1.5, 1.5, 1.]
        for i in self.indices:
            target, actual, torque = target_deg[i], actual_deg[i], abs(torque_nm[i])
            error = abs(target - actual)
            self.filtered[i] = lowpass(self.filtered.get(i, torque), torque, dt, .12)
            self.loads[i] = min(1., max(0., (self.filtered[i] - floors[i]) / (references[i] - floors[i])))
            if i in self.triggers:
                if error <= 8.:
                    start = self.releases.setdefault(i, now)
                    if now - start >= .4:
                        self.triggers.remove(i)
                        self.releases.pop(i, None)
                else:
                    self.releases.pop(i, None)
                continue
            if error < 20. or self.loads[i] < .35:
                self.windows.pop(i, None)
                self.counts[i] = 0
                continue
            start, old_target, old_actual, old_error = self.windows.setdefault(i, (now, target, actual, error))
            if now - start < .5:
                continue
            self.windows[i] = now, target, actual, error
            toward = math.copysign(1., old_target - old_actual) * (actual - old_actual)
            progressing = toward > .5 or old_error - error >= 1.
            self.counts[i] = 0 if progressing else self.counts.get(i, 0) + 1
            if self.counts[i] >= 2:
                self.triggers.add(i)
                self.windows.pop(i, None)
                self.counts[i] = 0


class GripperHold:
    """Latch the follower target and detect a small opening gesture on the leader."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.held_angle = self.high_since = self.last_sample = None
        self.last_angle = self.last_leader_time = None
        self.release_steps = 0
        self.release_travel = 0.

    def update(self, angle, power, sample_time, now):
        """Use fresh CAN samples to lock and fresh leader angles to release."""
        if power == 0 or not -.02 <= now - sample_time <= SOURCE_AGE_S:
            self.reset()
            return
        if angle is None:
            self.high_since = self.last_sample = None
            self.last_angle = self.last_leader_time = None
            self.release_steps = 0
            self.release_travel = 0.
            return

        previous_angle, previous_time = self.last_angle, self.last_leader_time
        self.last_angle, self.last_leader_time = angle, now
        if self.held_angle is not None:
            delta = angle - previous_angle if previous_angle is not None else 0.
            if (previous_time is None or now - previous_time > SOURCE_AGE_S
                    or delta < -GRIPPER_MOTION_EPS_DEG
                    or delta > GRIPPER_HOLD_MAX_DELTA_DEG):
                self.release_steps = 0
                self.release_travel = 0.
            elif delta >= GRIPPER_MOTION_EPS_DEG:
                self.release_travel += delta
                if self.release_travel + 1e-9 >= GRIPPER_HOLD_RELEASE_STEP_DEG:
                    self.release_steps += 1
                    self.release_travel = 0.
                    if self.release_steps >= GRIPPER_HOLD_RELEASE_STEPS:
                        self.reset()
            return

        # The SDK command uses integer mW, so a filtered value near the cap can qualify.
        high_power = round(power) >= GRIPPER_HOLD_THRESHOLD_MW
        if (not high_power or previous_time is None
                or now - previous_time > SOURCE_AGE_S):
            self.high_since = None
        if self.last_sample is not None and sample_time <= self.last_sample:
            return
        if self.last_sample is None or sample_time - self.last_sample > SOURCE_AGE_S:
            self.high_since = None
        self.last_sample = sample_time
        if high_power:
            if self.high_since is None:
                self.high_since = sample_time
            if sample_time - self.high_since + 1e-9 >= GRIPPER_HOLD_CONFIRM_S:
                self.held_angle = angle


class IntegratedFeedback:
    """组织普通阻尼、全轴堵转 HOLD 和夹爪 HOLD，可离线测试。"""
    def __init__(self, model, arm_max=DEFAULT_POWER_MW, gripper_max=GRIPPER_MAX_POWER_MW,
                 part='both', enabled=False, hold_enabled=False, gripper_options=None,
                 *, gripper_hold_enabled=False):
        self.enabled = enabled
        self.hold_enabled = hold_enabled
        self.arm = JointFeedback(model, arm_max, home_guard=True) if part in ('joints', 'both') else None
        self.gripper = GripperFeedback(gripper_max, **(gripper_options or {})) if part in ('gripper', 'both') else None
        selected = (list(range(6)) if self.arm else []) + ([6] if self.gripper else [])
        self.hold = StallHold(selected)
        self.gripper_hold = GripperHold() if gripper_hold_enabled and self.gripper and enabled else None
        self.gripper_releasing = False
        self.held_target = None
        self.powers = [0.] * 7

    @property
    def gripper_holding(self):
        return self.gripper_hold is not None and self.gripper_hold.held_angle is not None

    def update_leader_intent(self, angle_deg, now):
        """只确认方向并允许平滑减阻；不读取新负载，不增加输出。"""
        if self.gripper is None:
            return False
        self.gripper.note_leader(angle_deg, now)
        old = self.powers[6]
        self.gripper.relax_for_leader(now)
        self.powers[6] = min(old, self.gripper.power)
        return self.powers[6] < old

    def command_for(self, requested):
        # 诊断模式可以显示“会触发 HOLD”，但不能篡改实际遥控目标。
        if self.enabled and self.hold_enabled and self.hold.holding and self.held_target is not None:
            return self.held_target[:]
        target = requested[:]
        if self.gripper_holding:
            target[6] = self.gripper_hold.held_angle
        return target

    def update_dynamic(self, q, torque, now, position_times, torque_times, *, leader_gripper_deg=None):
        # 与 RS DynamicObserver 一样：任一反馈轴超过估计器 150 ms 限制，
        # 两路普通阻尼一起清零。通信是否应退出，由 CANFeedback 的 250 ms 门限决定。
        self.powers = [0.] * 7
        if any(not -.02 <= now - t <= SOURCE_AGE_S for t in [*position_times, *torque_times]):
            if self.arm:
                self.arm.reset()
            if self.gripper:
                self.gripper.reset()
        else:
            if self.arm:
                self.powers[:6] = self.arm.update(q[:6], torque[:6], now, position_times[:6],
                                                   torque_received_at=torque_times[:6])
            if self.gripper:
                self.powers[6] = self.gripper.update(q[6], torque[6], now, position_times[6],
                                                     leader_angle_deg=leader_gripper_deg)
        if self.gripper_hold is not None:
            was_holding = self.gripper_holding
            self.gripper_hold.update(leader_gripper_deg, self.powers[6], position_times[6], now)
            self.gripper_releasing = was_holding and not self.gripper_holding

    def update(self, sent_target, q, torque, now, position_times, torque_times, *, leader_gripper_deg=None):
        self.update_dynamic(q, torque, now, position_times, torque_times,
                            leader_gripper_deg=sent_target[6] if leader_gripper_deg is None else leader_gripper_deg)
        if not self.hold_enabled:
            return
        # 六关节还原主臂方向；夹爪 q 已经是行程对应的主臂等效 rad。
        target = [sent_target[i] / JOINT_SIGNS[i] for i in range(6)] + [sent_target[6]]
        actual = [math.degrees(q[i]) / JOINT_SIGNS[i] for i in range(6)] + [math.degrees(q[6])]
        self.hold.update(target, actual, torque, now)
        if self.enabled and self.hold_enabled and self.hold.holding and self.held_target is None:
            self.held_target = sent_target[:]
        elif not self.hold.holding:
            self.held_target = None

    def leader_gap(self, now=None):
        if self.hold_enabled:
            self.hold.interrupt(now)

    def output(self):
        if self.hold_enabled and self.hold.holding:
            return [float(HOLD_POWER_MW)] * 7, True
        powers = self.powers[:]
        if self.gripper_holding:
            powers[6] = GRIPPER_HOLD_POWER_MW
        elif self.gripper_releasing:
            powers[6] = 0.  # 本轮先显式卸力，下轮恢复普通阻尼。
        return powers, False


# ==================== 8. 主臂串口、可靠读帧、原遥控映射 ====================
class CheckedSerial(serial.Serial):
    """SDK 会吞部分 SerialException；转换后向上抛出，让主循环立即清理。"""
    def write(self, data):
        try:
            written = super().write(data)
        except serial.SerialException as error:
            raise ConnectionError('PiPER-Mate serial write failed') from error
        if written != len(data):
            raise ConnectionError('PiPER-Mate short serial write')
        return written


class LeaderConnection:
    """使用 mate_demo.py 的 UartServoManager，仅打开一次串口。

    读反馈时不用 SDK 的旧状态缓存：逐包检查本轮实际收到的 Monitor 回包。
    SDK 负责同步查询命令和包校验；本类负责有界等待、缺失 ID 和一次补读。
    """
    def __init__(self, port='/dev/ttyUSB0', uart=None):
        self.uart = uart if uart is not None else CheckedSerial(port, 1000000, timeout=0, write_timeout=.1)
        self.servo = uservo.UartServoManager(self.uart)
        self.fresh = {}
        self.pending_zero = {}
        self.last_angles = {}
        self.retry_count = 0
        self.fault = None

    #解析一份舵机回包
    def ingest_monitor(self, payload):
        if len(payload) != 16:
            return
        servo_id, _, _, _, temp_raw, status, raw_angle, turn = struct.unpack('<BHHHHBih', payload)
        if servo_id not in range(7) or (raw_angle == -235929599 and turn == 0):
            return
        if status & 0xFE:
            self.fault = f'Leader servo {servo_id}: status=0x{status:02x}'
            return
        if 0 < temp_raw < 4096:
            temperature = 1 / (math.log(temp_raw / (4096 - temp_raw)) / 3435 + 1 / 298.15) - 273.15
            if temperature >= MAX_TEMPERATURE_C:
                self.fault = f'Leader servo {servo_id}: temperature={temperature:.1f}C'
                return
        angle = raw_angle / 10.
        # 对从非零突然跳到零的样本要求连续三次确认，不把 SDK 默认的零当真实角度。
        if angle == 0. and abs(self.last_angles.get(servo_id, 0.)) > 1.:
            self.pending_zero[servo_id] = self.pending_zero.get(servo_id, 0) + 1
            if self.pending_zero[servo_id] < 3:
                return
        else:
            self.pending_zero.pop(servo_id, None)
        self.fresh[servo_id] = angle
        self.last_angles[servo_id] = angle

    #发一份轮询，限时接受，指定id
    def read_once(self, ids, timeout=.04):
        # 清掉旧队列/半包后再发请求；只接受本轮真实回包。
        self.uart.reset_input_buffer()
        self.servo.pkt_buffer = uservo.PacketBuffer()
        payload = struct.pack('<BBB', self.servo.CODE_QUERY_SERVO_MONITOR, 1, len(ids)) + bytes(ids)
        self.servo.send_request(self.servo.CODE_SYNC_COMMAND, payload)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.uart.in_waiting:
                for byte in self.uart.read(self.uart.in_waiting):
                    self.servo.pkt_buffer.update(bytes([byte]))
                while self.servo.pkt_buffer.has_valid_packet():
                    packet = self.servo.pkt_buffer.get_packet()
                    result = uservo.Packet.unpack(packet)
                    if result is not None and result[0] == self.servo.CODE_QUERY_SERVO_MONITOR:
                        self.ingest_monitor(result[1])  #检测
                if self.fault:
                    raise FeedbackError(self.fault)
                if all(i in self.fresh for i in ids):
                    return
            else:
                time.sleep(.0005)

    #完整的7个电机
    def read(self):
        started = time.monotonic()
        self.fresh = {}
        self.retry_count = 0
        self.read_once(list(range(7)))
        missing = [i for i in range(7) if i not in self.fresh]
        if missing and time.monotonic() - started < LEADER_TIMEOUT_S / 2:
            self.retry_count = 1
            self.read_once(missing)
        if len(self.fresh) != 7:
            return None
        return [self.fresh[i] for i in range(7)]

    def close(self):
        self.uart.close()


def map_leader(angles_deg):
    """原遥控映射：J1/J4/J6 反向、六轴限幅；夹爪保留 45°/80 mm 比例。

    返回六个从臂关节角度（度）和一个夹爪手柄等效角度（度）。
    不在这里套动力学反向，也不把 mW 当成 Nm。
    """
    if len(angles_deg) != 7 or not all(math.isfinite(x) for x in angles_deg):  #保证deg是有限数
        raise FeedbackError('Seven finite leader angles required')
    joints = [max(lo, min(sign * angle, hi)) for angle, sign, (lo, hi) in
              zip(angles_deg[:6], JOINT_SIGNS, JOINT_LIMITS_DEG)]   #处理过后的6关节值
    return joints + [angles_deg[6]]


def teleoperation_diagnostics(angles_deg, sent_target, q):
    """区分主臂读取、限幅、目标发送与从臂跟随；主臂 ID 从 0 开始。"""
    raw = 'MISSING' if angles_deg is None else [round(x, 2) for x in angles_deg[:6]]
    sent = None if sent_target is None else [round(x, 2) for x in sent_target[:6]]
    clipped = [] if angles_deg is None else [
        i for i, (angle, sign, (lo, hi)) in enumerate(zip(angles_deg[:6], JOINT_SIGNS, JOINT_LIMITS_DEG))
        if not lo <= angle * sign <= hi]
    return (f'leader_deg(ID0..5)={raw} sent_deg(J1..6)={sent}'
            f' actual_deg(J1..6)={[round(math.degrees(x), 2) for x in q[:6]]}'
            f' clipped_ID={clipped}')


def diagnose_leader(port):
    """仅读本轮主臂 Monitor 回包，不连接从臂、不写阻尼、不复位圈数或零点。"""
    leader = LeaderConnection(port)
    print('只读主臂诊断：缓慢转动 ID2，观察 raw_deg；未连接 CAN，无运动目标/解锁/复位。')
    try:
        while True:
            leader.fresh = {}
            leader.read_once(list(range(7)))
            messages = []
            for i in range(7):
                angle = leader.fresh.get(i)
                if angle is None:
                    messages.append(f'ID{i}: NO_FRESH_SAMPLE')
                elif i < 6:
                    lo, hi = JOINT_LIMITS_DEG[i]
                    signed = angle * JOINT_SIGNS[i]
                    target = max(lo, min(signed, hi))
                    clipped = ' CLIPPED' if signed != target else ''
                    messages.append(f'ID{i}: raw_deg={angle:.2f} -> J{i+1} target_deg={target:.2f}{clipped}')
                else:
                    messages.append(f'ID6: raw_deg={angle:.2f}')
            print(' | '.join(messages), flush=True)
            time.sleep(.5)
    except KeyboardInterrupt:
        print('\n停止只读主臂诊断')
    finally:
        leader.close()


class CheckedTransmit:
    """让 SDK 的“发送失败只打日志”变为异常，不把未发出的目标计入 HOLD。

    只在本会话临时包装实际 CAN transport；退出恢复原方法，不改已安装的 SDK。
    兼容 SDK 公开/旧版私有成员命名。未知版本找不到传输接口时拒绝运行。
    """
    def __init__(self, piper):
        self.transport = getattr(piper, '_arm_can', None)
        if self.transport is None:
            self.transport = getattr(piper, '_C_PiperInterface_V2__arm_can', None)
        if self.transport is None or not hasattr(self.transport, 'SendCanMessage'):
            raise FeedbackError('Unsupported Piper SDK CAN transport; cannot verify command transmission')
        self.original = self.transport.SendCanMessage
        success = self.transport.CAN_STATUS.SEND_MESSAGE_SUCCESS

        def checked_send(can_id, data):
            result = self.original(can_id, data)
            if result != success:
                raise FeedbackError(f'Piper CAN transmit failed: id=0x{can_id:x}, status={result}')
            return result

        self.transport.SendCanMessage = checked_send

    def close(self):
        self.transport.SendCanMessage = self.original


def send_follower(piper, target):
    """直接在此文件下发原脚本的 JointCtrl / GripperCtrl，失败则抛出。"""
    joints = [int(x * 1000.) for x in target[:6]]  # 度 -> 0.001°。
    stroke_um = int(target[6] / 45. * 80000.)       # 手柄度 -> 微米。
    # 把实际发送的整数值还原后返回，HOLD 比较的是实际命令而非取整前的目标。
    piper.JointCtrl(*joints)
    piper.GripperCtrl(stroke_um, 1000, 0x01, 0)
    return [x / 1000. for x in joints] + [stroke_um / 80000. * 45.]


# ==================== 9. 完整遥控循环（按此顺序阅读） ====================
def add_hold_arguments(parser):
    hold_modes = parser.add_mutually_exclusive_group()
    hold_modes.add_argument('--hold-enable', action='store_true', help='显式启用RS全轴HOLD，须同时启用反馈')
    hold_modes.add_argument('--gripper-hold-enable', action='store_true',
                            help='启用夹爪独立HOLD，须同时启用反馈且包含夹爪')


def validate_hold_arguments(parser, args):
    if args.hold_enable and not args.feedback_enable:
        parser.error('--hold-enable requires --feedback-enable')
    if args.gripper_hold_enable:
        if not args.feedback_enable:
            parser.error('--gripper-hold-enable requires --feedback-enable')
        if args.part == 'joints':
            parser.error('--gripper-hold-enable requires --part gripper or both')
        if args.gripper_max_power_mw < GRIPPER_HOLD_THRESHOLD_MW:
            parser.error(f'--gripper-hold-enable requires a gripper cap of at least {GRIPPER_HOLD_THRESHOLD_MW} mW')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', default='/dev/ttyUSB0')
    parser.add_argument('--diagnose-leader', action='store_true',
                        help='仅读主臂原始角度与映射，不连接 CAN、不解锁/复位、不发送运动或阻尼')
    parser.add_argument('--can', dest='can_name', default='can0')
    parser.add_argument('--rate', type=float, default=DEFAULT_RATE_HZ)
    parser.add_argument('--part', choices=['gripper', 'joints', 'both'], default='both')
    parser.add_argument('--arm-max-power-mw', type=int, default=DEFAULT_POWER_MW)
    parser.add_argument('--gripper-max-power-mw', type=int, default=GRIPPER_MAX_POWER_MW)
    parser.add_argument('--feedback-enable', action='store_true')
    add_hold_arguments(parser)
    parser.add_argument('--gripper-min-power-mw', type=int, default=GRIPPER_BASE_POWER_MW)
    parser.add_argument('--gripper-deadzone-nm', type=float, default=GRIPPER_DEADZONE_NM)
    parser.add_argument('--gripper-full-scale-nm', type=float, default=GRIPPER_FULL_SCALE_NM)
    parser.add_argument('--gripper-rise-mw-s', type=float, default=GRIPPER_RISE_MW_S)
    parser.add_argument('--gripper-open-step-deg', type=float, default=GRIPPER_OPEN_STEP_DEG)
    parser.add_argument('--gripper-open-ratio', type=float, default=GRIPPER_OPEN_RATIO)
    parser.add_argument('--gripper-open-max-power-mw', type=int, default=GRIPPER_OPEN_MAX_POWER_MW)
    parser.add_argument('--gripper-direction-confirm-s', type=float, default=GRIPPER_DIRECTION_CONFIRM_S)
    parser.add_argument('--gripper-direction-samples', type=int, default=GRIPPER_DIRECTION_SAMPLES)
    parser.add_argument('--urdf', type=Path, default=MODEL_PATH)
    parser.add_argument('--model-sha256', help='替换 URDF 时，显式提供已核对的 SHA256')
    args = parser.parse_args(argv)
    if args.diagnose_leader:
        if args.feedback_enable or args.hold_enable or args.gripper_hold_enable:
            parser.error('--diagnose-leader cannot be combined with feedback/HOLD output')
        diagnose_leader(args.port)
        return

    #参数合理性判断
    if not math.isfinite(args.rate) or not 1 <= args.rate <= 200:
        parser.error('--rate must be within 1..200 Hz')
    if any(not 400 <= p <= 1500 for p in (args.arm_max_power_mw, args.gripper_max_power_mw)):
        parser.error('ordinary power limits must be within 400..1500 mW, as in RS')

    #加载urdf动力学模型
    validate_hold_arguments(parser, args)
    gripper_options = dict(base_power_mw=args.gripper_min_power_mw,
                           deadzone_nm=args.gripper_deadzone_nm,
                           full_scale_nm=args.gripper_full_scale_nm,
                           rise_mw_s=args.gripper_rise_mw_s,
                           open_step_deg=args.gripper_open_step_deg,
                           open_ratio=args.gripper_open_ratio,
                           open_max_power_mw=args.gripper_open_max_power_mw,
                           direction_confirm_s=args.gripper_direction_confirm_s,
                           direction_samples=args.gripper_direction_samples)
    try:
        GripperFeedback(args.gripper_max_power_mw, **gripper_options)
    except ValueError as error:
        parser.error(str(error))
    model = None
    if args.part in ('joints', 'both'):
        expected_hash = args.model_sha256 or MODEL_SHA256
        digest = hashlib.sha256(args.urdf.read_bytes()).hexdigest()
        if digest != expected_hash:
            parser.error('URDF checksum mismatch; verify the model before supplying --model-sha256')
        model = PiperDynamics(args.urdf)
        # 限位守卫用实际遥控软限位与 URDF 物理限位的交集。
        model.limits = [(max(lo, math.radians(soft_lo)), min(hi, math.radians(soft_hi)))
                        for (lo, hi), (soft_lo, soft_hi) in zip(model.limits, JOINT_LIMITS_DEG)]

    #创建力反馈计算器
    feedback = IntegratedFeedback(model, args.arm_max_power_mw, args.gripper_max_power_mw,
                                  args.part, args.feedback_enable, args.hold_enable, gripper_options,
                                  gripper_hold_enabled=args.gripper_hold_enable)
    reader = CANFeedback()
    leader = piper = output = bus = checked_tx = None
    leader_gap_since = None
    try:
        # 建立通信连接，
        # 负责读取从臂返回的位置和力矩数据。can监听先建立；它只接收，不下发运动指令。
        bus = can.Bus(channel=args.can_name, interface='socketcan', can_filters=[
            {'can_id': cid, 'can_mask': 0x7FF, 'extended': False}
            for cid in [0x2A1, *range(0x251, 0x257), *range(0x261, 0x267), *range(0x2A5, 0x2A9)]])
        #uart串口连接，读取实际角度，发送阻尼指令。
        leader = LeaderConnection(args.port)

        # 启动解锁/多圈计数复位与原 piper_pipermate.py 保持一致。
        initial_release = DampingOutput(leader.servo, list(range(7)))
        failures = initial_release.close()
        if failures:
            raise FeedbackError(f'Initial leader unlock failed: {failures}')
        leader.servo.reset_multi_turn_angle(0xFF)

        #阻尼输出对象
        output = DampingOutput(leader.servo, list(range(7)), args.feedback_enable)

        #创建piper控制接口
        piper = C_PiperInterface_V2.get_instance(can_name=args.can_name, judge_flag=True, can_auto_init=True)
        checked_tx = CheckedTransmit(piper)
        piper.ConnectPort()
        piper.ModeCtrl(ctrl_mode=0x01, move_mode=0x01, move_spd_rate_ctrl=100, is_mit_mode=0xAD)
        # 不擅自新增从臂使能或回零动作；沿用原脚本的外部使能流程。
        deadline = time.monotonic() + STARTUP_TIMEOUT_S

        #检测从臂反馈正常
        while True:
            try:
                reader.checked_snapshot(bus, startup=True)
                break
            except FeedbackStaleError:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(.005)
        print(f'单文件遥控+反馈；part={args.part}；实际阻尼输出={args.feedback_enable}；HOLD启用={args.hold_enable}')
        if args.gripper_hold_enable:
            print(f'夹爪HOLD启用；门槛={GRIPPER_HOLD_THRESHOLD_MW} mW；持续={GRIPPER_HOLD_CONFIRM_S:g} s')
        print(f'夹爪策略={GRIPPER_PROFILE}；脚本={Path(__file__).resolve()}；参数={gripper_options}')
        print('正装 Piper/标准夹爪，模型与力矩未实机标定；Ctrl+C 退出。')
        shown = 0.
        sent = None


        while True:
            begin = time.monotonic()
            if leader_gap_since is not None and begin - leader_gap_since >= LEADER_TIMEOUT_S:
                raise FeedbackError('Leader missing for 0.25 s; no new follower target sent')
            angles = leader.read()  # 本轮读帧 + 最多一次补读。
            after_read = time.monotonic()
            # 超时后即使刚好收到迟来的正常帧，也不自动恢复控制。
            if leader_gap_since is not None and after_read - leader_gap_since >= LEADER_TIMEOUT_S:
                raise FeedbackError('Leader missing for 0.25 s; late sample rejected')
            if angles is not None:
                if feedback.update_leader_intent(angles[6], after_read) and not feedback.gripper_holding:
                    reduced, holding = feedback.output()
                    output.apply(reduced, after_read, holding=holding)
            snapshot = reader.checked_snapshot(bus)  # 必须先检查 CAN，再允许发送目标。
            now = time.monotonic()
            if angles is None:
                if leader_gap_since is None:
                    leader_gap_since = begin
                if now - leader_gap_since >= LEADER_TIMEOUT_S:
                    raise FeedbackError('Leader missing for 0.25 s')
                # 与 RS 一样：暂停新目标，普通阻尼继续用新鲜从臂数据计算。
                # 保留已有全轴 HOLD；夹爪 HOLD 仍检查 CAN 时效并清除手势进度。
                feedback.leader_gap(now)
                feedback.update_dynamic(snapshot.q, snapshot.torque, now,
                                        snapshot.position_times, snapshot.torque_times)
            else:
                leader_gap_since = None
                requested = map_leader(angles)
                commanded = feedback.command_for(requested)  # HOLD 时返回冻结目标。
                sent = send_follower(piper, commanded)
                # 对齐 RS：下发后再次取真实 CAN 状态，再计算本轮阻尼/HOLD。
                snapshot = reader.checked_snapshot(bus)
                now = time.monotonic()
                feedback.update(sent, snapshot.q, snapshot.torque, now,
                                snapshot.position_times, snapshot.torque_times,
                                leader_gripper_deg=requested[6])
            powers, holding = feedback.output()
            output.apply(powers, now, holding=holding, gripper_holding=feedback.gripper_holding)
            if now - shown >= .5:
                state = 'HOLD' if holding else 'DAMPING/FREE'
                if feedback.gripper_holding:
                    state = 'GRIPPER_HOLD'
                diagnostic = ''
                if feedback.gripper:
                    grip = feedback.gripper
                    diagnostic = (f' gripper={grip.state} opening={grip.opening}'
                                  f' raw_Nm={snapshot.torque[6]:.3f} filtered_Nm={grip.residual_nm:.3f}'
                                  f' deadzone_Nm={grip.deadzone_nm:.3f} target_mW={grip.target_power:.0f}'
                                  f' age_ms={1000*(now-snapshot.torque_times[6]):.0f}')
                print(f'{state} calculated_output_mW={[round(p) for p in powers]} leader_retry={leader.retry_count}{diagnostic}')
                shown = now
            time.sleep(max(0., 1. / args.rate - (time.monotonic() - begin)))
    except KeyboardInterrupt:
        print('\n停止遥控与反馈')
    finally:
        # 首先逐轴尝试卸掉主臂反馈，再关连接。没有自动从臂回零/关电机动作。
        if output:
            failures = output.close()
            if failures:
                print(f'Leader unlock failed: {failures}', file=sys.stderr)
        try:
            if piper:
                try:
                    piper.DisconnectPort()
                finally:
                    if checked_tx:
                        checked_tx.close()
        finally:
            try:
                if leader:
                    leader.close()
            finally:
                if bus:
                    bus.shutdown()


if __name__ == '__main__':
    main()
