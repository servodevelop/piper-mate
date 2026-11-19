#!/usr/bin/env python3
"""PiPER-Mate 七轴遥操作和实时网页监控。

实机：python piper_feedback_web.py --feedback-enable
夹爪HOLD：python piper_feedback_web.py --part gripper --feedback-enable --gripper-hold-enable
演示：python piper_feedback_web.py --demo
打开终端显示的网址。实机版本单独运行，会发送跟随目标。
"""

import argparse
from contextlib import contextmanager
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import sys
from threading import Thread
import time
from types import SimpleNamespace
from urllib.parse import urlsplit

import can

from piper_feedback import (
    C_PiperInterface_V2, CANFeedback, DampingOutput, CheckedTransmit,
    DEFAULT_POWER_MW, DEFAULT_RATE_HZ, FeedbackError, FeedbackStaleError,
    GRIPPER_BASE_POWER_MW, GRIPPER_DEADZONE_NM, GRIPPER_DIRECTION_CONFIRM_S,
    GRIPPER_DIRECTION_SAMPLES, GRIPPER_FULL_SCALE_NM, GRIPPER_MAX_POWER_MW,
    GRIPPER_HOLD_CONFIRM_S, GRIPPER_HOLD_THRESHOLD_MW,
    GRIPPER_OPEN_MAX_POWER_MW, GRIPPER_OPEN_RATIO, GRIPPER_OPEN_STEP_DEG,
    GRIPPER_PROFILE, GRIPPER_RISE_MW_S, GripperFeedback, IntegratedFeedback,
    JOINT_LIMITS_DEG, JOINT_SIGNS, LEADER_TIMEOUT_S, LeaderConnection,
    MODEL_PATH, MODEL_SHA256, PiperDynamics, SOURCE_AGE_S, STARTUP_TIMEOUT_S,
    add_hold_arguments, diagnose_leader, map_leader, send_follower, validate_hold_arguments,
)

WEB_INTERVAL_S = .1
WEB_PAGE = Path(__file__).with_name('piper_feedback_web.html')


def make_sample(snapshot, feedback, output, target, powers, holding, leader_ready, now):
    """读取控制循环刚处理的状态，并转换为网页所用的单位。"""
    ages = [now - stamp for stamp in [*snapshot.position_times, *snapshot.torque_times]]
    estimator_fresh = all(-.02 <= age <= SOURCE_AGE_S for age in ages)
    observers = (feedback.arm.axes if feedback.arm else [None] * 6) + [feedback.gripper]
    axes = []
    for i, observer in enumerate(observers):
        scale = 80. / 45. if i == 6 else 1.
        written = output.sent.get(i) if output.enabled else None
        valid = observer is not None and estimator_fresh
        axes.append({
            'actual': math.degrees(snapshot.q[i]) * scale,
            'target': None if target is None else target[i] * scale,
            'torque_nm': snapshot.torque[i],
            'filtered_nm': observer.residual_nm if valid else None,
            'deadzone_nm': observer.deadzone_nm if valid else None,
            'computed_mw': powers[i],
            'written_mw': (None if written is None else
                           0 if written[0] == 'unlocked' else written[1]),
            'age_ms': 1000. * max(0., ages[i], ages[i + 7]),
        })
    grip = feedback.gripper
    return {
        'axes': axes,
        'holding': holding,
        'gripper_holding': feedback.gripper_holding,
        'leader_ready': leader_ready,
        'feedback_enabled': output.enabled,
        'estimator_fresh': estimator_fresh,
        'gripper_state': grip.state if grip else None,
        'gripper_opening': grip.opening if grip and estimator_fresh else None,
    }


class Telemetry:
    def __init__(self, demo):
        self.demo = demo
        # Each publish replaces one complete sample. The HTTP thread never accesses hardware.
        self.latest = None

    def publish(self, sample, now):
        self.latest = (sample, now)

    def read(self):
        latest = self.latest
        if latest is None:
            return {'demo': self.demo, 'sample': None, 'age_ms': None}
        sample, now = latest
        return {'demo': self.demo, 'sample': sample,
                'age_ms': 1000. * (time.monotonic() - now)}


@contextmanager
def serve_web(host, port, demo):
    page = WEB_PAGE.read_bytes()
    telemetry = Telemetry(demo)

    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            self.request.settimeout(2.)
            super().setup()

        def do_GET(self):
            path = urlsplit(self.path).path
            if path == '/':
                data, content_type = page, 'text/html; charset=utf-8'
            elif path == '/api/feedback':
                data = json.dumps(telemetry.read(), allow_nan=False).encode('utf-8')
                content_type = 'application/json; charset=utf-8'
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def log_request(self, code='-', size='-'):
            pass

    with ThreadingHTTPServer((host, port), Handler) as server:
        worker = Thread(target=server.serve_forever, kwargs={'poll_interval': .1}, daemon=True)
        worker.start()
        try:
            address = '127.0.0.1' if host == '0.0.0.0' else host
            print(f'网页监控 http://{address}:{server.server_port}/', flush=True)
            yield telemetry
        finally:
            server.shutdown()
            worker.join()


def run_demo(telemetry):
    start = time.monotonic()
    while True:
        now = time.monotonic()
        elapsed = now - start
        phase = [elapsed + i * .55 for i in range(7)]
        wave = [math.sin(x) for x in phase]
        targets = [15. * x for x in wave[:6]] + [22.5 + 10. * wave[6]]
        measured = [math.radians(x - 1.5 * math.cos(p)) for x, p in zip(targets, phase)]
        torque = [1.2 * x for x in wave]
        powers = [round(500. * abs(x)) for x in wave]
        snapshot = SimpleNamespace(q=measured, torque=torque, position_times=[now - .012] * 7,
                                   torque_times=[now - .018] * 7)
        axes = [SimpleNamespace(residual_nm=.7 * x, deadzone_nm=.25) for x in wave]
        grip = axes[6]
        grip.opening = math.cos(phase[6]) > 0
        grip.state = 'DEMO'
        feedback = SimpleNamespace(arm=SimpleNamespace(axes=axes[:6]), gripper=grip,
                                   gripper_holding=False)
        output = SimpleNamespace(enabled=False, sent={})
        telemetry.publish(make_sample(snapshot, feedback, output, targets, powers,
                                      False, True, now), now)
        time.sleep(WEB_INTERVAL_S)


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
    parser.add_argument('--web-host', default='127.0.0.1', help='网页监听地址')
    parser.add_argument('--web-port', type=int, default=8765, help='网页端口')
    parser.add_argument('--demo', action='store_true', help='使用模拟数值，不连接设备')
    args = parser.parse_args(argv)
    if not 0 <= args.web_port <= 65535:
        parser.error('--web-port must be within 0..65535')
    if args.demo:
        if args.diagnose_leader or args.feedback_enable or args.hold_enable or args.gripper_hold_enable:
            parser.error('--demo cannot be combined with diagnostics or feedback/HOLD output')
        try:
            with serve_web(args.web_host, args.web_port, demo=True) as telemetry:
                run_demo(telemetry)
        except KeyboardInterrupt:
            pass
        return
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
    with serve_web(args.web_host, args.web_port, demo=False) as telemetry:
        run_controller(args, feedback, gripper_options, telemetry)


def run_controller(args, feedback, gripper_options, telemetry):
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
        print(f'遥控+网页监控；part={args.part}；实际阻尼输出={args.feedback_enable}；全轴HOLD启用={args.hold_enable}')
        if args.gripper_hold_enable:
            print(f'夹爪HOLD启用；门槛={GRIPPER_HOLD_THRESHOLD_MW} mW；持续={GRIPPER_HOLD_CONFIRM_S:g} s')
        print(f'夹爪策略={GRIPPER_PROFILE}；脚本={Path(__file__).resolve()}；参数={gripper_options}')
        print('正装 Piper/标准夹爪，模型与力矩未实机标定；Ctrl+C 退出。')
        shown = 0.
        sent = None
        published = float('-inf')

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
            if now - published >= WEB_INTERVAL_S:
                telemetry.publish(make_sample(snapshot, feedback, output, sent, powers,
                                              holding, angles is not None, now), now)
                published = now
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
