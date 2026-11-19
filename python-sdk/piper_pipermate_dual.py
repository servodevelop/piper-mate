#!/usr/bin/env python3
"""Two PiPER-Mate leaders control two Piper followers without force feedback.

Position mapping is inherited from piper_pipermate.py. Followers must be enabled
separately, as with that script. Closing connections does not disable followers.
"""
import argparse
import logging
import math
import os
import time

from piper_pipermate import PiPER_MateAgilex, starai_PortHandler, C_PiperInterface_V2

logger = logging.getLogger(__name__)


class _Pair(PiPER_MateAgilex):
    """Reuse the single-arm mapping, with strict I/O and explicit lifecycle."""

    def __init__(self, port, can_name, gripper_exist):
        # Hardware is opened only by connect(), so failed startup can be cleaned up.
        self.port = port
        self.can_name = can_name
        self.gripper_exist = gripper_exist
        self.servo_ids = list(range(7 if gripper_exist else 6))
        self.joint_names = [f'joint{i}' for i in range(1, 7)]
        if gripper_exist:
            self.joint_names.append('gripper')
        self.fashionstar_handler = None
        self.piper_interface = None

    def connect(self):
        self.fashionstar_handler = starai_PortHandler(self.port, 1000000)
        self.fashionstar_handler.openPort()
        for servo_id in self.servo_ids:
            self.fashionstar_handler.write['Stop_On_Control_Mode'](servo_id, 'unlocked', 900)
        self.fashionstar_handler.reset_multi_turn_angle(0xff)
        self.piper_interface = C_PiperInterface_V2.get_instance(
            can_name=self.can_name, judge_flag=True, can_auto_init=True)
        self.piper_interface.ConnectPort()
        self.check_connection()
        self.piper_interface.ModeCtrl(
            ctrl_mode=0x01, move_mode=0x01, move_spd_rate_ctrl=100, is_mit_mode=0xAD)
        self.check_connection()

    def check_connection(self):
        # SDK send calls may log CAN errors without raising. These health signals
        # detect reported failures, but do not acknowledge delivery of each target.
        interface = self.piper_interface
        if (not interface.get_connect_status()
                or not interface.GetCanBus().is_can_bus_ok() or not interface.isOk()):
            raise ConnectionError(f'Piper CAN connection unhealthy: {self.can_name}')

    def get_fashionstar_joint_states(self):
        motors = dict(zip(self.joint_names, self.servo_ids))
        data = self.fashionstar_handler.sync_read['Monitor'](motors)
        states = {}
        for name, servo_id in motors.items():
            angle = float(data[name].current_position)
            if not math.isfinite(angle):
                raise ValueError(f'{self.port}: nonfinite position for {name}')
            states[name] = self.servoangle2jointstate(servo_id, angle)
        return states

    def control_piper_joints(self, states):
        # Do not swallow transport failures or replace missing positions with zero.
        angles = [int(self.radians_to_degrees(states[f'joint{i}']) * 1000)
                  for i in range(1, 7)]
        self.piper_interface.JointCtrl(*angles)
        self.check_connection()
        if self.gripper_exist:
            self.piper_interface.GripperCtrl(int(states['gripper'] * 1000000), 1000, 0x01, 0)
            self.check_connection()

    def close(self):
        # Leaders remain unlocked; never add damping/feedback on either side.
        for resource, method in ((self.piper_interface, 'DisconnectPort'),
                                 (self.fashionstar_handler, 'closePort')):
            if resource is not None:
                try:
                    getattr(resource, method)()
                except Exception:
                    logger.exception('Could not close %s (%s, %s)', method, self.port, self.can_name)
        self.piper_interface = None
        self.fashionstar_handler = None


class DualPiperMate:
    def __init__(self, left_port, right_port, left_can, right_can, gripper_exist=True):
        if not all(str(x).strip() for x in (left_port, right_port, left_can, right_can)):
            raise ValueError('UART ports and CAN interfaces must not be empty')
        if os.path.realpath(left_port) == os.path.realpath(right_port):
            raise ValueError('Left and right leaders require different UART ports')
        if left_can == right_can:
            raise ValueError('Left and right followers require different CAN interfaces')
        self.left = _Pair(left_port, left_can, gripper_exist)
        self.right = _Pair(right_port, right_can, gripper_exist)
        self.is_connected = False

    def connect(self):
        if self.is_connected:
            raise RuntimeError('Dual controller is already connected')
        try:
            self.left.connect()
            self.right.connect()
            self.is_connected = True
        except BaseException:
            self.close()
            raise

    def step(self):
        if not self.is_connected:
            raise RuntimeError('Dual controller is not connected')
        self.left.check_connection()
        self.right.check_connection()
        # Read BOTH sides before either write. This is sequential, not hard realtime.
        left = self.left.get_fashionstar_joint_states()
        right = self.right.get_fashionstar_joint_states()
        self.left.check_connection()
        self.right.check_connection()
        self.left.control_piper_joints(left)
        self.right.control_piper_joints(right)
        return left, right

    def close(self):
        self.is_connected = False
        self.left.close()
        self.right.close()


def _rate(value):
    rate = float(value)
    if not math.isfinite(rate) or not 1 <= rate <= 200:
        raise argparse.ArgumentTypeError('rate must be finite and within 1–200 Hz')
    return rate


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--left-port', default='/dev/ttyUSB0')
    parser.add_argument('--right-port', default='/dev/ttyUSB1')
    parser.add_argument('--left-can', default='can0')
    parser.add_argument('--right-can', default='can1')
    parser.add_argument('--rate', type=_rate, default=100.0, help='Target loop rate in Hz (1–200)')
    parser.add_argument('--no-gripper', action='store_true', help='Read/control only six joints per side')
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO)
    controller = None
    try:
        controller = DualPiperMate(args.left_port, args.right_port, args.left_can,
                                   args.right_can, not args.no_gripper)
        controller.connect()
        print(f'Left: {args.left_port} -> {args.left_can}; right: {args.right_port} -> {args.right_can}')
        print('No force feedback. Ctrl+C exits; it is not an emergency stop.')
        while True:
            start = time.monotonic()
            controller.step()
            time.sleep(max(0, 1 / args.rate - (time.monotonic() - start)))
    except KeyboardInterrupt:
        return 0
    except Exception:
        logger.exception('Dual teleoperation stopped')
        return 1
    finally:
        if controller is not None:
            controller.close()


if __name__ == '__main__':
    raise SystemExit(main())
