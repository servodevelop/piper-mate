"""Compose two Piper followers, retaining the single-arm position mapping."""
import logging
import math
from functools import cached_property

from lerobot.cameras import make_cameras_from_configs
from lerobot.robots.robot import Robot
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from .config_dual_piper import DualPiperConfig
from .config_piper import PiperConfig
from .piper import Piper

logger = logging.getLogger(__name__)


class DualPiper(Robot):
    config_class = DualPiperConfig
    name = 'lerobot_robot_piper_dual'

    def __init__(self, config: DualPiperConfig):
        super().__init__(config)
        self.config = config
        self.arms = {
            side: Piper(PiperConfig(can_name=can_name, enable_timeout_s=config.enable_timeout_s,
                                   id=f'{config.id}_{side}', calibration_dir=config.calibration_dir))
            for side, can_name in [('left', config.left_can_name), ('right', config.right_can_name)]
        }
        self.cameras = make_cameras_from_configs(config.cameras)
        if set(self.cameras) & set(self.action_features):
            raise ValueError('Camera names must not collide with motor features')
        self._is_connected = False

    @cached_property
    def action_features(self):
        return {f'{side}_{key}': dtype for side, arm in self.arms.items()
                for key, dtype in arm.action_features.items()}

    @cached_property
    def observation_features(self):
        cameras = {key: (cfg.height, cfg.width, 3) for key, cfg in self.config.cameras.items()}
        return {**self.action_features, **cameras}

    @property
    def is_connected(self):
        return (self._is_connected and all(arm.is_connected for arm in self.arms.values())
                and all(cam.is_connected for cam in self.cameras.values()))

    @property
    def is_calibrated(self):
        # Existing adapters do not measure or persist calibration.
        return all(arm.is_calibrated for arm in self.arms.values())

    def calibrate(self):
        for arm in self.arms.values():
            arm.calibrate()

    def configure(self):
        for arm in self.arms.values():
            arm.configure()

    def connect(self, calibrate=True):
        if self._is_connected:
            raise DeviceAlreadyConnectedError(f'{self} already connected')
        try:
            for arm in self.arms.values():
                arm.connect(calibrate=calibrate)
            for cam in self.cameras.values():
                cam.connect()
            self._is_connected = True
        except BaseException:
            self.disconnect()
            raise

    def get_observation(self):
        if not self.is_connected:
            raise DeviceNotConnectedError(f'{self} is not connected')
        observation = {f'{side}_{key}': value for side, arm in self.arms.items()
                       for key, value in arm.get_observation().items()}
        observation.update({key: cam.async_read() for key, cam in self.cameras.items()})
        return observation

    def send_action(self, action):
        if not self.is_connected:
            raise DeviceNotConnectedError(f'{self} is not connected')
        # Validate BOTH sides before either transport write, including missing keys.
        values = {key: float(action[key]) for key in self.action_features}
        if not all(math.isfinite(value) for value in values.values()):
            raise ValueError('Dual Piper action must contain finite positions')
        for arm in self.arms.values():
            arm.check_connection()
        applied = {}
        for side, arm in self.arms.items():
            result = arm.send_action({key: values[f'{side}_{key}'] for key in arm.action_features})
            applied.update({f'{side}_{key}': value for key, value in result.items()})
        return applied

    def disconnect(self):
        self._is_connected = False
        # Partial connect and one cleanup failure must not strand another resource.
        for device in [*self.cameras.values(), *self.arms.values()]:
            try:
                device.disconnect()
            except Exception:
                logger.exception('Could not disconnect dual Piper resource')
