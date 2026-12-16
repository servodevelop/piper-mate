"""Expose two PiPER-Mate leaders as a single 14-axis LeRobot teleoperator."""
import logging
from functools import cached_property

from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot.utils.errors import DeviceAlreadyConnectedError, DeviceNotConnectedError

from .config_dual_pipermate import DualPiperMateConfig
from .config_starai_pipermate import PiperMateConfig
from .starai_pipermate import PiperMate

logger = logging.getLogger(__name__)


class DualPiperMate(Teleoperator):
    config_class = DualPiperMateConfig
    name = 'lerobot_teleoperator_pipermate_dual'

    def __init__(self, config: DualPiperMateConfig):
        super().__init__(config)
        self.config = config
        self.arms = {
            side: PiperMate(PiperMateConfig(port=port, baudrate=config.baudrate,
                                           id=f'{config.id}_{side}', calibration_dir=config.calibration_dir))
            for side, port in [('left', config.left_port), ('right', config.right_port)]
        }
        self._is_connected = False

    @cached_property
    def action_features(self):
        return {f'{side}_{key}': dtype for side, arm in self.arms.items()
                for key, dtype in arm.action_features.items()}

    @property
    def feedback_features(self):
        return {}

    @property
    def is_connected(self):
        return self._is_connected and all(arm.is_connected for arm in self.arms.values())

    @property
    def is_calibrated(self):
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
            self._is_connected = True
        except BaseException:
            self.disconnect()
            raise

    def get_action(self):
        if not self.is_connected:
            raise DeviceNotConnectedError(f'{self} is not connected')
        return {f'{side}_{key}': value for side, arm in self.arms.items()
                for key, value in arm.get_action().items()}

    def send_feedback(self, feedback):
        """No force feedback is applied to either leader."""
        if feedback:
            raise ValueError('Dual PiPER-Mate does not support feedback')

    def disconnect(self):
        self._is_connected = False
        for arm in self.arms.values():
            try:
                arm.disconnect()
            except Exception:
                logger.exception('Could not disconnect dual PiPER-Mate resource')
