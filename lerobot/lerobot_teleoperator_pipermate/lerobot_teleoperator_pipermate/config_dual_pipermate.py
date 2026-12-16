"""UART settings for two PiPER-Mate leaders, without force feedback."""
import os
from dataclasses import dataclass

from lerobot.teleoperators.config import TeleoperatorConfig


@TeleoperatorConfig.register_subclass('lerobot_teleoperator_pipermate_dual')
@dataclass
class DualPiperMateConfig(TeleoperatorConfig):
    left_port: str = '/dev/ttyUSB0'
    right_port: str = '/dev/ttyUSB1'
    baudrate: int = 1000000

    def __post_init__(self):
        if not self.left_port.strip() or not self.right_port.strip():
            raise ValueError('UART ports must not be empty')
        if os.path.realpath(self.left_port) == os.path.realpath(self.right_port):
            raise ValueError('Left and right leaders need different UART ports')
        if self.baudrate <= 0:
            raise ValueError('baudrate must be positive')
