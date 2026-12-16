"""Two independent Piper CAN followers exposed as one LeRobot robot."""
import math
from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig
from lerobot.robots.config import RobotConfig


@RobotConfig.register_subclass('lerobot_robot_piper_dual')
@dataclass
class DualPiperConfig(RobotConfig):
    left_can_name: str = 'can0'
    right_can_name: str = 'can1'
    enable_timeout_s: float = 10.0
    cameras: dict[str, CameraConfig] = field(default_factory=dict)

    def __post_init__(self):
        super().__post_init__()
        if not self.left_can_name.strip() or not self.right_can_name.strip():
            raise ValueError('CAN interfaces must not be empty')
        if self.left_can_name == self.right_can_name:
            raise ValueError('Left and right followers need different CAN interfaces')
        if not math.isfinite(self.enable_timeout_s) or self.enable_timeout_s <= 0:
            raise ValueError('enable_timeout_s must be finite and positive')
