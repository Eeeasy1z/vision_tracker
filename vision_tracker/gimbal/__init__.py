"""
云台控制层。

将底层 Stepper 脉冲级 API 封装为角度级 API，
提供单轴限位保护与双轴协调能力。
"""

from .types import GimbalState, LimitStrategy
from .types import (
    MOTOR_STEP_ANGLE,
    MOTOR_MICRO_STEPS,
    MOTOR_PULSES_PER_REV,
    GEAR_RATIO_YAW,
    GEAR_RATIO_PITCH,
    LIMIT_YAW_MIN,
    LIMIT_YAW_MAX,
    LIMIT_PITCH_MIN,
    LIMIT_PITCH_MAX,
    DEFAULT_SPEED_RPM,
    DEFAULT_ACCEL,
)
from .axis import GimbalAxis
from .gimbal import Gimbal

__all__ = [
    # 类型
    "GimbalState",
    "LimitStrategy",
    # 类
    "GimbalAxis",
    "Gimbal",
    # 硬件常量
    "MOTOR_STEP_ANGLE",
    "MOTOR_MICRO_STEPS",
    "MOTOR_PULSES_PER_REV",
    "GEAR_RATIO_YAW",
    "GEAR_RATIO_PITCH",
    "LIMIT_YAW_MIN",
    "LIMIT_YAW_MAX",
    "LIMIT_PITCH_MIN",
    "LIMIT_PITCH_MAX",
    "DEFAULT_SPEED_RPM",
    "DEFAULT_ACCEL",
]
