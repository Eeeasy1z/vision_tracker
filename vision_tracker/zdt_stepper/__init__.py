"""
ZDT_X42S 步进电机 Python 驱动
===============================

基于张大头 ZDT_X42S 第二代闭环步进电机 TTL 串口通讯协议。
移植自厂家 C 驱动 (Emm_V5.c/h) + STM32 HAL 库。

适用固件: Emm 固件 V2.0.0+
适用平台: MaixCAM / MaixCAM2 / MaixCAM-Pro (MaixPy v4)
"""

from .types import (
    Direction, RunMode, HomeMode, ChecksumMode, SysParam, ReturnCode,
    MotorStatusFlag, HomeStatusFlag,
    PULSES_PER_REV, DEG_PER_PULSE, ADDR_BROADCAST,
    CHECKSUM_DEFAULT, DEFAULT_BAUDRATE, DEFAULT_TIMEOUT,
    VEL_MIN_RPM, VEL_MAX_RPM, ACC_MIN, ACC_MAX,
)
from .protocol import StepperProtocol
from .stepper import StepperMotor, MultiMotorCommandBuilder
from .exceptions import (
    StepperError, StepperTimeoutError, StepperNakError,
    StepperChecksumError, StepperProtocolError,
)

__all__ = [
    "Direction", "RunMode", "HomeMode", "ChecksumMode", "SysParam", "ReturnCode",
    "MotorStatusFlag", "HomeStatusFlag",
    "PULSES_PER_REV", "DEG_PER_PULSE", "ADDR_BROADCAST",
    "CHECKSUM_DEFAULT", "DEFAULT_BAUDRATE", "DEFAULT_TIMEOUT",
    "VEL_MIN_RPM", "VEL_MAX_RPM", "ACC_MIN", "ACC_MAX",
    "StepperProtocol",
    "StepperMotor", "MultiMotorCommandBuilder",
    "StepperError", "StepperTimeoutError", "StepperNakError",
    "StepperChecksumError", "StepperProtocolError",
]
