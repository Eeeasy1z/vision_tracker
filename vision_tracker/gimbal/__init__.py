"""
二维云台控制
=============

基于两个 ZDT_X42S 步进电机（Yaw=地址1, Pitch=地址2）构建二维云台。
运动控制采用多机同步方式，保证两轴同时启动。
"""

from .config import GimbalConfig
from .gimbal import Gimbal

__all__ = [
    "GimbalConfig",
    "Gimbal",
]
