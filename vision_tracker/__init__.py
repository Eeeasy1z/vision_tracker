"""
A4 UV 纸圆心视觉追踪器 — 包初始化

导出:
  - VisionTracker    视觉追踪核心
  - TrackerConfig    配置参数
  - GimbalTracker    云台 PID 追踪控制器
  - Gimbal           二维云台控制器
  - GimbalAxis       云台单轴
  - SerialBus        串口总线
  - Stepper          步进电机驱动
"""

from tracker import VisionTracker
from config import TrackerConfig
from gimbal_tracker import GimbalTracker
from gimbal import Gimbal, GimbalAxis
from drivers import SerialBus, Stepper

__all__ = [
    "VisionTracker",
    "TrackerConfig",
    "GimbalTracker",
    "Gimbal",
    "GimbalAxis",
    "SerialBus",
    "Stepper",
]
