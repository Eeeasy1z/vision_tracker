"""
A4 UV 纸圆心视觉追踪器 — 包初始化

导出核心类 VisionTracker、配置类 TrackerConfig 和 ServoConfig。
"""

from .tracking import VisionTracker
from .config import TrackerConfig, ServoConfig

__all__ = ["VisionTracker", "TrackerConfig", "ServoConfig"]
