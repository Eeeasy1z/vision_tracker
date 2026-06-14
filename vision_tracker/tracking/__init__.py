"""
视觉追踪 — 包初始化
====================

核心视觉流水线：YOLO 检测 → 透视校正 → 圆心定位。
"""

from .tracker import VisionTracker

__all__ = ["VisionTracker"]
