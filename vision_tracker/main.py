"""
A4 UV 纸圆心视觉追踪 — 入口文件
====================================

MaixVision IDE 用法:
    用 MaixVision 打开此文件 → 点击运行。
    首次运行前需先通过 SCP 上传辅助模块到设备。

本地调试:
    python vision_tracker/main.py

文件结构:
    config.py         ← 配置参数
    tracker.py        ← VisionTracker 核心类
    main.py           ← 入口（本文件）

部署到 MaixCAM:
    1. scp config.py tracker.py root@10.243.30.1:/maixapp/vision_tracker/
    2. MaixVision 打开 main.py → 运行
"""

import sys
import os

# ------------------------------------------------------------
# 路径自适应：兼容以下场景
#   A) 本地直接运行: __file__ = vision_tracker/main.py
#      → 加入 vision_tracker/ 到 sys.path
#   B) MaixVision推送: __file__ = /tmp/maixpy_run/main.py
#      → 检查 /maixapp/vision_tracker/ 是否有辅助文件
# ------------------------------------------------------------
_script_dir = os.path.dirname(os.path.abspath(__file__))
_fallback_dir = "/maixapp/vision_tracker"

for _p in [_script_dir, _fallback_dir]:
    if _p not in sys.path and os.path.isdir(_p):
        # 确认该目录下有 tracker.py 才添加
        if os.path.isfile(os.path.join(_p, "tracker.py")):
            sys.path.insert(0, _p)
            break

# ------------------------------------------------------------
# 导入核心类（确保路径就绪后）
# ------------------------------------------------------------
from maix import display, app, time
from tracker import VisionTracker


def main():
    disp = display.Display()
    tracker = VisionTracker()
    res = tracker.get_resolution()
    print(f"[main] 摄像头分辨率: {res[0]}x{res[1]}")
    print("[main] 开始追踪，按 Ctrl+C 退出")

    _fps_timer = time.ticks_ms()
    _frame_count = 0

    while not app.need_exit():
        result = tracker.process(debug=True)
        disp.show(result["img"])

        _frame_count += 1
        _now = time.ticks_ms()
        if _now - _fps_timer >= 1000:
            print(f"[main] FPS: {_frame_count}")
            _frame_count = 0
            _fps_timer = _now

        if result["updated"]:
            err = result["err"]
            # 取消注释查看每帧误差
            # print(f"err: {err[0]:6.1f}, {err[1]:6.1f}")


if __name__ == "__main__":
    main()
