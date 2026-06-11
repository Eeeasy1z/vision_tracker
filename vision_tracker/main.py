"""
A4 UV 纸圆心视觉追踪 — 入口文件
====================================

运行模式:
    detect  — 纯视觉检测（默认模式，仅显示追踪结果）
    track   — 检测 + 云台追踪（需连接步进电机云台）

MaixVision IDE 用法:
    用 MaixVision 打开此文件 → 点击运行。
    首次运行前需先通过 SCP 上传辅助模块到设备。

本地调试:
    python vision_tracker/main.py              # 纯检测模式
    python vision_tracker/main.py track        # 云台追踪模式

文件结构:
    config.py         ← 配置参数
    tracker.py        ← VisionTracker 核心类（视觉流水线）
    gimbal_tracker.py ← GimbalTracker（PID + 云台控制）
    drivers/          ← 步进电机驱动层
    gimbal/           ← 云台控制抽象层
    main.py           ← 入口（本文件）

部署到 MaixCAM:
    1. scp -r vision_tracker/* root@10.243.30.1:/maixapp/vision_tracker/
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

# 模式选择
_MODES = ("detect", "track")


def run_detect():
    """纯视觉检测模式（默认）。"""
    disp = display.Display()
    tracker = VisionTracker()
    res = tracker.get_resolution()
    print(f"[main] 摄像头分辨率: {res[0]}x{res[1]}")
    print("[main] 检测模式 — 按 Ctrl+C 退出\n")

    while not app.need_exit():
        result = tracker.process(debug=True)
        disp.show(result["img"])

        if result["updated"]:
            err = result["err"]
            # 取消注释查看每帧误差
            # print(f"err: {err[0]:6.1f}, {err[1]:6.1f}")


def run_track():
    """视觉追踪 + 云台锁定模式。"""
    from gimbal import Gimbal
    from gimbal_tracker import GimbalTracker
    from config import TrackerConfig

    cfg = TrackerConfig()

    # ── 初始化云台并归零 ──
    print("[main] 初始化云台...")
    gimbal = Gimbal(
        yaw_addr=cfg.GIMBAL_YAW_ADDR,
        pitch_addr=cfg.GIMBAL_PITCH_ADDR,
    )
    print("[main] 云台归零中...")
    gimbal.home_all(timeout_ms=cfg.GIMBAL_HOME_TIMEOUT_MS)
    print("[main] ✅ 云台归零完成\n")

    # ── 初始化视觉追踪器 ──
    disp = display.Display()
    tracker = VisionTracker()
    gimbal_tracker = GimbalTracker(gimbal, cfg)
    res = tracker.get_resolution()
    print(f"[main] 摄像头分辨率: {res[0]}x{res[1]}")
    print("[main] 追踪模式 — 按 Ctrl+C 退出\n")
    time.sleep_ms(500)

    try:
        while not app.need_exit():
            result = tracker.process(debug=True)
            disp.show(result["img"])

            if result["updated"]:
                err = result["err"]
                gimbal_tracker.update(err[0], err[1])
                # 取消注释查看每帧追踪数据
                # print(f"err: {err[0]:6.1f}, {err[1]:6.1f}")
            else:
                # 目标丢失时重置 PID
                gimbal_tracker.reset()
    finally:
        print("\n[main] 停止云台")
        gimbal.stop_all()
        time.sleep_ms(100)
        gimbal.enable_all(False)
        print("[main] 云台已安全关闭")


def main():
    mode = "detect"

    if len(sys.argv) > 1:
        mode = sys.argv[1]

    if mode not in _MODES:
        print(f"用法: python {sys.argv[0]} [模式]")
        print(f"  模式可选: {' | '.join(_MODES)}")
        print(f"     detect  — 纯视觉检测（默认）")
        print(f"     track   — 检测 + 云台追踪")
        return

    print(f"[main] 模式: {mode}\n")

    if mode == "track":
        run_track()
    else:
        run_detect()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n[main] 用户中断")
    except Exception as e:
        print(f"\n[main] 错误: {e}")
        import traceback
        traceback.print_exc()
    finally:
        app.exit()
