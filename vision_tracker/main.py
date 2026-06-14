"""
A4 UV 纸圆心视觉追踪 + 云台伺服 — 入口
=========================================

MaixVision IDE:
    用 MaixVision 打开此文件 → 点击运行。
    首次运行前需先通过 SCP 上传辅助模块到设备。

部署:
    scp -r vision_tracker/ root@10.243.30.1:/maixapp/
    MaixVision 打开 /maixapp/vision_tracker/main.py → 运行

文件结构:
    config.py              ← 视觉参数
    tracking/              ← VisionTracker 核心
    zdt_stepper/           ← 步进电机驱动（移植）
    gimbal/                ← 云台控制（移植）
    servoing/              ← 视觉伺服 P 控制器
    main.py                ← 入口（本文件）
"""

import sys
import os

_script_dir = os.path.dirname(os.path.abspath(__file__))
_fallback_dir = "/maixapp/vision_tracker"

for _p in [_script_dir, _fallback_dir]:
    if _p not in sys.path and os.path.isdir(_p):
        if os.path.isfile(os.path.join(_p, "tracking", "tracker.py")):
            sys.path.insert(0, _p)
            break

from maix import display, app, uart, pinmap, time, err, sys as maix_sys

from tracking import VisionTracker
from config import TrackerConfig
from servoing import VisualServo
from config import ServoConfig
from zdt_stepper import StepperProtocol, StepperTimeoutError, StepperNakError
from gimbal import Gimbal, GimbalConfig


# ── 配置 ──────────────────────────────────────
# UART
if maix_sys.device_id() == "maixcam2":
    _pin_func = {"A21": "UART4_TX", "A22": "UART4_RX"}
    _device = "/dev/ttyS4"
else:
    _pin_func = {"A16": "UART0_TX", "A17": "UART0_RX"}
    _device = "/dev/ttyS0"

# 云台结构
GIMBAL_CFG = GimbalConfig(
    yaw_addr=1, pitch_addr=2,
    yaw_ratio=10, pitch_ratio=5,
    default_velocity=500,
    default_acceleration=5,
    yaw_min=-360, yaw_max=360,
    pitch_min=-360, pitch_max=360,
)

# 追踪器参数
TRACKER_CFG = TrackerConfig()

# P 控制器（运行时可按需修改——修改 servoing/config.py 即可）
SERVO_CFG = ServoConfig()


def main():
    # ── 初始化硬件 ──
    for pin, func in _pin_func.items():
        err.check_raise(
            pinmap.set_pin_function(pin, func),
            f"Failed set pin {pin} function to {func}",
        )
    uart_dev = uart.UART(_device, 115200)

    # ── 初始化各模块 ──
    disp = display.Display()
    tracker = VisionTracker(TRACKER_CFG)
    res = tracker.get_resolution()
    print(f"[main] 摄像头分辨率: {res[0]}x{res[1]}")

    proto = StepperProtocol(uart_dev, timeout_s=0.5)
    gimbal = Gimbal(proto, GIMBAL_CFG)
    servo = VisualServo(gimbal, SERVO_CFG)

    # 使能云台
    print("[main] 使能云台...")
    gimbal.enable(True)

    print("[main] 开始视觉追踪伺服，按 Ctrl+C 退出")
    print(f"[main]  P控制: kp_yaw={SERVO_CFG.kp_yaw}, "
          f"kp_pitch={SERVO_CFG.kp_pitch}, "
          f"max_speed={SERVO_CFG.max_speed}, "
          f"dead_zone={SERVO_CFG.dead_zone_px}px")

    try:
        _fps_timer = time.ticks_ms()
        _frame_count = 0

        while not app.need_exit():
            # 1. 视觉处理
            result = tracker.process(debug=True)

            # 2. P 伺服控制
            if result["updated"]:
                servo.update(result["err"])

            # 3. 显示
            disp.show(result["img"])

            # 4. FPS
            _frame_count += 1
            _now = time.ticks_ms()
            if _now - _fps_timer >= 1000:
                if TRACKER_CFG.show_fps:
                    print(f"[main] FPS: {_frame_count}")
                _frame_count = 0
                _fps_timer = _now
    finally:
        # 确保任何退出路径都停止电机，防止失控
        print("[main] 停止电机...")
        try:
            servo.stop()
        except Exception:
            pass
        try:
            gimbal.idle()
        except Exception:
            pass
        print("[main] 退出")


if __name__ == "__main__":
    try:
        main()
    except StepperTimeoutError as e:
        print(f"\n[main] 通信超时: {e}")
        print("  请检查: 接线(TX↔RX交叉)、电机上电、地址是否正确")
    except StepperNakError as e:
        print(f"\n[main] 电机返回错误: {e}")
    except KeyboardInterrupt:
        print("\n[main] 用户中断")
    except Exception as e:
        print(f"\n[main] 异常: {e}")
        import traceback
        traceback.print_exc()
