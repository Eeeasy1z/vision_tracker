"""
二维云台控制 — MaixCAM 入口
============================

在 MaixVision IDE 中打开此文件运行。
支持 MaixCAM / MaixCAM2 / MaixCAM-Pro。

硬件连接:
    MaixCAM Pro              步进电机 Yaw(ID=1)    步进电机 Pitch(ID=2)
    A16(TX)  ─────────────── RX ────────────────── RX
    A17(RX)  ─────────────── TX ────────────────── TX
    GND      ─────────────── GND ───────────────── GND
    （电机需独立 12-24V 供电，两电机并联在同一总线上）

云台结构:
    Yaw 轴:  电机 ID=1, 减速比 10:1
    Pitch 轴: 电机 ID=2, 减速比 5:1
    运动控制采用多机同步方式，两轴同时启动。
"""

from maix import app, uart, pinmap, time, err, sys

from zdt_stepper import (
    StepperProtocol,
    StepperTimeoutError, StepperNakError,
)
from gimbal import Gimbal, GimbalConfig


# ── UART 引脚初始化（与 MaixPy 官方示例一致） ──
device_id = sys.device_id()
if device_id == "maixcam2":
    pin_function = {
        "A21": "UART4_TX",
        "A22": "UART4_RX",
    }
    device = "/dev/ttyS4"
else:
    pin_function = {
        "A16": "UART0_TX",
        "A17": "UART0_RX",
    }
    device = "/dev/ttyS0"

for pin, func in pin_function.items():
    err.check_raise(
        pinmap.set_pin_function(pin, func),
        f"Failed set pin {pin} function to {func}",
    )


def create_uart():
    """创建 UART 设备"""
    print(f"[init] UART: {device}, baud=115200")
    uart_dev = uart.UART(device, 115200)
    return uart_dev


def demo_gimbal_basic(gimbal: Gimbal):
    """云台基础功能演示——多机同步运动"""
    print("\n=== 云台演示 ===")

    # 使能两轴
    print("  使能电机...")
    gimbal.enable(True)
    time.sleep_ms(500)

    # 读取初始角度
    yaw0, pitch0 = gimbal.read_angles()
    print(f"  初始角度: Yaw={yaw0:.1f}°, Pitch={pitch0:.1f}°")

    # move_to: 云台转到 45°, 20°（两轴同步启动）
    print("  move_to(yaw=45, pitch=20)...")
    gimbal.move_to(yaw=45, pitch=20, wait=True)
    yaw1, pitch1 = gimbal.read_angles()
    print(f"  到达角度: Yaw={yaw1:.1f}°, Pitch={pitch1:.1f}°")

    time.sleep_ms(1000)

    # move_by: 相对运动，Yaw 增加 30°（单轴运动）
    print("  move_by(yaw=30)...")
    gimbal.move_by(yaw=30, wait=True)
    yaw2, _ = gimbal.read_angles()
    print(f"  Yaw 到达: {yaw2:.1f}°")

    time.sleep_ms(1000)

    # move_to: 回到原点（两轴同步）
    print("  move_to(yaw=0, pitch=0)...")
    gimbal.move_to(yaw=0, pitch=0, wait=True)
    yaw3, pitch3 = gimbal.read_angles()
    print(f"  回到原点: Yaw={yaw3:.1f}°, Pitch={pitch3:.1f}°")

    time.sleep_ms(500)

    # 读取状态
    status = gimbal.read_status()
    print(f"  状态: {status}")


def demo_gimbal_sweep(gimbal: Gimbal):
    """云台扫描演示——连续多点运动"""
    print("\n=== 扫描演示 ===")

    points = [
        (0, 0),
        (90, 30),
        (90, -30),
        (0, 0),
        (-90, 30),
        (-90, -30),
        (0, 0),
    ]

    for i, (y, p) in enumerate(points):
        print(f"  点 {i+1}: Yaw={y}°, Pitch={p}°")
        gimbal.move_to(yaw=y, pitch=p, wait=True)
        time.sleep_ms(300)

    print("  扫描完成")


def main():
    print("=" * 45)
    print("  二维云台控制")
    print(f"  设备: {device_id}")
    print(f"  UART: {device} (115200)")
    print(f"  Yaw:  ID=1, 减速比=10")
    print(f"  Pitch: ID=2, 减速比=5")
    print("=" * 45)

    uart_dev = create_uart()
    proto = StepperProtocol(uart_dev, timeout_s=0.5)

    config = GimbalConfig(
        yaw_addr=1,
        pitch_addr=2,
        yaw_ratio=10.0,
        pitch_ratio=5.0,
        default_velocity=500,
        default_acceleration=10,
        yaw_min=-180,
        yaw_max=180,
        pitch_min=-90,
        pitch_max=90,
    )
    gimbal = Gimbal(proto, config)

    try:
        demo_gimbal_basic(gimbal)
        time.sleep_ms(500)
        demo_gimbal_sweep(gimbal)
        print("\n=== 演示完成 ===")

    except StepperTimeoutError as e:
        print(f"\n[main] 通信超时: {e}")
        print("  请检查:")
        print("  1. 接线是否正确 (TX↔RX 交叉)")
        print("  2. 电机是否已上电")
        print("  3. 两电机地址是否分别为 1 和 2")
    except StepperNakError as e:
        print(f"\n[main] 电机返回错误: {e}")
    except KeyboardInterrupt:
        print("\n[main] 用户中断")
    except Exception as e:
        print(f"\n[main] 异常: {e}")
        import traceback
        traceback.print_exc()
    finally:
        try:
            gimbal.idle()
            print("[main] 去使能电机")
        except Exception:
            pass
        print("[main] 退出")


if __name__ == "__main__":
    main()
