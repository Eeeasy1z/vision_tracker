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


def demo_speed_test(gimbal: Gimbal):
    """速度模式测试——验证 set_speed 能否正常控制两轴

    流程（全程请观察电机运动是否与描述一致）:
      1. 两轴同时 CW 慢速
      2. 两轴同时加速
      3. 两轴同时反转
      4. 单轴运动（另一轴停止）
      5. 停止
    """
    print("\n" + "=" * 50)
    print("  速度模式测试")
    print("  请全程观察电机运动是否与描述一致")
    print("=" * 50)

    # ── 0. 使能 ──
    print("\n[step 0] 使能两轴...")
    gimbal.enable(True)
    time.sleep_ms(500)

    # ── 1. 两轴同时 CW 慢速 ──
    print("\n[step 1] 两轴同时 CW 慢速 (Yaw=200, Pitch=100)...")
    print("  预期: 两轴同时顺时针转动，Yaw 比 Pitch 快")
    gimbal.set_speed(yaw_velocity=200, pitch_velocity=100)
    time.sleep_ms(3000)  # 转 3 秒

    # ── 2. 两轴同时加速 ──
    print("\n[step 2] 两轴同时加速 (Yaw=800, Pitch=400)...")
    print("  预期: 两轴同时提速")
    gimbal.set_speed(yaw_velocity=800, pitch_velocity=400)
    time.sleep_ms(2000)

    # ── 3. 两轴同时反转 ──
    print("\n[step 3] 两轴同时反转 (Yaw=-500, Pitch=-200)...")
    print("  预期: 两轴同时反向转动")
    gimbal.set_speed(yaw_velocity=-500, pitch_velocity=-200)
    time.sleep_ms(3000)

    # ── 4. 一轴停一轴转 ──
    print("\n[step 4] Yaw 停止，Pitch 继续 CW 慢速...")
    print("  预期: Yaw 停，Pitch 独自正转")
    gimbal.set_speed(yaw_velocity=0, pitch_velocity=200)
    time.sleep_ms(2000)

    # ── 5. 单轴运动 ──
    print("\n[step 5] 仅 Yaw 快速 CW (Pitch=0)...")
    print("  预期: 仅 Yaw 快速正转")
    gimbal.set_speed(yaw_velocity=600, pitch_velocity=0)
    time.sleep_ms(2000)

    # ── 6. 全部停止 ──
    print("\n[step 6] 全部停止...")
    print("  预期: 两轴同时停止")
    gimbal.set_speed(yaw_velocity=0, pitch_velocity=0)
    time.sleep_ms(500)

    # ── 7. 读取最终状态 ──
    yaw, pitch = gimbal.read_angles()
    print(f"\n[step 7] 最终角度: Yaw={yaw:.1f}°, Pitch={pitch:.1f}°")
    status = gimbal.read_status()
    print(f"  电机状态: Yaw(en={status['yaw']['enabled']}, "
          f"ok={status['yaw']['position_reached']}), "
          f"Pitch(en={status['pitch']['enabled']}, "
          f"ok={status['pitch']['position_reached']})")

    print("\n" + "=" * 50)
    print("  速度模式测试完成")
    print("  如果各步骤电机运动与预期一致，说明 set_speed 工作正常")
    print("=" * 50)


def main():
    print("=" * 45)
    print("  二维云台 — 速度模式测试")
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
        yaw_min=-360,
        yaw_max=360,
        pitch_min=-360,
        pitch_max=360,
    )
    gimbal = Gimbal(proto, config)

    try:
        demo_speed_test(gimbal)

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
            gimbal.idle()
            print("[main] 去使能电机")
        except Exception:
            pass
        print("[main] 退出")


if __name__ == "__main__":
    main()
