"""
ZDT_X42S 步进电机控制 — MaixCAM 入口
======================================

在 MaixVision IDE 中打开此文件运行。
支持 MaixCAM / MaixCAM2 / MaixCAM-Pro。

硬件连接:
    MaixCAM         步进电机 TTL 串口
    TX (GPIO1)  ─── RX
    RX (GPIO2)  ─── TX
    GND         ─── GND
    （电机需独立 12-24V 供电）

首次使用:
    修改 ADDR 以匹配你的电机地址（默认 1）。
    如需更换 UART 引脚，修改下方 pin_function。
"""

from maix import app, uart, pinmap, time, err, sys

from zdt_stepper import (
    StepperMotor, StepperProtocol,
    Direction, RunMode, HomeMode, SysParam,
    StepperTimeoutError, StepperNakError,
)


# ── 配置 ──────────────────────────────────────
ADDR = 1          # 电机地址 (默认 1)
BAUDRATE = 115200 # 波特率
TIMEOUT_S = 0.5   # 响应超时秒数


# ── UART 引脚初始化 ──────────────────────────
# 参考 MaixPy 官方示例: examples/peripheral/uart/comm_uart.py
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
    print(f"[init] UART: {device}, baud={BAUDRATE}")
    uart_dev = uart.UART(device, BAUDRATE)
    return uart_dev


# ── 演示功能 ──────────────────────────────────

def demo_read_params(motor: StepperMotor):
    """读取系统参数"""
    print("\n=== 系统参数 ===")
    try:
        fw = motor.read_firmware_hw_version()
        print(f"  固件版本: {fw.get('fw_version_str', '?')}")
        print(f"  硬件系列: {fw.get('hw_series', '?')}  "
              f"型号: {fw.get('hw_type_str', '?')}")

        v = motor.bus_voltage
        print(f"  总线电压: {v:.2f} V")

        home_st = motor.home_status
        print(f"  编码器就绪: {home_st.get('encoder_ready', '?')}  "
              f"校准状态: {home_st.get('calibrated', '?')}")

        flags = motor.status_flags
        print(f"  使能状态: {flags.get('enabled', '?')}  "
              f"到位状态: {flags.get('position_reached', '?')}")

    except StepperTimeoutError as e:
        print(f"  [超时] {e}")
        print("  请检查: 接线(TX↔RX交叉)、电机上电、波特率、地址")
    except Exception as e:
        print(f"  [错误] {e}")


def demo_basic_motion(motor: StepperMotor):
    """基础运动演示: 使能 → 正转1圈 → 反转1圈"""
    print("\n=== 基础运动 ===")

    # 使能
    print("  使能电机 (锁轴)...")
    motor.enable(True)
    time.sleep_ms(200)

    # 正转 1 圈
    print("  正转 1 圈 (CW, 500RPM, 加速度5)...")
    motor.pos_control(Direction.CW, 500, 5, 3200, RunMode.RELATIVE_TO_CURRENT)
    time.sleep_ms(200)

    try:
        pos = motor.position
        print(f"  当前位置: {pos:.2f}°")
    except Exception as e:
        print(f"  读取位置失败: {e}")

    time.sleep_ms(2000)

    # 反转 1 圈
    print("  反转 1 圈 (CCW, 500RPM, 加速度5)...")
    motor.pos_control(Direction.CCW, 500, 5, 3200, RunMode.RELATIVE_TO_CURRENT)
    time.sleep_ms(200)

    try:
        pos = motor.position
        print(f"  当前位置: {pos:.2f}°")
    except Exception as e:
        print(f"  读取位置失败: {e}")

    time.sleep_ms(2000)


def demo_status_polling(motor: StepperMotor):
    """状态轮询"""
    print("\n=== 状态轮询 (3秒) ===")
    for i in range(6):
        try:
            pos = motor.position
            vel = motor.velocity
            flags = motor.status_flags
            print(
                f"  [{i}] pos={pos:7.2f}°  "
                f"vel={vel:6.1f}RPM  "
                f"en={flags.get('enabled', ''):1}  "
                f"ok={flags.get('position_reached', ''):1}"
            )
        except Exception as e:
            print(f"  [{i}] error: {e}")
        time.sleep_ms(500)


# ── 主入口 ────────────────────────────────────

def main():
    print("=" * 45)
    print("  ZDT_X42S 步进电机控制")
    print(f"  设备: {device_id}")
    print(f"  UART: {device} ({BAUDRATE})")
    print(f"  地址: {ADDR}")
    print("=" * 45)

    uart_dev = create_uart()
    proto = StepperProtocol(uart_dev, timeout_s=TIMEOUT_S)
    motor = StepperMotor(proto, addr=ADDR)

    try:
        demo_read_params(motor)
        demo_basic_motion(motor)
        demo_status_polling(motor)
        print("\n=== 演示完成 ===")

    except StepperTimeoutError as e:
        print(f"\n[main] 通信超时: {e}")
        print("  请检查:")
        print("  1. 接线是否正确 (TX↔RX 交叉)")
        print("  2. 电机是否已上电")
        print("  3. 波特率是否匹配 (默认 115200)")
        print("  4. 电机地址是否正确")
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
            motor.enable(False)
            print("[main] 去使能电机")
        except Exception:
            pass
        print("[main] 退出")


if __name__ == "__main__":
    main()
