# ZDT_X42S 步进电机 Python 驱动

基于张大头 ZDT_X42S 第二代闭环步进电机 TTL 串口通讯协议，移植自厂家 C 驱动 (`Emm_V5.c/h` + STM32 HAL 库)。

## 适用硬件

- **电机**: ZDT_X42S / Y42 第二代闭环步进电机
- **固件**: Emm 固件 V2.0.0+
- **通讯**: TTL 串口 (UART), 默认 115200-8N1
- **主控**: MaixCAM / MaixCAM2 / MaixCAM-Pro

## 工程结构

```
stepper_control/
├── main.py                 ← MaixVision 入口 (运行此文件)
├── zdt_stepper/            ← 驱动包
│   ├── __init__.py         ← 包导出
│   ├── types.py            ← 枚举与类型定义
│   ├── exceptions.py       ← 自定义异常
│   ├── protocol.py         ← 串口协议层 (组包/校验/收发)
│   └── stepper.py          ← 设备层 (StepperMotor API)
├── tests/
│   └── test_stepper.py     ← 单元测试 (mock 模拟)
└── README.md
```

## 快速开始

### 1. 硬件连接

| MaixCAM | 步进电机 |
|---------|----------|
| TX (GPIO1) | RX |
| RX (GPIO2) | TX |
| GND | GND |

### 2. MaixCAM 部署

1. 将整个 `stepper_control/` 文件夹复制到 MaixCAM
2. 用 MaixVision IDE 打开 `main.py`
3. 修改 `ADDR` 为你的电机地址 (默认 1)
4. 点击运行

## API 概览

```python
from maix import uart, pinmap, err
from zdt_stepper import StepperMotor, StepperProtocol, Direction, RunMode

err.check_raise(pinmap.set_pin_function("A16", "UART0_TX"))
err.check_raise(pinmap.set_pin_function("A17", "UART0_RX"))
uart_dev = uart.UART("/dev/ttyS0", 115200)

proto = StepperProtocol(uart_dev)
motor = StepperMotor(proto, addr=1)

# 使能/去使能
motor.enable(True)

# 位置模式: CW方向, 1000RPM, 加速度5, 3200脉冲(1圈), 相对模式
motor.pos_control(Direction.CW, 1000, 5, 3200, RunMode.RELATIVE_TO_CURRENT)

# 速度模式: CCW方向, 500RPM, 加速度10
motor.vel_control(Direction.CCW, 500, 10)

# 读取系统参数
pos = motor.position        # 实时位置 (°)
vel = motor.velocity        # 实时转速 (RPM)
flags = motor.status_flags  # 状态标志
voltage = motor.bus_voltage # 总线电压 (V)

# 快速停止
motor.stop_now()
```

## C 驱动接口对照

C 函数 `Emm_V5_*` 全部映射为 `StepperMotor.*` 同名方法：

| C 函数 | Python 方法 |
|--------|-------------|
| `Emm_V5_Trig_Encoder_Cal` | `trigger_encoder_calibration()` |
| `Emm_V5_Reset_Motor` | `reset_motor()` |
| `Emm_V5_Reset_CurPos_To_Zero` | `reset_cur_pos_to_zero()` |
| `Emm_V5_Reset_Clog_Pro` | `reset_clog_protection()` |
| `Emm_V5_Restore_Motor` | `restore_factory()` |
| `Emm_V5_En_Control` | `enable(state, sync)` |
| `Emm_V5_Vel_Control` | `vel_control(dir, vel, acc, sync)` |
| `Emm_V5_Pos_Control` | `pos_control(dir, vel, acc, pulses, mode, sync)` |
| `Emm_V5_Set_QPos_Params` | `set_qpos_params(vel, acc, mode, sync)` |
| `Emm_V5_QPos_Control` | `qpos_control(pulses)` |
| `Emm_V5_Stop_Now` | `stop_now(sync)` |
| `Emm_V5_Synchronous_motion` | `sync_motion()` |
| `Emm_V5_Origin_Set_O` | `origin_set_zero(save)` |
| `Emm_V5_Origin_Trigger_Return` | `origin_trigger_return(mode, sync)` |
| `Emm_V5_Origin_Interrupt` | `origin_interrupt()` |
| `Emm_V5_Origin_Read_Params` | `origin_read_params()` |
| `Emm_V5_Origin_Modify_Params` | `origin_modify_params(...)` |
| `X_V2_Origin_Read_SL_RP` | `origin_read_sl_rp()` |
| `X_V2_Origin_Modify_SL_RP` | `origin_modify_sl_rp(save, angle)` |
| `Emm_V5_Auto_Return_Sys_Params_Timed` | `auto_return_timed(param, time_ms)` |
| `Emm_V5_Read_Sys_Params` | `read_sys_param(param)` |
| `Emm_V5_Modify_Motor_ID` | `modify_motor_id(save, id)` |
| `Emm_V5_Modify_MicroStep` | `modify_microstep(save, step)` |
| `Emm_V5_Modify_Ctrl_Mode` | `modify_ctrl_mode(save, closed_loop)` |
| `Emm_V5_Read_PID_Params` | `read_pid_params()` |
| `Emm_V5_Modify_PID_Params` | `modify_pid_params(save, kp, ki, kd)` |
| `Emm_V5_Read_System_State_Params` | `read_system_state()` |
| `Emm_V5_Read_Motor_Conf_Params` | `read_motor_config()` |
| `Emm_V5_Multi_Motor_Cmd` | `StepperMotor.build_multi_motor_cmd()` |
| `Emm_V5_MMCL_*` | `MultiMotorCommandBuilder.add_*()` |
| `Emm_V5_Modify_Drive_Config` | `modify_drive_config(...)` |

以及基于协议文档新增的便捷接口: `read_firmware_hw_version()`, `read_bus_voltage()`, `read_phase_current()`, `read_encoder_calibrated()` 等。

## 许可证

本驱动根据厂家公开的通讯协议和示例代码移植，仅供学习研究使用。
