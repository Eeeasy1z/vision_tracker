"""
ZDT_X42S 步进电机 — 设备层
============================

对应 C 驱动 Emm_V5.c 的全部 API 函数，逐一同名映射为 Python 方法。

用法:
    from maix import uart, pinmap, err
    from zdt_stepper import StepperMotor, StepperProtocol, Direction

    err.check_raise(pinmap.set_pin_function("A16", "UART0_TX"))
    err.check_raise(pinmap.set_pin_function("A17", "UART0_RX"))
    uart_dev = uart.UART("/dev/ttyS0", 115200)

    proto = StepperProtocol(uart_dev)
    motor = StepperMotor(proto, addr=1)

    motor.enable(True)
    motor.pos_control(Direction.CW, 1000, 0, 3200, 0, 0)
"""

import struct
from typing import Optional, Union, Tuple

from .types import (
    Direction, RunMode, HomeMode, ChecksumMode, SysParam,
    MotorStatusFlag, HomeStatusFlag,
    PULSES_PER_REV, DEG_PER_PULSE, ADDR_BROADCAST,
)
from .protocol import StepperProtocol


class StepperMotor:
    """
    ZDT_X42S 步进电机单机操控类。

    所有方法名与 C 驱动 Emm_V5.c 中的函数一一对应。
    参数命名尽量保持与原 C 驱动一致，并补充 Python 风格的同义参数。

    Args:
        protocol: StepperProtocol 实例
        addr: 电机地址 (1~255), 默认 1
    """

    def __init__(self, protocol: StepperProtocol, addr: int = 1):
        if not 0 <= addr <= 255:
            raise ValueError(f"地址范围 0~255, 当前: {addr}")
        self._protocol = protocol
        self._addr = addr

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 属性
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    @property
    def addr(self) -> int:
        return self._addr

    @addr.setter
    def addr(self, new_addr: int):
        if not 0 <= new_addr <= 255:
            raise ValueError(f"地址范围 0~255, 当前: {new_addr}")
        self._addr = new_addr

    @property
    def protocol(self) -> StepperProtocol:
        return self._protocol

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 5.2  触发动作命令
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def trigger_encoder_calibration(self) -> bytes:
        """5.2.1 触发编码器校准 (06 45)

        闭环模式下触发编码器校准，电机将缓慢正转一圈后反转一圈。
        开环模式下返回 E2 错误。
        """
        return self._protocol.send_and_wait(self._addr, 0x06, b"\x45")

    def reset_motor(self) -> bytes:
        """5.2.2 重启电机 (08 97)"""
        return self._protocol.send_and_wait(self._addr, 0x08, b"\x97")

    def reset_cur_pos_to_zero(self) -> bytes:
        """5.2.3 将当前位置角度清零 (0A 6D)"""
        return self._protocol.send_and_wait(self._addr, 0x0A, b"\x6D")

    def reset_clog_protection(self) -> bytes:
        """5.2.4 解除堵转/过热/过流保护 (0E 52)"""
        return self._protocol.send_and_wait(self._addr, 0x0E, b"\x52")

    def restore_factory(self) -> bytes:
        """5.2.5 恢复出厂设置 (0F 5F)

        执行后需断电重新上电，再空载校准电机编码器。
        """
        return self._protocol.send_and_wait(self._addr, 0x0F, b"\x5F")

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 5.3  运动控制命令
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def enable(self, state: bool, sync: bool = False) -> bytes:
        """5.3.2 电机使能控制 (F3 AB)

        Args:
            state: True=使能(锁轴), False=不使能(松轴)
            sync:  True=缓存命令(用于多机同步)
        """
        data = bytes([0xAB, 0x01 if state else 0x00, 0x01 if sync else 0x00])
        return self._protocol.send_and_wait(self._addr, 0xF3, data)

    def vel_control(
        self,
        direction: Union[Direction, int],
        velocity: int,
        acceleration: int = 0,
        sync: bool = False,
    ) -> bytes:
        """5.3.7 速度模式控制 (F6)

        Args:
            direction:   Direction.CW(0) 或 Direction.CCW(1)
            velocity:    速度 0~3000 RPM
            acceleration: 加速度 0~255, 0=直接启动
            sync:         True=缓存命令(多机同步)
        """
        data = struct.pack(
            ">BHB?",
            0x01 if direction else 0x00,
            velocity,
            acceleration,
            sync,
        )
        return self._protocol.send_and_wait(self._addr, 0xF6, data)

    def pos_control(
        self,
        direction: Union[Direction, int],
        velocity: int,
        acceleration: int,
        pulses: int,
        mode: Union[RunMode, int] = RunMode.RELATIVE_TO_LAST_INPUT,
        sync: bool = False,
    ) -> bytes:
        """5.3.12 位置模式控制 (FD)

        默认 1.8° 步进电机 16 细分，3200 脉冲 = 1 圈 = 360°。

        Args:
            direction:   Direction.CW(0) 或 Direction.CCW(1)
            velocity:    速度 0~3000 RPM
            acceleration: 加速度 0~255, 0=直接启动
            pulses:      脉冲数 0~2^32-1
            mode:        RunMode: 0=相对上次, 1=绝对, 2=相对当前
            sync:        True=缓存命令(多机同步)
        """
        data = struct.pack(
            ">BHBIB?",
            0x01 if direction else 0x00,
            velocity,
            acceleration,
            pulses & 0xFFFFFFFF,
            mode,
            sync,
        )
        return self._protocol.send_and_wait(self._addr, 0xFD, data)

    def set_qpos_params(
        self,
        velocity: int,
        acceleration: int,
        mode: Union[RunMode, int] = RunMode.RELATIVE_TO_LAST_INPUT,
        sync: bool = False,
    ) -> bytes:
        """5.3.13 快速位置模式 — 设定参数 (F1)

        Args:
            velocity:    速度 0~3000 RPM
            acceleration: 加速度 0~255
            mode:        RunMode
            sync:        True=缓存命令
        """
        data = bytes([
            (velocity >> 8) & 0xFF, velocity & 0xFF,
            acceleration & 0xFF,
            mode & 0xFF,
            0x01 if sync else 0x00,
        ])
        return self._protocol.send_and_wait(self._addr, 0xF1, data)

    def qpos_control(self, pulses: int) -> bytes:
        """5.3.13 快速位置模式 — 发送脉冲数运动 (FC)

        pulses 为有符号 int32, 负数=反向。
        """
        data = struct.pack(">i", pulses)
        return self._protocol.send_and_wait(self._addr, 0xFC, data)

    def stop_now(self, sync: bool = False) -> bytes:
        """5.3.15 立即停止 (FE 98)"""
        data = bytes([0x98, 0x01 if sync else 0x00])
        return self._protocol.send_and_wait(self._addr, 0xFE, data)

    def sync_motion(self) -> bytes:
        """5.3.16 触发多机同步运动 (FF 66)

        必须用广播地址 0x00 发送，使所有缓存了命令的电机同步开始运动。
        """
        # 临时切换到广播地址发送
        orig_addr = self._addr
        self._addr = ADDR_BROADCAST
        result = self._protocol.send_and_wait(self._addr, 0xFF, b"\x66")
        self._addr = orig_addr
        return result

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 5.4  原点回零命令
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def origin_set_zero(self, save: bool = False) -> bytes:
        """5.4.1 设置单圈回零的零点位置 (93 88)

        Args:
            save: True=存储(掉电不丢失)
        """
        return self._protocol.send_and_wait(
            self._addr, 0x93, bytes([0x88, 0x01 if save else 0x00])
        )

    def origin_trigger_return(
        self,
        mode: Union[HomeMode, int] = HomeMode.NEAREST_SINGLE,
        sync: bool = False,
    ) -> bytes:
        """5.4.2 触发回零 (9A)

        Args:
            mode: HomeMode 回零模式
            sync: True=缓存命令
        """
        data = bytes([mode, 0x01 if sync else 0x00])
        return self._protocol.send_and_wait(self._addr, 0x9A, data)

    def origin_interrupt(self) -> bytes:
        """5.4.3 强制中断并退出回零 (9C 48)"""
        return self._protocol.send_and_wait(self._addr, 0x9C, b"\x48")

    def origin_read_params(self) -> dict:
        """5.4.5 读取回零参数 (22)

        返回包含所有回零参数的 dict。
        """
        raw = self._protocol.send_and_wait(self._addr, 0x22, b"")
        # raw = [o_mode, o_dir, o_vel_H, o_vel_L, o_tm_H3..L0,
        #        sl_vel_H, sl_vel_L, sl_ma_H, sl_ma_L,
        #        sl_ms_H, sl_ms_L, potF]
        if len(raw) < 12:
            return {"raw": raw.hex()}

        return {
            "home_mode": int(raw[0]),
            "home_dir": int(raw[1]),
            "home_velocity_rpm": int(raw[2]) << 8 | int(raw[3]),
            "home_timeout_ms": struct.unpack(">I", raw[4:8])[0],
            "collision_detect_vel_rpm": int(raw[8]) << 8 | int(raw[9]),
            "collision_detect_ma": int(raw[10]) << 8 | int(raw[11]),
            "collision_detect_ms": int(raw[12]) << 8 | int(raw[13]),
            "power_on_home_enable": bool(raw[14]),
        }

    def origin_modify_params(
        self,
        save: bool = False,
        home_mode: int = 0,
        home_dir: int = 0,
        home_velocity: int = 30,
        home_timeout_ms: int = 10000,
        collision_vel: int = 300,
        collision_ma: int = 800,
        collision_ms: int = 60,
        power_on_home: bool = False,
    ) -> bytes:
        """5.4.6 修改回零参数 (4C AE)

        参考默认值：
          模式=单圈就近, 方向=CW, 速度=30RPM,
          超时=10000ms, 碰撞检测转速=300RPM,
          检测电流=800mA, 检测时间=60ms, 不上电回零
        """
        data = struct.pack(
            ">BBBBHIHHHH?",
            0xAE,
            0x01 if save else 0x00,
            home_mode & 0xFF,
            home_dir & 0xFF,
            home_velocity & 0xFFFF,
            home_timeout_ms & 0xFFFFFFFF,
            collision_vel & 0xFFFF,
            collision_ma & 0xFFFF,
            collision_ms & 0xFFFF,
            power_on_home,
        )
        return self._protocol.send_and_wait(self._addr, 0x4C, data)

    def origin_read_sl_rp(self) -> int:
        """读取碰撞回零返回角度 (3F)

        Returns: 角度值 (单位 0.1°), 如 40 = 4.0°
        """
        raw = self._protocol.send_and_wait(self._addr, 0x3F, b"")
        if len(raw) >= 2:
            return int(raw[0]) << 8 | int(raw[1])
        return 0

    def origin_modify_sl_rp(
        self, save: bool = False, angle_01deg: int = 40
    ) -> bytes:
        """修改碰撞回零返回角度 (5C AC)

        Args:
            save: True=存储
            angle_01deg: 角度值, 单位 0.1°, 40 = 4.0°
        """
        data = struct.pack(">BBH", 0xAC, 0x01 if save else 0x00, angle_01deg & 0xFFFF)
        return self._protocol.send_and_wait(self._addr, 0x5C, data)

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 5.5  读取系统参数命令
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def read_sys_param(self, param: SysParam) -> bytes:
        """5.5.x 读取系统参数

        根据 SysParam 枚举决定功能码。

        Args:
            param: 系统参数类型

        Returns: 原始响应数据（不含地址、功能码、校验码）
        """
        code_map = {
            SysParam.VBUS: 0x24,
            SysParam.CBUS: 0x26,
            SysParam.CPHA: 0x27,
            SysParam.ENCO: 0x29,
            SysParam.CLKC: 0x30,
            SysParam.ENCL: 0x31,
            SysParam.CLKI: 0x32,
            SysParam.TPOS: 0x33,
            SysParam.SPOS: 0x34,
            SysParam.VEL:  0x35,
            SysParam.CPOS: 0x36,
            SysParam.PERR: 0x37,
            SysParam.VBAT: 0x38,
            SysParam.TEMP: 0x39,
            SysParam.FLAG: 0x3A,
            SysParam.OFLAG: 0x3B,
            SysParam.OAF:  0x3C,
            SysParam.PIN:  0x3D,
        }
        code = code_map.get(param)
        if code is None:
            raise ValueError(f"不支持的参数: {param}")
        return self._protocol.send_and_wait(self._addr, code, b"")

    def auto_return_timed(
        self, param: SysParam, time_ms: int = 0
    ) -> bytes:
        """5.5.1 定时返回信息命令 (11 18)

        Args:
            param:    要定时返回的系统参数
            time_ms:  定时时间(ms), 0=停止返回
        """
        info_code_map = {
            SysParam.VBUS: 0x24,
            SysParam.CBUS: 0x26,
            SysParam.CPHA: 0x27,
            SysParam.ENCO: 0x29,
            SysParam.CLKC: 0x30,
            SysParam.ENCL: 0x31,
            SysParam.CLKI: 0x32,
            SysParam.TPOS: 0x33,
            SysParam.SPOS: 0x34,
            SysParam.VEL:  0x35,
            SysParam.CPOS: 0x36,
            SysParam.PERR: 0x37,
            SysParam.VBAT: 0x38,
            SysParam.TEMP: 0x39,
            SysParam.FLAG: 0x3A,
            SysParam.OFLAG: 0x3B,
            SysParam.OAF:  0x3C,
            SysParam.PIN:  0x3D,
        }
        info_code = info_code_map.get(param)
        if info_code is None:
            raise ValueError(f"不支持的定时返回参数: {param}")
        data = struct.pack(">BBH", 0x18, info_code, time_ms & 0xFFFF)
        return self._protocol.send_and_wait(self._addr, 0x11, data)

    # ── 便捷属性: 常用系统参数 ──────────────────

    @property
    def position(self) -> float:
        """电机实时位置 (角度 °)"""
        raw = self.read_sys_param(SysParam.CPOS)
        return self._parse_position(raw)

    @property
    def velocity(self) -> float:
        """电机实时转速 (RPM)，负值=反转"""
        raw = self.read_sys_param(SysParam.VEL)
        return self._parse_velocity(raw)

    @property
    def status_flags(self) -> dict:
        """电机状态标志位"""
        raw = self.read_sys_param(SysParam.FLAG)
        if len(raw) >= 1:
            return MotorStatusFlag.decode(raw[0])
        return {}

    @property
    def home_status(self) -> dict:
        """回零状态标志位"""
        raw = self.read_sys_param(SysParam.OFLAG)
        if len(raw) >= 1:
            return HomeStatusFlag.decode(raw[0])
        return {}

    @property
    def target_position(self) -> float:
        """电机目标位置 (角度 °)"""
        raw = self.read_sys_param(SysParam.TPOS)
        return self._parse_position(raw)

    @property
    def position_error(self) -> float:
        """电机位置误差 (角度 °)"""
        raw = self.read_sys_param(SysParam.PERR)
        return self._parse_position(raw)

    @property
    def bus_voltage(self) -> float:
        """总线电压 (V)"""
        raw = self.read_sys_param(SysParam.VBUS)
        if len(raw) >= 2:
            return (int(raw[0]) << 8 | int(raw[1])) / 1000.0
        return 0.0

    # ── 解析辅助 ───────────────────────────────

    @staticmethod
    def _parse_position(raw: bytes) -> float:
        """Emm 固件: 4字节数值 + 符号位 → 角度"""
        if len(raw) >= 5:
            sign = raw[0]
            val = struct.unpack(">I", raw[1:5])[0]
            angle = val * 360.0 / 65536.0
            return -angle if sign else angle
        return 0.0

    @staticmethod
    def _parse_velocity(raw: bytes) -> float:
        """Emm 固件: 2字节数值 + 符号位 → RPM"""
        if len(raw) >= 3:
            sign = raw[0]
            val = int(raw[1]) << 8 | int(raw[2])
            return -val if sign else float(val)
        return 0.0

    # ── 5.5 补充: 便捷读取 ─────────────────────

    def read_firmware_hw_version(self) -> dict:
        """5.5.2 读取固件版本和硬件版本 (1F)"""
        raw = self._protocol.send_and_wait(self._addr, 0x1F, b"")
        if len(raw) >= 6:
            fw_ver = int(raw[0]) << 8 | int(raw[1])
            hw_raw = struct.unpack(">I", raw[2:6])[0]
            hw_series = (hw_raw >> 24) & 0xFF
            hw_type = (hw_raw >> 16) & 0xFF
            hw_ver = hw_raw & 0xFFFF
            return {
                "fw_version": fw_ver,
                "fw_version_str": f"V{fw_ver // 100}.{(fw_ver % 100) // 10}.{fw_ver % 10}",
                "hw_series": "Y" if hw_series else "X",
                "hw_type": hw_type,
                "hw_type_str": f"{[20,28,35,42,57,86][hw_type] if hw_type < 6 else '?'}mm",
                "hw_version": hw_ver,
            }
        return {}

    def read_phase_rl(self) -> dict:
        """5.5.3 读取相电阻和相电感 (20)"""
        raw = self._protocol.send_and_wait(self._addr, 0x20, b"")
        if len(raw) >= 4:
            r = int(raw[0]) << 8 | int(raw[1])   # mΩ
            l = int(raw[2]) << 8 | int(raw[3])   # µH
            return {"phase_resistance_mohm": r, "phase_inductance_uh": l}
        return {}

    def read_bus_voltage(self) -> float:
        """5.5.4 读取总线电压 (24), 返回值 (V)"""
        raw = self._protocol.send_and_wait(self._addr, 0x24, b"")
        if len(raw) >= 2:
            return (int(raw[0]) << 8 | int(raw[1])) / 1000.0
        return 0.0

    def read_bus_current(self) -> float:
        """5.5.5 读取总线电流 (26), 返回值 (A)"""
        raw = self._protocol.send_and_wait(self._addr, 0x26, b"")
        if len(raw) >= 2:
            return (int(raw[0]) << 8 | int(raw[1])) / 1000.0
        return 0.0

    def read_phase_current(self) -> float:
        """5.5.6 读取相电流 (27), 返回值 (A)"""
        raw = self._protocol.send_and_wait(self._addr, 0x27, b"")
        if len(raw) >= 2:
            return (int(raw[0]) << 8 | int(raw[1])) / 1000.0
        return 0.0

    def read_encoder_calibrated(self) -> int:
        """5.5.7 读取线性化校准后编码器值 (31), 返回 0~65535"""
        raw = self._protocol.send_and_wait(self._addr, 0x31, b"")
        if len(raw) >= 2:
            return int(raw[0]) << 8 | int(raw[1])
        return 0

    def read_input_pulses(self) -> int:
        """5.5.8 读取输入脉冲数 (32)"""
        raw = self._protocol.send_and_wait(self._addr, 0x32, b"")
        # raw = [sign, pulse_H3..L0]
        if len(raw) >= 5:
            sign = raw[0]
            val = struct.unpack(">I", raw[1:5])[0]
            return -val if sign else val
        return 0

    def read_battery_voltage(self) -> float:
        """5.5.18 读取电池电压 (38) — Y42, 返回值 (V)"""
        raw = self._protocol.send_and_wait(self._addr, 0x38, b"")
        if len(raw) >= 2:
            return (int(raw[0]) << 8 | int(raw[1])) / 1000.0
        return 0.0

    def read_temperature(self) -> float:
        """5.5.12 读取驱动温度 (39) — Y42, 返回值 (℃)"""
        raw = self._protocol.send_and_wait(self._addr, 0x39, b"")
        if len(raw) >= 2:
            sign = raw[0]
            temp = float(raw[1])
            return temp if sign else -temp
        return 0.0

    def read_status_combined(self) -> dict:
        """5.5.16 读取回零状态+电机状态标志 (3C) — Y42"""
        raw = self._protocol.send_and_wait(self._addr, 0x3C, b"")
        if len(raw) >= 2:
            return {
                "home_status": HomeStatusFlag.decode(raw[0]),
                "motor_status": MotorStatusFlag.decode(raw[1]),
            }
        return {}

    def read_pin_status(self) -> dict:
        """5.5.17 读取引脚 IO 电平状态 (3D) — Y42"""
        raw = self._protocol.send_and_wait(self._addr, 0x3D, b"")
        if len(raw) >= 1:
            v = raw[0]
            return {
                "en_pin": bool(v & 0x01),
                "stp_pin": bool(v & 0x04),
                "dir_pin": bool(v & 0x10),
                "dir_output_mode": bool(v & 0x20),
            }
        return {}

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 5.6  读写驱动参数命令
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def modify_motor_id(self, save: bool = False, new_id: int = 1) -> bytes:
        """5.6.1 修改电机 ID/地址 (AE 4B)"""
        data = struct.pack(">BBB", 0x4B, 0x01 if save else 0x00, new_id & 0xFF)
        return self._protocol.send_and_wait(self._addr, 0xAE, data)

    def modify_microstep(self, save: bool = False, step: int = 16) -> bytes:
        """5.6.2 修改细分值 (84 8A)

        Args:
            save: True=存储
            step: 细分值 1~255, 0=256细分, 默认16
        """
        data = struct.pack(">BBB", 0x8A, 0x01 if save else 0x00, step & 0xFF)
        return self._protocol.send_and_wait(self._addr, 0x84, data)

    def modify_pd_flag(self, flag: bool = False) -> bytes:
        """5.6.3 修改掉电标志 (50)"""
        return self._protocol.send_and_wait(
            self._addr, 0x50, bytes([0x01 if flag else 0x00])
        )

    def read_opt_param_sta(self) -> dict:
        """5.6.4 读取选项参数状态 (1A) — Y42"""
        raw = self._protocol.send_and_wait(self._addr, 0x1A, b"")
        if len(raw) >= 1:
            v = raw[0]
            return {
                "motor_type": "0.9°" if v & 0x01 else "1.8°",
                "firmware_type": "Emm" if v & 0x02 else "X",
                "ctrl_mode": "closed_loop" if v & 0x04 else "open_loop",
                "motor_dir": "CCW" if v & 0x10 else "CW",
                "lock_btn": bool(v & 0x20),
                "vel_10x_reduced": bool(v & 0x80),
            }
        return {}

    def modify_motor_type(
        self, save: bool = False, mottype: bool = False
    ) -> bytes:
        """5.6.5 修改电机类型 (D7 35)

        Args:
            save:    True=存储
            mottype: False=1.8°, True=0.9°
        """
        val = 25 if mottype else 50  # 25=0.9°, 50=1.8°
        data = struct.pack(">BBB", 0x35, 0x01 if save else 0x00, val)
        return self._protocol.send_and_wait(self._addr, 0xD7, data)

    def modify_firmware_type(
        self, save: bool = False, fwtype: int = 1
    ) -> bytes:
        """5.6.6 修改固件类型 (D5 69)

        Args:
            save:   True=存储
            fwtype: 0=X固件, 1=Emm固件(默认), 2=Emm狂暴
        """
        data = struct.pack(">BBB", 0x69, 0x01 if save else 0x00, fwtype & 0xFF)
        return self._protocol.send_and_wait(self._addr, 0xD5, data)

    def modify_ctrl_mode(
        self, save: bool = False, closed_loop: bool = True
    ) -> bytes:
        """5.6.7 修改开环/闭环控制模式 (46 69)

        Args:
            save:        True=存储
            closed_loop: True=闭环FOC(默认), False=开环
        """
        data = struct.pack(
            ">BBB", 0x69, 0x01 if save else 0x00, 0x01 if closed_loop else 0x00
        )
        return self._protocol.send_and_wait(self._addr, 0x46, data)

    def modify_motor_dir(
        self, save: bool = False, direction: Union[Direction, int] = Direction.CW
    ) -> bytes:
        """5.6.8 修改电机运动正方向 (D4 60)"""
        data = struct.pack(
            ">BBB", 0x60, 0x01 if save else 0x00, 0x01 if direction else 0x00
        )
        return self._protocol.send_and_wait(self._addr, 0xD4, data)

    def modify_lock_btn(self, save: bool = False, lock: bool = False) -> bytes:
        """5.6.9 修改锁定按键功能 (D0 B3) — Y42"""
        data = struct.pack(">BBB", 0xB3, 0x01 if save else 0x00, 0x01 if lock else 0x00)
        return self._protocol.send_and_wait(self._addr, 0xD0, data)

    def modify_s_vel(self, save: bool = False, enable: bool = False) -> bytes:
        """5.6.11 修改命令速度值是否缩小10倍输入 (4F 71)

        enable=True 时速度可精确到 0.1RPM。
        """
        data = struct.pack(
            ">BBB", 0x71, 0x01 if save else 0x00, 0x01 if enable else 0x00
        )
        return self._protocol.send_and_wait(self._addr, 0x4F, data)

    def modify_om_current(self, save: bool = False, ma: int = 1200) -> bytes:
        """5.6.12 修改开环模式工作电流 (44 33)"""
        data = struct.pack(">BBH", 0x33, 0x01 if save else 0x00, ma & 0xFFFF)
        return self._protocol.send_and_wait(self._addr, 0x44, data)

    def modify_foc_current(self, save: bool = False, ma: int = 3000) -> bytes:
        """5.6.13 修改闭环模式最大电流 (45 66)"""
        data = struct.pack(">BBH", 0x66, 0x01 if save else 0x00, ma & 0xFFFF)
        return self._protocol.send_and_wait(self._addr, 0x45, data)

    def read_pid_params(self) -> dict:
        """5.6.16 读取 PID 参数 (21)"""
        raw = self._protocol.send_and_wait(self._addr, 0x21, b"")
        if len(raw) >= 6:
            return {
                "kp": int(raw[0]) << 8 | int(raw[1]),
                "ki": int(raw[2]) << 8 | int(raw[3]),
                "kd": int(raw[4]) << 8 | int(raw[5]),
            }
        return {}

    def modify_pid_params(
        self, save: bool = False, kp: int = 18000, ki: int = 10, kd: int = 18000
    ) -> bytes:
        """5.6.17 修改 PID 参数 (4A C3)

        默认值 (X42S): Kp=18000, Ki=10, Kd=18000
        """
        data = struct.pack(">BBIII", 0xC3, 0x01 if save else 0x00, kp, ki, kd)
        return self._protocol.send_and_wait(self._addr, 0x4A, data)

    def read_dmx512_params(self) -> bytes:
        """读取 DMX512 协议参数 (49 78) — Y42"""
        return self._protocol.send_and_wait(self._addr, 0x49, b"\x78")

    def modify_dmx512_params(
        self,
        save: bool = False,
        total_channels: int = 192,
        channels_per_motor: int = 1,
        mode: int = 1,
        velocity: int = 1000,
        acceleration: int = 125,
        vel_step: int = 10,
        pos_step: int = 100,
    ) -> bytes:
        """5.6.x 修改 DMX512 协议参数 (D9 90) — Y42"""
        data = struct.pack(
            ">BBHBHHBHHHI",
            0x90,
            0x01 if save else 0x00,
            total_channels & 0xFFFF,
            channels_per_motor & 0xFF,
            mode & 0xFF,
            velocity & 0xFFFF,
            acceleration & 0xFFFF,
            vel_step & 0xFFFF,
            pos_step & 0xFFFFFFFF,
        )
        return self._protocol.send_and_wait(self._addr, 0xD9, data)

    def read_pos_window(self) -> int:
        """5.6.x 读取位置到达窗口 (41) — Y42

        Returns: 窗口值, 单位 0.1°, 默认 8=0.8°
        """
        raw = self._protocol.send_and_wait(self._addr, 0x41, b"")
        if len(raw) >= 2:
            return int(raw[0]) << 8 | int(raw[1])
        return 0

    def modify_pos_window(
        self, save: bool = False, window_01deg: int = 8
    ) -> bytes:
        """5.6.x 修改位置到达窗口 (D1 07) — Y42

        Args:
            save: True=存储
            window_01deg: 窗口值, 单位 0.1°, 默认 8=0.8°
        """
        data = struct.pack(">BBH", 0x07, 0x01 if save else 0x00, window_01deg & 0xFFFF)
        return self._protocol.send_and_wait(self._addr, 0xD1, data)

    def read_otocp(self) -> dict:
        """5.6.x 读取过热过流保护检测阈值 (13) — Y42"""
        raw = self._protocol.send_and_wait(self._addr, 0x13, b"")
        if len(raw) >= 6:
            return {
                "over_temp_threshold": int(raw[0]) << 8 | int(raw[1]),
                "over_current_threshold": int(raw[2]) << 8 | int(raw[3]),
                "detect_time_ms": int(raw[4]) << 8 | int(raw[5]),
            }
        return {}

    def modify_otocp(
        self,
        save: bool = False,
        otp: int = 100,
        ocp: int = 6600,
        time_ms: int = 1000,
    ) -> bytes:
        """5.6.x 修改过热过流保护检测阈值 (D3 56) — Y42"""
        data = struct.pack(">BBHHH", 0x56, 0x01 if save else 0x00, otp, ocp, time_ms)
        return self._protocol.send_and_wait(self._addr, 0xD3, data)

    def read_heart_protect(self) -> int:
        """5.6.x 读取心跳保护功能时间 (16) — Y42

        Returns: 心跳保护时间 (ms)
        """
        raw = self._protocol.send_and_wait(self._addr, 0x16, b"")
        if len(raw) >= 4:
            return struct.unpack(">I", raw[:4])[0]
        return 0

    def modify_heart_protect(self, save: bool = False, hp_ms: int = 0) -> bytes:
        """5.6.x 修改心跳保护功能时间 (68 38) — Y42"""
        data = struct.pack(">BBI", 0x38, 0x01 if save else 0x00, hp_ms)
        return self._protocol.send_and_wait(self._addr, 0x68, data)

    def read_integral_limit(self) -> int:
        """5.6.x 读取积分限幅/刚性系数 (23) — Y42

        Returns: 积分限幅值, 默认 65535
        """
        raw = self._protocol.send_and_wait(self._addr, 0x23, b"")
        if len(raw) >= 4:
            return struct.unpack(">I", raw[:4])[0]
        return 0

    def modify_integral_limit(
        self, save: bool = False, il: int = 65535
    ) -> bytes:
        """5.6.x 修改积分限幅/刚性系数 (4B 57) — Y42"""
        data = struct.pack(">BBI", 0x57, 0x01 if save else 0x00, il)
        return self._protocol.send_and_wait(self._addr, 0x4B, data)

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 5.7  上电自动运行命令
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def store_auto_run_params(
        self,
        clear: bool = False,
        direction: Union[Direction, int] = Direction.CW,
        velocity: int = 600,
        acceleration: int = 100,
        en_pin_control: bool = True,
    ) -> bytes:
        """5.7.2 存储一组速度参数，上电自动运行 (F7 1C)

        Args:
            clear:          True=清除已存储参数, False=存储当前参数
            direction:      方向
            velocity:       速度 0~3000 RPM
            acceleration:   加速度 0~255
            en_pin_control: True=使能 En 引脚控制启停
        """
        flag = 0x00 if clear else 0x01
        data = bytes([
            0x1C,
            flag,
            0x01 if direction else 0x00,
            (velocity >> 8) & 0xFF,
            velocity & 0xFF,
            acceleration & 0xFF,
            0x01 if en_pin_control else 0x00,
        ])
        return self._protocol.send_and_wait(self._addr, 0xF7, data)

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 5.8  读取所有驱动参数命令
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def read_system_state(self) -> dict:
        """5.8.2 读取系统状态参数 (43 7A)

        Emm 固件返回 31 字节，包含 9 个参数。
        """
        raw = self._protocol.send_and_wait(self._addr, 0x43, b"\x7A")
        if len(raw) < 27:
            return {"raw": raw.hex()}

        return {
            "bus_voltage_mv": int(raw[2]) << 8 | int(raw[3]),
            "phase_current_ma": int(raw[4]) << 8 | int(raw[5]),
            "encoder_calibrated": int(raw[6]) << 8 | int(raw[7]),
            "target_pos_sign": bool(raw[8]),
            "target_position_deg": struct.unpack(">I", raw[9:13])[0]
                * 360.0 / 65536.0 * (-1 if raw[8] else 1),
            "velocity_sign": bool(raw[13]),
            "velocity_rpm": (int(raw[14]) << 8 | int(raw[15]))
                * (-1 if raw[13] else 1),
            "pos_sign": bool(raw[16]),
            "position_deg": struct.unpack(">I", raw[17:21])[0]
                * 360.0 / 65536.0 * (-1 if raw[16] else 1),
            "pos_error_sign": bool(raw[21]),
            "pos_error_deg": struct.unpack(">I", raw[22:26])[0]
                * 360.0 / 65536.0 * (-1 if raw[21] else 1),
            "home_status": HomeStatusFlag.decode(raw[26] if len(raw) > 26 else 0),
            "motor_status": MotorStatusFlag.decode(raw[27] if len(raw) > 27 else 0),
        }

    def read_motor_config(self) -> dict:
        """5.8.5 读取驱动配置参数 (42 6C)

        Emm 固件返回 33 字节，包含 21 个参数。
        """
        raw = self._protocol.send_and_wait(self._addr, 0x42, b"\x6C")
        if len(raw) < 30:
            return {"raw": raw.hex()}

        baud_map = {
            0: 9600, 1: 19200, 2: 25000, 3: 38400,
            4: 57600, 5: 115200, 6: 256000, 7: 512000, 8: 921600,
        }

        return {
            "motor_type": "0.9°" if raw[2] == 0x19 else "1.8°",
            "pulse_port_mode": raw[3],
            "comm_port_mode": raw[4],
            "en_pin_level": raw[5],
            "dir_pin_level": raw[6],
            "microstep": raw[7],
            "microstep_interp": bool(raw[8]),
            "auto_screen_off": bool(raw[9]),
            "open_loop_ma": int(raw[10]) << 8 | int(raw[11]),
            "closed_loop_ma": int(raw[12]) << 8 | int(raw[13]),
            "closed_loop_max_mv": (int(raw[14]) << 8 | int(raw[15])) * 4,
            "baudrate": baud_map.get(raw[16], raw[16]),
            "can_rate": raw[17],
            "motor_id": raw[18],
            "checksum_mode": raw[19],
            "response_mode": raw[20],
            "stall_protect": raw[21],
            "stall_detect_vel_rpm": int(raw[22]) << 8 | int(raw[23]),
            "stall_detect_ma": int(raw[24]) << 8 | int(raw[25]),
            "stall_detect_ms": int(raw[26]) << 8 | int(raw[27]),
            "pos_window": int(raw[28]) << 8 | int(raw[29]),
        }

    def modify_drive_config(
        self,
        save: bool = False,
        motor_type: int = 0x32,
        pulse_port_mode: int = 2,
        comm_port_mode: int = 2,
        en_pin_level: int = 2,
        dir_pin_level: int = 0,
        microstep: int = 16,
        microstep_interp: bool = True,
        open_loop_ma: int = 1200,
        closed_loop_ma: int = 3200,
        closed_loop_max_mv_x4: int = 4000,
        baudrate_idx: int = 5,
        can_rate_idx: int = 7,
        checksum_mode: int = 0,
        response_mode: int = 1,
        stall_protect_mode: int = 1,
        stall_vel: int = 8,
        stall_ma: int = 3000,
        stall_ms: int = 2000,
        pos_window: int = 1,
    ) -> bytes:
        """5.8.6 修改驱动配置参数 (48 D1)

        参数众多，请谨慎使用。建议先 read_motor_config() 查看当前值。
        """
        data = bytes([
            0xD1,
            0x01 if save else 0x00,
            motor_type & 0xFF,
            pulse_port_mode & 0xFF,
            comm_port_mode & 0xFF,
            en_pin_level & 0xFF,
            dir_pin_level & 0xFF,
            microstep & 0xFF,
            0x01 if microstep_interp else 0x00,
            0x00,  # reserved
            (open_loop_ma >> 8) & 0xFF, open_loop_ma & 0xFF,
            (closed_loop_ma >> 8) & 0xFF, closed_loop_ma & 0xFF,
            (closed_loop_max_mv_x4 >> 8) & 0xFF, closed_loop_max_mv_x4 & 0xFF,
            baudrate_idx & 0xFF,
            can_rate_idx & 0xFF,
            0x00,  # reserved
            checksum_mode & 0xFF,
            response_mode & 0xFF,
            stall_protect_mode & 0xFF,
            (stall_vel >> 8) & 0xFF, stall_vel & 0xFF,
            (stall_ma >> 8) & 0xFF, stall_ma & 0xFF,
            (stall_ms >> 8) & 0xFF, stall_ms & 0xFF,
            (pos_window >> 8) & 0xFF, pos_window & 0xFF,
        ])
        return self._protocol.send_and_wait(self._addr, 0x48, data)

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 多电机命令 (Multi-Motor Command List)
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    @staticmethod
    def build_multi_motor_cmd(
        motor_commands: list,
        checksum_mode: ChecksumMode = ChecksumMode.FIXED_6B,
    ) -> bytes:
        """构建多电机命令 (AA)

        Args:
            motor_commands: 每个元素为 bytes (单条电机命令, 不含外层校验码)
            checksum_mode:  校验方式

        Returns: 完整的多电机命令帧
        """
        all_data = b"".join(motor_commands)
        total_len = len(all_data) + 5  # 00 + AA + len(2B) + data + checksum
        cmd = struct.pack(">BBH", ADDR_BROADCAST, 0xAA, total_len) + all_data

        # 计算总校验码
        if checksum_mode == ChecksumMode.FIXED_6B:
            cmd += bytes([0x6B])
        elif checksum_mode == ChecksumMode.XOR:
            crc = 0
            for b in cmd:
                crc ^= b
            cmd += bytes([crc])
        elif checksum_mode == ChecksumMode.CRC8:
            from .protocol import _crc8
            cmd += bytes([_crc8(cmd)])
        else:
            cmd += bytes([0x6B])

        return cmd

    def send_multi_motor_cmd(self, cmd: bytes) -> bytes:
        """发送多电机命令并等待地址 1 电机回复

        Args:
            cmd: build_multi_motor_cmd() 生成的命令帧
        """
        return self._protocol.send_and_wait(
            self._addr, 0xAA, cmd[3:-1],  # 去掉 00 AA len checksum
            check_ack=False,
        )


class MultiMotorCommandBuilder:
    """
    多电机命令构建器。

    用法:
        builder = MultiMotorCommandBuilder()
        builder.add_pos_control(1, 0, 1000, 0, 3200, 0, 0)
        builder.add_pos_control(2, 1, 400, 0, 3200, 0, 0)
        cmd_bytes = builder.build(ChecksumMode.FIXED_6B)
    """

    def __init__(self):
        self._commands: list = []

    def clear(self):
        self._commands.clear()

    def add_command(self, cmd_bytes: bytes):
        """添加一条原始命令字节到多电机列表"""
        self._commands.append(cmd_bytes)

    def add_enable(self, addr: int, state: bool, snf: bool = False):
        """添加使能命令到多电机列表"""
        data = bytes([addr, 0xF3, 0xAB, 0x01 if state else 0x00, 0x01 if snf else 0x00, 0x6B])
        self._commands.append(data)

    def add_vel_control(
        self, addr: int, direction: int, velocity: int, acc: int, snf: bool = False
    ):
        data = struct.pack(">BBBHBB", addr, 0xF6, direction, velocity, acc, 0x01 if snf else 0x00)
        data += bytes([0x6B])
        self._commands.append(data)

    def add_pos_control(
        self, addr: int, direction: int, velocity: int, acc: int,
        pulses: int, mode: int, snf: bool = False,
    ):
        data = struct.pack(
            ">BBBHBIBB", addr, 0xFD, direction, velocity, acc,
            pulses & 0xFFFFFFFF, mode, 0x01 if snf else 0x00,
        )
        data += bytes([0x6B])
        self._commands.append(data)

    def add_set_qpos_params(
        self, addr: int, velocity: int, acc: int, mode: int, snf: bool = False,
    ):
        data = struct.pack(">BBHBBB", addr, 0xF1, velocity, acc, mode, 0x01 if snf else 0x00)
        data += bytes([0x6B])
        self._commands.append(data)

    def add_qpos_control(self, addr: int, pulses: int):
        data = struct.pack(">BBi", addr, 0xFC, pulses)
        data += bytes([0x6B])
        self._commands.append(data)

    def add_stop_now(self, addr: int, snf: bool = False):
        data = bytes([addr, 0xFE, 0x98, 0x01 if snf else 0x00, 0x6B])
        self._commands.append(data)

    def add_origin_set_zero(self, addr: int, save: bool = False):
        data = bytes([addr, 0x93, 0x88, 0x01 if save else 0x00, 0x6B])
        self._commands.append(data)

    def add_origin_trigger_return(self, addr: int, mode: int, snf: bool = False):
        data = bytes([addr, 0x9A, mode & 0xFF, 0x01 if snf else 0x00, 0x6B])
        self._commands.append(data)

    def add_origin_interrupt(self, addr: int):
        data = bytes([addr, 0x9C, 0x48, 0x6B])
        self._commands.append(data)

    def add_sync_motion(self, addr: int):
        data = bytes([addr, 0xFF, 0x66, 0x6B])
        self._commands.append(data)

    def build(self, checksum_mode: ChecksumMode = ChecksumMode.FIXED_6B) -> bytes:
        """构建完整多电机命令帧"""
        all_data = b"".join(self._commands)
        total_len = len(all_data) + 5
        cmd = struct.pack(">BBH", ADDR_BROADCAST, 0xAA, total_len) + all_data

        if checksum_mode == ChecksumMode.FIXED_6B:
            cmd += bytes([0x6B])
        elif checksum_mode == ChecksumMode.XOR:
            crc = 0
            for b in cmd:
                crc ^= b
            cmd += bytes([crc])
        elif checksum_mode == ChecksumMode.CRC8:
            from .protocol import _crc8
            cmd += bytes([_crc8(cmd)])
        else:
            cmd += bytes([0x6B])

        return cmd

    def __len__(self) -> int:
        return len(self._commands)
