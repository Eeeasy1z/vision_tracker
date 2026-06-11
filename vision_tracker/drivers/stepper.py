"""
ZDT_X42S 第二代闭环步进电机驱动

固件: Emm（V2.0.0 以上）
通信方式: TTL 串口
命令格式:
  电机地址(1B) | 功能码(1B) | 命令数据(nB) | 校验码(1B)

本驱动仅下发命令，不接收/解析应答。
校验码出厂默认使用固定字节 0x6B。
"""

from struct import pack
from typing import Optional

from .serial_bus import SerialBus


class Stepper:
    """ZDT_X42S 步进电机控制类（Emm 固件）。"""

    # 默认校验码（固定字节）
    CHECKSUM = 0x6B

    # ── 功能码 ──
    CMD_ENABLE = 0xF3           # 电机使能控制
    CMD_POSITION_MODE = 0xFD    # 位置模式控制（Emm）
    CMD_SPEED_MODE = 0xF6       # 速度模式控制（Emm）
    CMD_QUICK_SET_PARAM = 0xF1  # 快速位置模式 - 设定参数
    CMD_QUICK_MOVE = 0xFC       # 快速位置模式 - 发送脉冲运动
    CMD_STOP = 0xFE             # 立即停止
    CMD_MULTI = 0xAA            # 多电机命令
    CMD_SYNC = 0xFF             # 触发多机同步运动
    CMD_HOME = 0x9A             # 触发回零
    CMD_SET_ZERO = 0x0A         # 将当前位置角度清零
    CMD_SET_HOME_POS = 0x93     # 设置单圈回零的零点位置

    # ── 辅助码 ──
    AUX_ENABLE = 0xAB           # 使能控制辅助码
    AUX_STOP = 0x98             # 立即停止辅助码
    AUX_SYNC = 0x66             # 多机同步辅助码
    AUX_SET_ZERO = 0x6D         # 清零辅助码
    AUX_SET_HOME = 0x88         # 设置零点辅助码

    # ── 运动模式 ──
    MODE_RELATIVE_PREV = 0x00   # 相对上一输入目标位置
    MODE_ABSOLUTE = 0x01        # 相对坐标零点绝对位置
    MODE_RELATIVE_CURRENT = 0x02  # 相对当前实时位置

    # ── 方向 ──
    DIR_CW = 0x00               # 顺时针
    DIR_CCW = 0x01              # 逆时针

    # ── 同步标志 ──
    SYNC_NOW = 0x00             # 立即执行
    SYNC_BUFFER = 0x01          # 缓存（等待同步命令）

    def __init__(self, addr: int = 1, bus: Optional[SerialBus] = None):
        """
        初始化步进电机。

        Args:
            addr: 电机地址（1~255），出厂默认 0x01
            bus: 串口总线实例。为 None 时自动获取单例。
        """
        if not (1 <= addr <= 255):
            raise ValueError(f"电机地址必须为 1~255，当前值: {addr}")
        self._addr = addr
        self._bus = bus or SerialBus()

    # ──────────────────────────────────────────
    # 内部方法
    # ──────────────────────────────────────────

    def _build_cmd(self, code: int, data: bytes) -> bytes:
        """
        构造完整命令（固定校验码 0x6B）。

        Args:
            code: 功能码
            data: 功能码之后的参数字节

        Returns:
            完整命令字节序列（含校验码）
        """
        return bytes([self._addr, code]) + data + bytes([self.CHECKSUM])

    def _build_cmd_broadcast(self, code: int, data: bytes) -> bytes:
        """
        构造广播命令（地址 0x00）。

        Args:
            code: 功能码
            data: 功能码之后的参数字节

        Returns:
            完整命令字节序列（含校验码）
        """
        return bytes([0x00, code]) + data + bytes([self.CHECKSUM])

    def _send(self, code: int, data: bytes):
        """构造并发送命令。"""
        cmd = self._build_cmd(code, data)
        self._bus.send(cmd)

    # ──────────────────────────────────────────
    # 电机使能
    # ──────────────────────────────────────────

    def enable(self, on: bool = True):
        """
        电机使能/失能控制。

        Args:
            on: True=使能锁轴，False=失能松轴
        """
        data = bytes([self.AUX_ENABLE, 0x01 if on else 0x00, self.SYNC_NOW])
        self._send(self.CMD_ENABLE, data)

    def disable(self):
        """失能电机（松轴）。"""
        self.enable(False)

    # ──────────────────────────────────────────
    # 位置模式控制（Emm 固件）
    # ──────────────────────────────────────────

    def move_to(
        self,
        pulses: int,
        speed_rpm: int = 500,
        accel: int = 10,
        mode: int = MODE_RELATIVE_PREV,
    ):
        """
        位置模式控制。

        Args:
            pulses: 脉冲数。
                    1.8°步进电机、16细分时，3200 脉冲 = 1 圈 = 360°
                    正值=CW，负值=CCW（内部自动处理方向）
            speed_rpm: 速度（RPM），范围 0~3000
            accel: 加速度档位（0~255），0=无加减速，值越大加速越快
            mode: 运动模式
                MODE_RELATIVE_PREV(0): 相对上一输入目标位置
                MODE_ABSOLUTE(1): 相对坐标零点绝对位置
                MODE_RELATIVE_CURRENT(2): 相对当前实时位置
        """
        # 根据脉冲数正负确定方向
        if pulses >= 0:
            direction = self.DIR_CW
            abs_pulses = pulses
        else:
            direction = self.DIR_CCW
            abs_pulses = -pulses

        speed_rpm = max(0, min(3000, speed_rpm))
        accel = max(0, min(255, accel))

        data = pack(
            ">B H B I B B",
            direction,
            speed_rpm,
            accel,
            abs_pulses,
            mode,
            self.SYNC_NOW,
        )
        self._send(self.CMD_POSITION_MODE, data)

    def move_relative(self, pulses: int, speed_rpm: int = 500, accel: int = 10):
        """
        相对当前实时位置运动。

        Args:
            pulses: 脉冲数（正值=CW，负值=CCW）
            speed_rpm: 速度（RPM）
            accel: 加速度档位
        """
        self.move_to(pulses, speed_rpm, accel, self.MODE_RELATIVE_CURRENT)

    def move_absolute(self, pulses: int, speed_rpm: int = 500, accel: int = 10):
        """
        绝对位置运动（相对坐标零点）。

        Args:
            pulses: 目标绝对位置脉冲数
            speed_rpm: 速度（RPM）
            accel: 加速度档位
        """
        self.move_to(pulses, speed_rpm, accel, self.MODE_ABSOLUTE)

    # ──────────────────────────────────────────
    # 快速位置模式（设定参数后只需发脉冲数）
    # ──────────────────────────────────────────

    def quick_set_param(
        self,
        speed_rpm: int = 500,
        accel: int = 10,
        mode: int = MODE_RELATIVE_CURRENT,
    ):
        """
        快速位置模式 - 设定运动参数（只需调用一次）。

        设定后可使用 quick_move() 只发送脉冲数进行运动，减少指令字节数。

        Args:
            speed_rpm: 速度（RPM）
            accel: 加速度档位
            mode: 运动模式
        """
        speed_rpm = max(0, min(3000, speed_rpm))
        accel = max(0, min(255, accel))

        data = pack(
            ">H B B B",
            speed_rpm,
            accel,
            mode,
            self.SYNC_NOW,
        )
        self._send(self.CMD_QUICK_SET_PARAM, data)

    def quick_move(self, pulses: int):
        """
        快速位置模式 - 发送脉冲数进行运动。

        必须先调用 quick_set_param() 设定参数。

        Args:
            pulses: 有符号脉冲数（正值=CW，负值=CCW）
        """
        data = pack(">i", pulses)
        self._send(self.CMD_QUICK_MOVE, data)

    # ──────────────────────────────────────────
    # 速度模式控制（Emm 固件）
    # ──────────────────────────────────────────

    def move_speed(
        self,
        direction: int,
        speed_rpm: int = 500,
        accel: int = 10,
    ):
        """
        速度模式控制 - 持续旋转。

        Args:
            direction: DIR_CW(0)=顺时针，DIR_CCW(1)=逆时针
            speed_rpm: 速度（RPM），范围 0~3000
            accel: 加速度档位（0~255）
        """
        speed_rpm = max(0, min(3000, speed_rpm))
        accel = max(0, min(255, accel))

        data = pack(
            ">B H B B",
            direction,
            speed_rpm,
            accel,
            self.SYNC_NOW,
        )
        self._send(self.CMD_SPEED_MODE, data)

    # ──────────────────────────────────────────
    # 停止
    # ──────────────────────────────────────────

    def stop(self):
        """立即停止电机。"""
        data = bytes([self.AUX_STOP, self.SYNC_NOW])
        self._send(self.CMD_STOP, data)

    # ──────────────────────────────────────────
    # 回零 & 零点设置
    # ──────────────────────────────────────────

    def set_zero(self):
        """将当前位置角度清零（不存储）。"""
        data = bytes([self.AUX_SET_ZERO])
        self._send(self.CMD_SET_ZERO, data)

    def set_home_position(self, save: bool = True):
        """
        将当前位置设置为单圈回零的零点位置。

        Args:
            save: True=存储到掉电不丢失，False=仅当前生效
        """
        data = bytes([self.AUX_SET_HOME, 0x01 if save else 0x00])
        self._send(self.CMD_SET_HOME_POS, data)

    def go_home(self, mode: int = 0):
        """
        触发回零。

        Args:
            mode: 回零模式
              0: 单圈就近回零
              1: 单圈方向回零（正方向）
              2: 单圈方向回零（反方向）
              3: 多圈回零（超过一圈则按设定方向回零）
              4: 多圈回零（将多圈值一并回归坐标零点）
              5: 多圈回零（以当前位置为零点）
        """
        data = bytes([mode, self.SYNC_NOW])
        self._send(self.CMD_HOME, data)
