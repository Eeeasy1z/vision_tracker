"""
ZDT_X42S 步进电机 — 串口协议层
================================

对应 C 驱动中 HAL_UART_Transmit_DMA 的收发逻辑 + 协议组包拆包。

职责:
  - 命令组包 (build_command)
  - 校验码计算 (checksum_6b / checksum_xor / checksum_crc8)
  - 串口收发 (send / send_and_wait)
  - 响应解析 (verify_response / check_ack)

直接对接 maix.uart.UART，不依赖 pyserial。
接收采用轮询 + 超时机制。
"""

import time
from typing import Optional

from .types import (
    ChecksumMode, CHECKSUM_DEFAULT, DEFAULT_TIMEOUT, ADDR_BROADCAST,
)
from .exceptions import (
    StepperTimeoutError, StepperNakError,
    StepperChecksumError, StepperProtocolError,
)

# ──────────────────────────────────────────────
# CRC-8 查找表 (多项式 0x31, 来自协议文档附录)
# ──────────────────────────────────────────────
_CRC8_TABLE = [
    0x00, 0x5E, 0xBC, 0xE2, 0x61, 0x3F, 0xDD, 0x83,
    0xC2, 0x9C, 0x7E, 0x20, 0xA3, 0xFD, 0x1F, 0x41,
    0x9D, 0xC3, 0x21, 0x7F, 0xFC, 0xA2, 0x40, 0x1E,
    0x5F, 0x01, 0xE3, 0xBD, 0x3E, 0x60, 0x82, 0xDC,
    0x23, 0x7D, 0x9F, 0xC1, 0x42, 0x1C, 0xFE, 0xA0,
    0xE1, 0xBF, 0x5D, 0x03, 0x80, 0xDE, 0x3C, 0x62,
    0xBE, 0xE0, 0x02, 0x5C, 0xDF, 0x81, 0x63, 0x3D,
    0x7C, 0x22, 0xC0, 0x9E, 0x1D, 0x43, 0xA1, 0xFF,
    0x46, 0x18, 0xFA, 0xA4, 0x27, 0x79, 0x9B, 0xC5,
    0x84, 0xDA, 0x38, 0x66, 0xE5, 0xBB, 0x59, 0x07,
    0xDB, 0x85, 0x67, 0x39, 0xBA, 0xE4, 0x06, 0x58,
    0x19, 0x47, 0xA5, 0xFB, 0x78, 0x26, 0xC4, 0x9A,
    0x65, 0x3B, 0xD9, 0x87, 0x04, 0x5A, 0xB8, 0xE6,
    0xA7, 0xF9, 0x1B, 0x45, 0xC6, 0x98, 0x7A, 0x24,
    0xF8, 0xA6, 0x44, 0x1A, 0x99, 0xC7, 0x25, 0x7B,
    0x3A, 0x64, 0x86, 0xD8, 0x5B, 0x05, 0xE7, 0xB9,
    0x8C, 0xD2, 0x30, 0x6E, 0xED, 0xB3, 0x51, 0x0F,
    0x4E, 0x10, 0xF2, 0xAC, 0x2F, 0x71, 0x93, 0xCD,
    0x11, 0x4F, 0xAD, 0xF3, 0x70, 0x2E, 0xCC, 0x92,
    0xD3, 0x8D, 0x6F, 0x31, 0xB2, 0xEC, 0x0E, 0x50,
    0xAF, 0xF1, 0x13, 0x4D, 0xCE, 0x90, 0x72, 0x2C,
    0x6D, 0x33, 0xD1, 0x8F, 0x0C, 0x52, 0xB0, 0xEE,
    0x32, 0x6C, 0x8E, 0xD0, 0x53, 0x0D, 0xEF, 0xB1,
    0xF0, 0xAE, 0x4C, 0x12, 0x91, 0xCF, 0x2D, 0x73,
    0xCA, 0x94, 0x76, 0x28, 0xAB, 0xF5, 0x17, 0x49,
    0x08, 0x56, 0xB4, 0xEA, 0x69, 0x37, 0xD5, 0x8B,
    0x57, 0x09, 0xEB, 0xB5, 0x36, 0x68, 0x8A, 0xD4,
    0x95, 0xCB, 0x29, 0x77, 0xF4, 0xAA, 0x48, 0x16,
    0xE9, 0xB7, 0x55, 0x0B, 0x88, 0xD6, 0x34, 0x6A,
    0x2B, 0x75, 0x97, 0xC9, 0x4A, 0x14, 0xF6, 0xA8,
    0x74, 0x2A, 0xC8, 0x96, 0x15, 0x4B, 0xA9, 0xF7,
    0xB6, 0xE8, 0x0A, 0x54, 0xD7, 0x89, 0x6B, 0x35,
]


def _crc8(data: bytes) -> int:
    """计算 CRC-8 校验码"""
    crc = data[0]
    for b in data[1:]:
        crc = _CRC8_TABLE[crc ^ b]
    return crc


# ──────────────────────────────────────────────
# 协议层主类
# ──────────────────────────────────────────────

class StepperProtocol:
    """
    ZDT_X42S 串口协议层。

    **直接对接 maix.uart.UART**，不依赖任何 PC 串口库。
    接收采用轮询 + time.time() 超时，无需 set_timeout。

    用法:
        from maix import uart, pinmap, err
        err.check_raise(pinmap.set_pin_function("A16", "UART0_TX"))
        err.check_raise(pinmap.set_pin_function("A17", "UART0_RX"))
        uart_dev = uart.UART("/dev/ttyS0", 115200)
        proto = StepperProtocol(uart_dev)
    """

    def __init__(
        self,
        uart_dev,
        checksum_mode: ChecksumMode = ChecksumMode.FIXED_6B,
        timeout_s: float = DEFAULT_TIMEOUT,
    ):
        """
        Args:
            uart_dev:      maix.uart.UART 设备实例
            checksum_mode: 校验方式，默认固定 0x6B
            timeout_s:     响应超时秒数
        """
        self._uart = uart_dev
        self._checksum_mode = ChecksumMode(checksum_mode)
        self._timeout_s = timeout_s

    # ── 校验码 ──────────────────────────────────

    def calc_checksum(self, data: bytes) -> int:
        """根据校验模式计算校验码"""
        if self._checksum_mode == ChecksumMode.FIXED_6B:
            return CHECKSUM_DEFAULT
        elif self._checksum_mode == ChecksumMode.XOR:
            crc = 0
            for b in data:
                crc ^= b
            return crc
        elif self._checksum_mode == ChecksumMode.CRC8:
            return _crc8(data)
        else:
            return CHECKSUM_DEFAULT

    # ── 组包 ────────────────────────────────────

    def build_command(self, addr: int, code: int, data: bytes = b"") -> bytes:
        """组包: [地址] [功能码] [数据...] [校验码]"""
        payload = bytes([addr, code]) + data
        checksum = self.calc_checksum(payload)
        return payload + bytes([checksum])

    # ── 收发 ────────────────────────────────────

    def send(self, cmd: bytes) -> int:
        """发送命令字节串"""
        return self._uart.write(cmd)

    def _receive(self) -> Optional[bytes]:
        """非阻塞读取，无数据返回 None"""
        try:
            data = self._uart.read()
            if data and len(data) > 0:
                return data
        except Exception:
            pass
        return None

    def _verify_response(self, raw: bytes, expected_addr: int, expected_code: int):
        """校验响应帧: 地址、功能码、校验码"""
        if len(raw) < 3:
            raise StepperProtocolError(
                f"响应太短 ({len(raw)}字节): {raw.hex()}"
            )

        resp_addr = raw[0]
        resp_code = raw[1]

        if expected_addr != ADDR_BROADCAST and resp_addr != expected_addr:
            raise StepperProtocolError(
                f"地址不匹配: 期望0x{expected_addr:02X}, "
                f"收到0x{resp_addr:02X}, 原始: {raw.hex()}"
            )

        if resp_code != expected_code:
            raise StepperProtocolError(
                f"功能码不匹配: 期望0x{expected_code:02X}, "
                f"收到0x{resp_code:02X}, 原始: {raw.hex()}"
            )

        payload = raw[:-1]
        received_checksum = raw[-1]
        expected_checksum = self.calc_checksum(payload)
        if received_checksum != expected_checksum:
            raise StepperChecksumError(
                raw, expected_checksum, received_checksum
            )

    def send_and_wait(
        self,
        addr: int,
        code: int,
        data: bytes = b"",
        check_ack: bool = True,
        timeout_s: Optional[float] = None,
    ) -> bytes:
        """
        发送命令并等待响应（轮询 + 超时）。

        Args:
            addr:      电机地址
            code:      功能码
            data:      命令数据载荷
            check_ack: 是否检查返回码 (02=OK, E2/EE=异常)
            timeout_s: 超时秒数，None 用默认值

        Returns:
            响应数据的载荷部分（地址+功能码之后、校验码之前）
        """
        cmd = self.build_command(addr, code, data)
        self.send(cmd)

        tout = timeout_s if timeout_s is not None else self._timeout_s
        deadline = time.time() + tout

        raw = None
        while time.time() < deadline:
            raw = self._receive()
            if raw is not None:
                break

        if raw is None:
            raise StepperTimeoutError(addr, code, tout)

        self._verify_response(raw, addr, code)

        if check_ack and len(raw) >= 3:
            ret_code = raw[2]
            if ret_code == 0xE2 or ret_code == 0xEE:
                raise StepperNakError(addr, code, ret_code, raw)

        if len(raw) > 3:
            return raw[2:-1]
        return b""

    # ── 便捷检查 ────────────────────────────────

    def check_ack_raw(self, raw: bytes) -> int:
        if len(raw) < 3:
            return 0xFF
        return raw[2]

    def is_ok(self, raw: bytes) -> bool:
        return self.check_ack_raw(raw) == 0x02

    # ── 属性 ────────────────────────────────────

    @property
    def checksum_mode(self) -> ChecksumMode:
        return self._checksum_mode

    @checksum_mode.setter
    def checksum_mode(self, mode: ChecksumMode):
        self._checksum_mode = ChecksumMode(mode)

    @property
    def timeout(self) -> float:
        return self._timeout_s

    @timeout.setter
    def timeout(self, s: float):
        self._timeout_s = s

    @property
    def uart(self):
        """底层 maix.uart.UART 实例"""
        return self._uart
