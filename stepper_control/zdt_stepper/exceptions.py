"""
ZDT_X42S 步进电机 — 自定义异常
=================================
"""


class StepperError(Exception):
    """所有步进电机异常的基类"""
    pass


class StepperTimeoutError(StepperError):
    """串口通信超时"""
    def __init__(self, addr: int, code: int, timeout_s: float):
        super().__init__(
            f"电机 0x{addr:02X} 命令 0x{code:02X} 响应超时 "
            f"(timeout={timeout_s}s)"
        )
        self.addr = addr
        self.code = code
        self.timeout = timeout_s


class StepperNakError(StepperError):
    """电机返回错误码 (E2/EE)"""
    def __init__(self, addr: int, code: int, ret_code: int, raw: bytes):
        msg_map = {
            0xE2: "参数错误或条件不满足（低压/堵转/过流/过热）",
            0xEE: "命令格式错误",
        }
        detail = msg_map.get(ret_code, f"未知返回码 0x{ret_code:02X}")
        super().__init__(
            f"电机 0x{addr:02X} 返回错误: {detail} "
            f"(命令: 0x{code:02X}, 返回: 0x{ret_code:02X}, "
            f"原始数据: {raw.hex()})"
        )
        self.addr = addr
        self.code = code
        self.ret_code = ret_code
        self.raw = raw


class StepperChecksumError(StepperError):
    """响应校验码不匹配"""
    def __init__(self, raw: bytes, expected: int, got: int):
        super().__init__(
            f"校验码错误: 期望 0x{expected:02X}, 实际 0x{got:02X}, "
            f"原始数据: {raw.hex()}"
        )
        self.raw = raw
        self.expected = expected
        self.got = got


class StepperProtocolError(StepperError):
    """协议格式错误（地址/功能码不匹配、数据长度异常等）"""
    pass
