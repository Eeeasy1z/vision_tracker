"""
ZDT_X42S 步进电机 — 枚举与类型定义
=====================================

对应 C 驱动 Emm_V5.h 中的 SysParams_t 枚举及各种常量。
"""

from enum import IntEnum


class Direction(IntEnum):
    """电机运动方向"""
    CW = 0   # 顺时针 (Clockwise)
    CCW = 1  # 逆时针 (Counter-Clockwise)


class RunMode(IntEnum):
    """位置模式运动模式 (raF)"""
    RELATIVE_TO_LAST_INPUT = 0  # 相对上一输入目标位置进行相对位置运动
    ABSOLUTE = 1                # 相对坐标零点进行绝对位置运动
    RELATIVE_TO_CURRENT = 2     # 相对当前实时位置进行相对位置运动


class HomeMode(IntEnum):
    """回零模式 (o_mode)"""
    NEAREST_SINGLE = 0    # 单圈就近回零（默认）
    DIR_SINGLE = 1        # 单圈方向回零
    COLLISION = 2         # 无限位碰撞回零
    LIMIT_SWITCH = 3      # 限位回零
    ABSOLUTE_ZERO = 4     # 回到绝对位置坐标零点
    LAST_POWERON_POS = 5  # 回到上次掉电位置角度


class ChecksumMode(IntEnum):
    """校验方式"""
    FIXED_6B = 0  # 固定 0x6B（出厂默认）
    XOR = 1       # XOR 异或校验
    CRC8 = 2      # CRC-8 校验
    MODBUS = 3    # Modbus-RTU (CRC-16)


class SysParam(IntEnum):
    """系统参数类型 — 对应 Emm_V5.h 的 SysParams_t"""
    VBUS = 5   # 总线电压
    CBUS = 6   # 总线电流
    CPHA = 7   # 相电流
    ENCO = 8   # 编码器原始值
    CLKC = 9   # 实时脉冲数
    ENCL = 10  # 经过线性化校准后的编码器值
    CLKI = 11  # 输入脉冲数
    TPOS = 12  # 电机目标位置
    SPOS = 13  # 电机实时设定的目标位置
    VEL = 14   # 电机实时转速
    CPOS = 15  # 电机实时位置
    PERR = 16  # 电机位置误差
    VBAT = 17  # 多圈编码器电池电压 (Y42)
    TEMP = 18  # 电机实时温度 (Y42)
    FLAG = 19  # 电机状态标志位
    OFLAG = 20 # 回零状态标志位
    OAF = 21   # 电机状态标志位 + 回零状态标志位 (Y42)
    PIN = 22   # 引脚状态 (Y42)


class ReturnCode(IntEnum):
    """电机返回码"""
    OK = 0x02          # 接收的命令正确
    AT_LIMIT = 0x12    # 触发回零时，当前就在左/右限位处，电机不动
    AT_ZERO = 0x22     # 触发回零时，当前就在零点处，电机不动
    DONE = 0x9F        # 动作执行完成（电机主动返回）
    PARAM_ERR = 0xE2   # 命令参数错误
    FORMAT_ERR = 0xEE  # 命令格式错误


class MotorStatusFlag:
    """电机状态标志位解析 (5.5.15)"""
    ENS_TF = 0x01   # 使能状态：未使能/已使能
    PRF_TF = 0x02   # 位置到达：未到达/已到达
    CGI_TF = 0x04   # 堵转标志：未触发/已触发
    CGP_TF = 0x08   # 堵转保护：未触发/已触发
    ESI_LF = 0x10   # 左限位开关：低电平/高电平
    ESI_RF = 0x20   # 右限位开关：低电平/高电平
    OAC_TF = 0x80   # 掉电标志

    @staticmethod
    def decode(byte_val: int) -> dict:
        return {
            "enabled":       bool(byte_val & 0x01),
            "position_reached": bool(byte_val & 0x02),
            "stall_warn":    bool(byte_val & 0x04),
            "stall_protect": bool(byte_val & 0x08),
            "left_limit":    bool(byte_val & 0x10),
            "right_limit":   bool(byte_val & 0x20),
            "power_loss":    bool(byte_val & 0x80),
        }


class HomeStatusFlag:
    """回零状态标志位解析 (5.4.4)"""
    ENC_RDY = 0x01  # 编码器就绪
    CAL_RDY = 0x02  # 校准表就绪
    ORG_SF =  0x04  # 正在回零
    ORG_CF =  0x08  # 回零失败
    OTP_TF =  0x10  # 过热保护
    OCP_TF =  0x20  # 过流保护

    @staticmethod
    def decode(byte_val: int) -> dict:
        return {
            "encoder_ready":   bool(byte_val & 0x01),
            "calibrated":      bool(byte_val & 0x02),
            "homing":          bool(byte_val & 0x04),
            "home_failed":     bool(byte_val & 0x08),
            "over_temp":       bool(byte_val & 0x10),
            "over_current":    bool(byte_val & 0x20),
        }

    @staticmethod
    def home_state(byte_val: int) -> str:
        """返回回零状态描述"""
        state = byte_val & 0x0C
        if state == 0x04:
            return "homing"
        elif state == 0x08:
            return "failed"
        elif state == 0x00:
            return "success"
        return "unknown"


# ── 常量 ──

# 脉冲与角度换算（默认 1.8° 步进电机，16 细分）
# 3200 脉冲 = 1 圈 = 360°
PULSES_PER_REV = 3200
DEG_PER_PULSE = 360.0 / PULSES_PER_REV  # 0.1125°

# 位置模式速度范围
VEL_MIN_RPM = 0
VEL_MAX_RPM = 3000  # 协议限 0x0BB8

# 加速度范围
ACC_MIN = 0    # 0 = 直接启动（无加减速）
ACC_MAX = 255

# 广播地址
ADDR_BROADCAST = 0x00

# 校验默认值
CHECKSUM_DEFAULT = 0x6B

# 默认波特率
DEFAULT_BAUDRATE = 115200

# 响应超时（秒）
DEFAULT_TIMEOUT = 0.5
