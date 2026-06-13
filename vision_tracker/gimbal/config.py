"""
二维云台 — 配置
================
"""


class GimbalConfig:
    """云台结构参数与默认运动参数。

    所有角度单位: 度 (°)，均为**云台输出端**的角度（已折算减速比）。
    所有速度单位: RPM，均为**电机轴**的速度。
    """

    # ── 电机地址 ──
    yaw_addr: int = 1          # Yaw 轴电机总线 ID
    pitch_addr: int = 2        # Pitch 轴电机总线 ID

    # ── 减速比（电机轴圈数 : 云台输出轴圈数） ──
    yaw_ratio: float = 10.0    # Yaw 减速比
    pitch_ratio: float = 5.0   # Pitch 减速比

    # ── 默认运动参数（电机轴值） ──
    default_velocity: int = 500      # 默认速度 RPM
    default_acceleration: int = 10   # 默认加速度 0~255

    # ── 云台软限位（云台输出角度） ──
    yaw_min: float = -180.0
    yaw_max: float = 180.0
    pitch_min: float = -90.0
    pitch_max: float = 90.0

    # ── 回零参数（电机轴值） ──
    home_velocity: int = 100   # 回零速度 RPM
    home_acceleration: int = 5 # 回零加速度

    def __init__(
        self,
        yaw_addr: int = 1,
        pitch_addr: int = 2,
        yaw_ratio: float = 10.0,
        pitch_ratio: float = 5.0,
        default_velocity: int = 500,
        default_acceleration: int = 10,
        yaw_min: float = -180.0,
        yaw_max: float = 180.0,
        pitch_min: float = -90.0,
        pitch_max: float = 90.0,
        home_velocity: int = 100,
        home_acceleration: int = 5,
    ):
        self.yaw_addr = yaw_addr
        self.pitch_addr = pitch_addr
        self.yaw_ratio = float(yaw_ratio)
        self.pitch_ratio = float(pitch_ratio)
        self.default_velocity = default_velocity
        self.default_acceleration = default_acceleration
        self.yaw_min = yaw_min
        self.yaw_max = yaw_max
        self.pitch_min = pitch_min
        self.pitch_max = pitch_max
        self.home_velocity = home_velocity
        self.home_acceleration = home_acceleration
