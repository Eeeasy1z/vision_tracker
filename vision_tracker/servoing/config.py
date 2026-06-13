"""
视觉伺服 — P 控制器参数

所有可调参数集中在此文件，方便快速调参。
修改后直接生效，无需改动核心逻辑代码。
"""


class ServoConfig:
    """P 控制器参数

    所有参数可以在运行时修改，实时生效。
    """

    kp_yaw: float = 5.0        # Yaw 比例系数 (RPM/px)
    kp_pitch: float = 5.0      # Pitch 比例系数 (RPM/px)
    max_speed: int = 200       # 最大转速 (RPM，电机轴)
    dead_zone_px: int = 5      # 死区像素 (|err|<此值时速度为0)
    invert_yaw: bool = False   # Yaw 方向取反
    invert_pitch: bool = False # Pitch 方向取反
    enable: bool = True        # 总开关，False=纯视觉不动电机

    def __init__(
        self,
        kp_yaw: float = 5.0,
        kp_pitch: float = 5.0,
        max_speed: int = 200,
        dead_zone_px: int = 5,
        invert_yaw: bool = False,
        invert_pitch: bool = False,
        enable: bool = True,
    ):
        self.kp_yaw = kp_yaw
        self.kp_pitch = kp_pitch
        self.max_speed = max_speed
        self.dead_zone_px = dead_zone_px
        self.invert_yaw = invert_yaw
        self.invert_pitch = invert_pitch
        self.enable = enable
