"""
GimbalTracker — 视觉追踪云台控制器

接收 VisionTracker 的检测误差（圆心 vs 画面中心），
通过 PID 控制云台 Yaw/Pitch 使圆心始终锁定在画面中心。

流程:
  VisionTracker.process()
    → result["err"] = [dx, dy]
    → GimbalTracker.update(dx, dy)
    → PID 计算角度修正量
    → Gimbal.pan() / Gimbal.tilt()
"""

from maix import time

from config import TrackerConfig
from gimbal import Gimbal


class SimplePID:
    """简易位置式 PID 控制器。"""

    def __init__(self, kp: float, ki: float, kd: float, imax: float = 0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.imax = abs(imax)
        self._integral = 0.0
        self._last_err = 0.0

    def compute(self, err: float, dt: float) -> float:
        p = err * self.kp
        self._integral += err * self.ki * dt
        if self.imax > 0:
            self._integral = max(-self.imax, min(self.imax, self._integral))
        d = (err - self._last_err) * self.kd / dt if dt > 0 else 0
        self._last_err = err
        return p + self._integral + d

    def reset(self):
        self._integral = 0.0
        self._last_err = 0.0


class GimbalTracker:
    """靶心追踪控制器。接收检测误差 → PID → 驱动云台。"""

    def __init__(self, gimbal: Gimbal, cfg: TrackerConfig):
        """
        Args:
            gimbal: 初始化完成的 Gimbal 实例（需已归零）
            cfg: TrackerConfig 配置（含 PID 和云台参数）
        """
        self._gimbal = gimbal
        self._cfg = cfg

        # PID 控制器
        self._pid_yaw = SimplePID(
            cfg.PID_KP_YAW, cfg.PID_KI_YAW, cfg.PID_KD_YAW,
            imax=cfg.PID_IMAX_YAW,
        )
        self._pid_pitch = SimplePID(
            cfg.PID_KP_PITCH, cfg.PID_KI_PITCH, cfg.PID_KD_PITCH,
            imax=cfg.PID_IMAX_PITCH,
        )

        self._last_time = time.ticks_ms()

        # 像素 → 角度换算系数（度/像素）
        #   默认值 = FOV_horiz / image_width（根据相机和分辨率估算）
        self._pix2deg = cfg.PIX2DEG_SCALE

    def update(self, err_x: float, err_y: float) -> bool:
        """
        处理一帧检测误差，驱动云台追踪。

        Args:
            err_x: 水平方向误差（像素），正 = 目标偏右
            err_y: 垂直方向误差（像素），正 = 目标偏下

        Returns:
            True = 目标已在死区内（无需调节）
            False = 已下发调节指令
        """
        now = time.ticks_ms()
        dt = (now - self._last_time) / 1000.0
        self._last_time = now

        # 死区判断：误差小于阈值时不动作（防止微抖）
        dead_zone = self._cfg.TRACK_DEAD_ZONE
        if abs(err_x) < dead_zone and abs(err_y) < dead_zone:
            return True

        # 像素误差 → 角度误差
        deg_x = err_x * self._pix2deg
        deg_y = err_y * self._pix2deg

        # PID 计算角度修正量
        yaw_delta = self._pid_yaw.compute(deg_x, dt)
        pitch_delta = self._pid_pitch.compute(deg_y, dt)

        # 驱动云台
        #   Yaw:   err_x 正 = 目标偏右 → 云台顺时针转（pan 正）
        #   Pitch: err_y 正 = 目标偏下 → 云台俯仰负（抬头）
        self._gimbal.pan(yaw_delta, speed_rpm=self._cfg.GIMBAL_SPEED_RPM,
                         accel=self._cfg.GIMBAL_ACCEL)
        self._gimbal.tilt(-pitch_delta, speed_rpm=self._cfg.GIMBAL_SPEED_RPM,
                          accel=self._cfg.GIMBAL_ACCEL)
        return False

    def reset(self):
        """重置 PID 内部状态（目标丢失或重新锁定时调用）。"""
        self._pid_yaw.reset()
        self._pid_pitch.reset()
        self._last_time = time.ticks_ms()
