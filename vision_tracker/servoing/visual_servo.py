"""
视觉伺服 — P 控制器
====================

核心公式（每帧调用一次 update）:
    yaw_speed   = clamp( kp_yaw   × err_x,  -max_speed,  max_speed)
    pitch_speed = clamp( kp_pitch × err_y,  -max_speed,  max_speed)

err 来自 VisionTracker.process() 返回的像素误差 [dx, dy]。
速度通过 Gimbal.set_speed() 以多机同步方式下发。
"""

from .config import ServoConfig


class VisualServo:
    """视觉伺服 P 控制器

    用法:
        servo = VisualServo(gimbal, ServoConfig())
        while True:
            result = tracker.process()
            if result["updated"]:
                servo.update(result["err"])
    """

    def __init__(self, gimbal, config: ServoConfig = None):
        self._gimbal = gimbal
        self._cfg = config if config is not None else ServoConfig()

    @property
    def config(self) -> ServoConfig:
        return self._cfg

    def update(self, err_px):
        """单帧伺服更新：像素误差 → 速度命令"""
        if not self._cfg.enable:
            return

        dx, dy = err_px
        sign_yaw = -1 if self._cfg.invert_yaw else 1
        sign_pitch = -1 if self._cfg.invert_pitch else 1

        yaw_raw = sign_yaw * self._cfg.kp_yaw * dx
        pitch_raw = sign_pitch * self._cfg.kp_pitch * dy

        if abs(dx) < self._cfg.dead_zone_px:
            yaw_raw = 0
        if abs(dy) < self._cfg.dead_zone_px:
            pitch_raw = 0

        yaw_speed = max(-self._cfg.max_speed,
                        min(self._cfg.max_speed, yaw_raw))
        pitch_speed = max(-self._cfg.max_speed,
                          min(self._cfg.max_speed, pitch_raw))

        self._gimbal.set_speed(yaw_velocity=int(round(yaw_speed)),
                               pitch_velocity=int(round(pitch_speed)))

    def stop(self):
        """停止云台"""
        self._gimbal.set_speed(yaw_velocity=0, pitch_velocity=0)
