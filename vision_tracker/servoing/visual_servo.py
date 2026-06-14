"""
视觉伺服 — PID 控制器
======================

核心公式（每帧调用一次 update）:
    dt         = time.time() - last_time
    integral  += error × dt                    (限幅防饱和)
    derivative = (error - prev_error) / dt
    output     = Kp×error + Ki×integral + Kd×derivative
    output     = clamp(output, -max_speed, max_speed)

err 来自 VisionTracker.process() 返回的像素误差 [dx, dy]。
速度通过 Gimbal.set_speed() 以多机同步方式下发。

使用建议（ServoConfig 中调整）:
  纯 P 控:     Ki_yaw=Kd_yaw=0（默认）
  PD 抑超调:   Ki=0, Kd=0.1~0.5
  PI 消静差:   Ki=0.01~0.1, Kd=0
  完整 PID:    先调 P 到 1~3 圈内稳定 → 加 I 减小静差 → 加 D 抑超调
"""

import time
from config import ServoConfig


class VisualServo:
    """视觉伺服 PID 控制器

    用法:
        servo = VisualServo(gimbal, ServoConfig())
        while True:
            result = tracker.process()
            if result["updated"]:
                servo.update(result["err"])

    运行时可直接修改 servo.config 中的 PID 参数，实时生效。
    """

    def __init__(self, gimbal, config: ServoConfig = None):
        self._gimbal = gimbal
        self._cfg = config if config is not None else ServoConfig()

        # PID 状态
        self._yaw_integral = 0.0
        self._pitch_integral = 0.0
        self._yaw_prev_err = 0.0
        self._pitch_prev_err = 0.0
        self._last_time = time.time()

    @property
    def config(self) -> ServoConfig:
        return self._cfg

    def reset(self):
        """重置 PID 积分和微分状态（如目标位置突变后调用）"""
        self._yaw_integral = 0.0
        self._pitch_integral = 0.0
        self._yaw_prev_err = 0.0
        self._pitch_prev_err = 0.0

    def _compute_axis(self, error: float, dt: float,
                      kp: float, ki: float, kd: float,
                      integral: float, prev_err: float,
                      integral_limit: float) -> tuple:
        """单轴 PID 计算

        Args:
            error: 当前误差 (px)
            dt:    时间间隔 (s)
            kp/ki/kd: PID 系数
            integral:  当前积分累计值
            prev_err:  上一帧误差
            integral_limit: 积分限幅

        Returns:
            (output, new_integral, new_prev_err)
        """
        # 积分项（带抗饱和限幅）
        integral += error * dt
        integral = max(-integral_limit, min(integral_limit, integral))

        # 微分项（dt=0 时跳过高通）
        derivative = (error - prev_err) / dt if dt > 1e-6 else 0.0

        # PID 合成
        output = kp * error + ki * integral + kd * derivative

        return output, integral, error

    def update(self, err_px):
        """单帧伺服更新：像素误差 → PID 计算 → 速度命令

        Args:
            err_px: [dx, dy] 像素误差，来自 VisionTracker.process()
        """
        if not self._cfg.enable:
            return

        dx, dy = err_px
        now = time.time()
        dt = now - self._last_time
        self._last_time = now

        # 死区 → error 归零（防积分在噪声上积累）
        if abs(dx) < self._cfg.dead_zone_px:
            dx = 0.0
        if abs(dy) < self._cfg.dead_zone_px:
            dy = 0.0

        # 方向符号
        sign_yaw = -1 if self._cfg.invert_yaw else 1
        sign_pitch = -1 if self._cfg.invert_pitch else 1

        # 保存上帧误差（debug_log 中 D 项需要）
        _yaw_prev = self._yaw_prev_err
        _pitch_prev = self._pitch_prev_err

        # ── Yaw PID ──
        yaw_out, self._yaw_integral, self._yaw_prev_err = self._compute_axis(
            sign_yaw * dx, dt,
            self._cfg.kp_yaw, self._cfg.ki_yaw, self._cfg.kd_yaw,
            self._yaw_integral, self._yaw_prev_err,
            self._cfg.integral_limit,
        )
        yaw_cmd = int(round(
            max(-self._cfg.max_speed, min(self._cfg.max_speed, yaw_out))
        ))

        # ── Pitch PID ──
        pitch_out, self._pitch_integral, self._pitch_prev_err = self._compute_axis(
            sign_pitch * dy, dt,
            self._cfg.kp_pitch, self._cfg.ki_pitch, self._cfg.kd_pitch,
            self._pitch_integral, self._pitch_prev_err,
            self._cfg.integral_limit,
        )
        pitch_cmd = int(round(
            max(-self._cfg.max_speed, min(self._cfg.max_speed, pitch_out))
        ))

        self._gimbal.set_speed(yaw_velocity=yaw_cmd,
                               pitch_velocity=pitch_cmd)

        # ── debug_log 输出（含 P/I/D 各分量，D 用保存的上帧误差计算）──
        if self._cfg.debug_log:
            t_ms = int(now * 1000)
            err_yaw = sign_yaw * dx
            err_pitch = sign_pitch * dy
            yaw_p = self._cfg.kp_yaw * err_yaw
            yaw_i = self._cfg.ki_yaw * self._yaw_integral
            # prev_err 在 _compute_axis 前保存
            yaw_d = self._cfg.kd_yaw * (err_yaw - _yaw_prev) / max(dt, 1e-6) if dt > 1e-6 else 0
            pitch_p = self._cfg.kp_pitch * err_pitch
            pitch_i = self._cfg.ki_pitch * self._pitch_integral
            pitch_d = self._cfg.kd_pitch * (err_pitch - _pitch_prev) / max(dt, 1e-6) if dt > 1e-6 else 0
            print(
                f"[{t_ms}] PID  "
                f"yaw={yaw_cmd:4d}  "
                f"(P={yaw_p:+.1f} I={yaw_i:+.1f} D={yaw_d:+.1f})  "
                f"pitch={pitch_cmd:4d}  "
                f"(P={pitch_p:+.1f} I={pitch_i:+.1f} D={pitch_d:+.1f})  "
                f"err=({dx:+.0f},{dy:+.0f})  "
                f"dt={dt*1000:.0f}ms"
            )

    def stop(self):
        """停止云台并重置 PID 状态"""
        self._gimbal.set_speed(yaw_velocity=0, pitch_velocity=0)
        self.reset()
