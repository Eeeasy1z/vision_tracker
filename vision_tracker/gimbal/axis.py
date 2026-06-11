"""
GimbalAxis — 云台单轴抽象层。

将脉冲级 Stepper API 封装为角度级 API，内置：
  - 角度 ↔ 脉冲换算（含减速比）
  - 软件限位保护（REJECT / CLAMP）
  - 开环位置推算
  - 运动耗时估算
"""

from maix import time

from ..drivers import Stepper

from .types import (
    DEFAULT_SPEED_RPM,
    DEFAULT_ACCEL,
    MOTOR_PULSES_PER_REV,
    LimitStrategy,
)


class GimbalAxis:
    """
    云台单轴。

    Parameters
    ----------
    stepper : Stepper
        底层步进电机实例。
    angle_min : float
        软件限位下限（度）。
    angle_max : float
        软件限位上限（度）。
    gear_ratio : float
        减速比（电机圈数 / 输出轴圈数）。
    axis_name : str
        轴名，供日志使用（如 "yaw", "pitch"）。
    limit_strategy : LimitStrategy
        超限位时的处理策略，默认 CLAMP。
    """

    def __init__(
        self,
        stepper: Stepper,
        angle_min: float,
        angle_max: float,
        gear_ratio: float,
        axis_name: str = "",
        limit_strategy: LimitStrategy = LimitStrategy.CLAMP,
    ):
        self._stepper = stepper
        self._angle_min = angle_min
        self._angle_max = angle_max
        self._gear_ratio = gear_ratio
        self._name = axis_name
        self._limit_strategy = limit_strategy

        # 脉冲/度换算系数（含减速比）
        #   电机端每转脉冲数 × 减速比 ÷ 360
        self._pulses_per_deg = MOTOR_PULSES_PER_REV * gear_ratio / 360.0

        # 开环位置推算状态
        self._current_angle = 0.0
        self._target_angle = 0.0
        self._move_start_ms = 0
        self._estimated_move_ms = 0

    # ──────────────────────────────────────────
    # 属性
    # ──────────────────────────────────────────

    @property
    def current_angle(self) -> float:
        """当前推算角度（度）。"""
        return self._current_angle

    @property
    def target_angle(self) -> float:
        """最近一次下发的目标角度（度）。"""
        return self._target_angle

    @property
    def limits(self) -> tuple[float, float]:
        """软件限位 (min, max)。"""
        return (self._angle_min, self._angle_max)

    @property
    def is_moving(self) -> bool:
        """是否仍在运动中（基于耗时估算）。"""
        if self._estimated_move_ms <= 0:
            return False
        elapsed = time.ticks_ms() - self._move_start_ms
        return elapsed < self._estimated_move_ms

    @property
    def gear_ratio(self) -> float:
        """减速比。"""
        return self._gear_ratio

    # ──────────────────────────────────────────
    # 内部工具
    # ──────────────────────────────────────────

    def _angle_to_pulses(self, angle: float) -> int:
        """输出轴角度 → 电机端脉冲数（含减速比，有符号）。"""
        return int(round(angle * self._pulses_per_deg))

    def _pulses_to_angle(self, pulses: int) -> float:
        """电机端脉冲数 → 输出轴角度（含减速比）。"""
        return pulses / self._pulses_per_deg

    def _clamp_angle(self, angle: float) -> float:
        """将角度钳位到限位范围内。"""
        return max(self._angle_min, min(self._angle_max, angle))

    def _validate_angle(self, angle: float) -> float:
        """
        检查角度是否在限位范围内，根据策略处理。

        Returns:
            处理后的有效角度。

        Raises:
            ValueError: 当策略为 REJECT 且角度超限时。
        """
        if self._angle_min <= angle <= self._angle_max:
            return angle

        if self._limit_strategy is LimitStrategy.REJECT:
            raise ValueError(
                f"[{self._name}] 角度 {angle:.1f}° 超出限位 "
                f"[{self._angle_min:.1f}, {self._angle_max:.1f}]"
            )

        # CLAMP 策略（默认）
        clamped = self._clamp_angle(angle)
        print(
            f"[{self._name}] ⚠ 角度 {angle:.1f}° 超出限位，"
            f"钳位到 {clamped:.1f}°"
        )
        return clamped

    def _estimate_move_ms(self, delta_deg: float, speed_rpm: int) -> int:
        """
        估算运动耗时（毫秒）。

        开环估算方法：
          1. 将角度差换算为电机端脉冲数（含减速比）
          2. 由 RPM 计算每秒脉冲数
          3. 耗时 = 脉冲数 / 每秒脉冲数
          4. 附加固定安全余量

        Args:
            delta_deg: 运动角度差（度）
            speed_rpm: 速度 (RPM)

        Returns:
            估算耗时（毫秒）
        """
        if speed_rpm <= 0 or abs(delta_deg) < 0.01:
            return 0

        pulses = abs(delta_deg) * self._pulses_per_deg
        pulses_per_ms = (speed_rpm * MOTOR_PULSES_PER_REV) / (60.0 * 1000.0)

        if pulses_per_ms <= 0:
            return 0

        return int(pulses / pulses_per_ms) + 500  # +500ms 安全余量

    def _record_move(self, target_angle: float, speed_rpm: int):
        """记录运动状态用于 is_moving 查询。"""
        delta = abs(target_angle - self._current_angle)
        self._current_angle = target_angle
        self._target_angle = target_angle
        self._move_start_ms = time.ticks_ms()
        self._estimated_move_ms = self._estimate_move_ms(delta, speed_rpm)

    # ──────────────────────────────────────────
    # 运动接口
    # ──────────────────────────────────────────

    def move_absolute(
        self,
        angle: float,
        speed_rpm: int = DEFAULT_SPEED_RPM,
        accel: int = DEFAULT_ACCEL,
    ):
        """
        绝对位置运动。

        将角度转换为脉冲数后通过 Stepper 绝对位置模式下发。

        Args:
            angle: 目标角度（度），受软件限位约束。
            speed_rpm: 速度 (RPM)，范围 0-3000。
            accel: 加速度档位 (0-255)，0=无加减速。
        """
        angle = self._validate_angle(angle)
        pulses = self._angle_to_pulses(angle)
        self._stepper.move_absolute(pulses, speed_rpm, accel)
        self._record_move(angle, speed_rpm)

    def move_relative(
        self,
        delta: float,
        speed_rpm: int = DEFAULT_SPEED_RPM,
        accel: int = DEFAULT_ACCEL,
    ):
        """
        相对当前位置运动。

        Args:
            delta: 相对角度（度），正值=正方向，负值=反方向。
            speed_rpm: 速度 (RPM)。
            accel: 加速度档位。
        """
        target = self._current_angle + delta
        target = self._validate_angle(target)
        actual_delta = target - self._current_angle

        # 只在实际有运动量时才下发
        if abs(actual_delta) < 0.01:
            return

        pulses = self._angle_to_pulses(actual_delta)
        self._stepper.move_relative(pulses, speed_rpm, accel)
        self._record_move(target, speed_rpm)

    def move_to(
        self,
        angle: float,
        speed_rpm: int = DEFAULT_SPEED_RPM,
        accel: int = DEFAULT_ACCEL,
    ):
        """
        别名。自动选择绝对或相对模式。

        如果当前在 UNKNOWN 状态（未归零），则使用相对模式，
        否则使用绝对模式。

        这是最常用的单轴运动入口。
        """
        # 默认为绝对模式（由上层 Gimbal 保证归零后才调用运动接口）
        self.move_absolute(angle, speed_rpm, accel)

    # ──────────────────────────────────────────
    # 使能与停止
    # ──────────────────────────────────────────

    def enable(self, on: bool = True):
        """电机使能/失能。"""
        self._stepper.enable(on)

    def disable(self):
        """失能电机（松轴）。"""
        self._stepper.enable(False)

    def stop(self):
        """立即停止电机。"""
        self._stepper.stop()
        self._estimated_move_ms = 0

    # ──────────────────────────────────────────
    # 归零与校准
    # ──────────────────────────────────────────

    def go_home(self, mode: int = 4):
        """
        触发回零。

        Args:
            mode: 回零模式（默认 4=回到绝对位置坐标零点）。
        """
        self._stepper.go_home(mode)

    def set_zero(self):
        """将当前位置设为零点（角度清零）。"""
        self._stepper.set_zero()

    def home_and_zero(self, mode: int = 4, timeout_ms: int = 15000):
        """
        回零并重置内部角度计数器。

        阻塞等待回零完成后将内部角度置 0。
        无 RX 反馈，实际靠预设延时等待回零完成。

        Args:
            mode: 回零模式。
            timeout_ms: 超时时间（毫秒）。
        """
        self._stepper.go_home(mode)
        # 无 RX 反馈，延时等待回零完成
        time.sleep_ms(timeout_ms)
        # 回零完成后电机内部位置在零点，调 set_zero 确保计数器归零
        self._stepper.set_zero()
        self._current_angle = 0.0
        self._target_angle = 0.0
