"""
Gimbal — 二维云台双轴协调器。

管理 Yaw + Pitch 两个 GimbalAxis，提供：
  - 状态机管理
  - 双轴同时定位 (look_at)
  - 归零流程编排
  - 紧急停止总闸
"""

from maix import time

from ..drivers import SerialBus, Stepper

from .axis import GimbalAxis
from .types import (
    GimbalState,
    LimitStrategy,
    GEAR_RATIO_YAW,
    GEAR_RATIO_PITCH,
    LIMIT_YAW_MIN,
    LIMIT_YAW_MAX,
    LIMIT_PITCH_MIN,
    LIMIT_PITCH_MAX,
    DEFAULT_SPEED_RPM,
    DEFAULT_ACCEL,
    DEFAULT_HOME_TIMEOUT_MS,
)


class Gimbal:
    """
    二维云台控制器。

    Usage::

        gimbal = Gimbal()
        gimbal.home_all()
        gimbal.look_at(yaw=45.0, pitch=30.0)
        gimbal.wait_until_idle()
        gimbal.emergency_stop()

    Parameters
    ----------
    bus : SerialBus, optional
        串口总线实例。为 None 时自动获取单例。
    yaw_addr : int
        Yaw 轴电机地址，默认 0x01。
    pitch_addr : int
        Pitch 轴电机地址，默认 0x02。
    gear_ratio_yaw : float
        Yaw 轴减速比，默认 GEAR_RATIO_YAW。
    gear_ratio_pitch : float
        Pitch 轴减速比，默认 GEAR_RATIO_PITCH。
    yaw_limits : tuple[float, float], optional
        Yaw 轴软件限位 (min, max)，默认 LIMIT_YAW_MIN/MAX。
    pitch_limits : tuple[float, float], optional
        Pitch 轴软件限位 (min, max)，默认 LIMIT_PITCH_MIN/MAX。
    limit_strategy : LimitStrategy
        超限位时的处理策略，默认 CLAMP。
    """

    def __init__(
        self,
        bus: SerialBus = None,
        yaw_addr: int = 1,
        pitch_addr: int = 2,
        gear_ratio_yaw: float = GEAR_RATIO_YAW,
        gear_ratio_pitch: float = GEAR_RATIO_PITCH,
        yaw_limits: tuple[float, float] = (LIMIT_YAW_MIN, LIMIT_YAW_MAX),
        pitch_limits: tuple[float, float] = (LIMIT_PITCH_MIN, LIMIT_PITCH_MAX),
        limit_strategy: LimitStrategy = LimitStrategy.CLAMP,
    ):
        self._bus = bus or SerialBus()

        self._yaw = GimbalAxis(
            stepper=Stepper(addr=yaw_addr, bus=self._bus),
            angle_min=yaw_limits[0],
            angle_max=yaw_limits[1],
            gear_ratio=gear_ratio_yaw,
            axis_name="yaw",
            limit_strategy=limit_strategy,
        )
        self._pitch = GimbalAxis(
            stepper=Stepper(addr=pitch_addr, bus=self._bus),
            angle_min=pitch_limits[0],
            angle_max=pitch_limits[1],
            gear_ratio=gear_ratio_pitch,
            axis_name="pitch",
            limit_strategy=limit_strategy,
        )

        self._state = GimbalState.UNKNOWN

    # ──────────────────────────────────────────
    # 属性
    # ──────────────────────────────────────────

    @property
    def yaw(self) -> GimbalAxis:
        """Yaw（偏航）轴引用。"""
        return self._yaw

    @property
    def pitch(self) -> GimbalAxis:
        """Pitch（俯仰）轴引用。"""
        return self._pitch

    @property
    def state(self) -> GimbalState:
        """云台当前状态。"""
        return self._state

    @property
    def is_idle(self) -> bool:
        """所有轴是否都已完成运动。"""
        return not (self._yaw.is_moving or self._pitch.is_moving)

    # ──────────────────────────────────────────
    # 内部
    # ──────────────────────────────────────────

    def _assert_ready(self):
        """确保云台已就绪可执行运动指令。"""
        if self._state is GimbalState.UNKNOWN:
            raise RuntimeError("云台未归零，请先调用 home_all()")
        if self._state is GimbalState.HOMING:
            raise RuntimeError("云台正在归零中")
        if self._state is GimbalState.ERROR:
            raise RuntimeError("云台处于错误状态，请先调用 clear_error()")

    def _update_state(self):
        """刷新状态（仅内部调用）。"""
        if self._state in (GimbalState.MOVING, GimbalState.READY):
            if self._yaw.is_moving or self._pitch.is_moving:
                self._state = GimbalState.MOVING
            else:
                self._state = GimbalState.READY

    # ──────────────────────────────────────────
    # 双轴运动
    # ──────────────────────────────────────────

    def look_at(
        self,
        yaw_deg: float,
        pitch_deg: float,
        speed_rpm: int = DEFAULT_SPEED_RPM,
        accel: int = DEFAULT_ACCEL,
    ):
        """
        双轴同时定位到目标角度。

        这是最核心的运动接口，视觉追踪直接调用此方法。

        Args:
            yaw_deg: Yaw 轴目标角度（度）。
            pitch_deg: Pitch 轴目标角度（度）。
            speed_rpm: 速度 (RPM)。
            accel: 加速度档位。

        Raises:
            RuntimeError: 云台未归零或处于错误状态。
        """
        self._assert_ready()
        self._yaw.move_absolute(yaw_deg, speed_rpm, accel)
        self._pitch.move_absolute(pitch_deg, speed_rpm, accel)
        self._state = GimbalState.MOVING

    def pan(
        self,
        delta: float,
        speed_rpm: int = DEFAULT_SPEED_RPM,
        accel: int = DEFAULT_ACCEL,
    ):
        """
        仅 Yaw 轴相对运动（水平转动）。

        Args:
            delta: 相对角度（度），正值=顺时针，负值=逆时针。
            speed_rpm: 速度 (RPM)。
            accel: 加速度档位。
        """
        self._assert_ready()
        self._yaw.move_relative(delta, speed_rpm, accel)
        self._update_state()

    def tilt(
        self,
        delta: float,
        speed_rpm: int = DEFAULT_SPEED_RPM,
        accel: int = DEFAULT_ACCEL,
    ):
        """
        仅 Pitch 轴相对运动（俯仰转动）。

        Args:
            delta: 相对角度（度），正值=抬头，负值=低头。
            speed_rpm: 速度 (RPM)。
            accel: 加速度档位。
        """
        self._assert_ready()
        self._pitch.move_relative(delta, speed_rpm, accel)
        self._update_state()

    # ──────────────────────────────────────────
    # 等待
    # ──────────────────────────────────────────

    def wait_until_idle(self, timeout_ms: int = 10000):
        """
        阻塞等待所有轴运动完成。

        Args:
            timeout_ms: 超时时间（毫秒）。
        """
        # 如果两个轴都不动，立即返回
        if self.is_idle:
            self._update_state()
            return

        elapsed = 0
        while not self.is_idle and elapsed < timeout_ms:
            time.sleep_ms(20)
            elapsed += 20

        self._update_state()

    # ──────────────────────────────────────────
    # 归零
    # ──────────────────────────────────────────

    def home_all(self, timeout_ms: int = DEFAULT_HOME_TIMEOUT_MS):
        """
        全轴归零。

        归零顺序：
          1. 使能两个电机
          2. Pitch 先归零（防止碰撞）
          3. Yaw 再归零
          4. 内部角度计数器全部置 0

        Args:
            timeout_ms: 单轴归零超时（毫秒）。
        """
        self._state = GimbalState.HOMING

        print("[Gimbal] 使能双轴")
        self._yaw.enable(True)
        self._pitch.enable(True)
        time.sleep_ms(200)

        # 先 Pitch 回零（防机械碰撞）
        print("[Gimbal] Pitch 轴归零中...")
        self._pitch.home_and_zero(mode=4, timeout_ms=timeout_ms)
        print("[Gimbal] ✅ Pitch 归零完成")

        # 再 Yaw 回零
        print("[Gimbal] Yaw 轴归零中...")
        self._yaw.home_and_zero(mode=4, timeout_ms=timeout_ms)
        print("[Gimbal] ✅ Yaw 归零完成")

        self._state = GimbalState.READY
        print("[Gimbal] ✅ 全轴归零完成，云台就绪")

    # ──────────────────────────────────────────
    # 使能 / 停止 / 安全
    # ──────────────────────────────────────────

    def enable_all(self, on: bool = True):
        """使能/失能所有轴。"""
        self._yaw.enable(on)
        self._pitch.enable(on)

    def stop_all(self):
        """停止所有轴（不改变使能状态）。"""
        self._yaw.stop()
        self._pitch.stop()
        self._update_state()

    def emergency_stop(self):
        """
        紧急停止。

        立即停止所有电机 + 失能松轴。
        进入 ERROR 状态，需调用 clear_error() 恢复。
        """
        print("[Gimbal] 🛑 紧急停止")
        self._yaw.stop()
        self._pitch.stop()
        time.sleep_ms(50)
        self._yaw.disable()
        self._pitch.disable()
        self._state = GimbalState.ERROR

    def clear_error(self):
        """
        清除错误状态，回到 UNKNOWN。需重新归零才可使用。
        """
        print("[Gimbal] 清除错误，请重新归零")
        self._state = GimbalState.UNKNOWN
