"""
二维云台 — 核心控制类
=====================

基于两个 ZDT_X42S 步进电机构建二维云台，Yaw 地址=1，Pitch 地址=2。
运动控制采用**多机同步**方式：先分别给两轴发缓存命令，再触发同步启动。

坐标约定:
  - 所有对外接口的 角度/速度 单位均为 **云台输出角度** (°)
  - 内部自动换算电机脉冲数（含减速比）
"""

import time
from typing import Optional, Tuple


# sleep_ms — 在 MaixCAM 上是 time.sleep_ms, PC 上 fallback
def _sleep_ms(ms: int):
    try:
        time.sleep_ms(ms)
    except AttributeError:
        time.sleep(ms / 1000.0)

from zdt_stepper import (
    StepperProtocol, StepperMotor,
    Direction, RunMode, HomeMode, SysParam,
    StepperTimeoutError, StepperNakError,
    PULSES_PER_REV, ADDR_BROADCAST,
)

from .config import GimbalConfig


class Gimbal:
    """二维云台控制。

    用法:
        proto = StepperProtocol(uart_dev)
        gimbal = Gimbal(proto)
        gimbal.enable(True)
        gimbal.move_to(yaw=90, pitch=30)
        gimbal.move_by(pitch=-10)
        print(gimbal.read_angles())
    """

    def __init__(
        self,
        protocol: StepperProtocol,
        config: Optional[GimbalConfig] = None,
    ):
        """
        Args:
            protocol: StepperProtocol 实例（两轴共享同一总线）
            config:   云台配置，None 则用默认值
        """
        self._proto = protocol
        self._cfg = config if config is not None else GimbalConfig()

        # 两个电机的 StepperMotor 实例
        self._yaw = StepperMotor(protocol, addr=self._cfg.yaw_addr)
        self._pitch = StepperMotor(protocol, addr=self._cfg.pitch_addr)

        # 软件位置追踪（云台输出端角度，支持多圈）
        self._yaw_pos: float = 0.0
        self._pitch_pos: float = 0.0
        self._pos_initialized: bool = False

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 内部工具
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    @staticmethod
    def _gimbal_deg_to_pulses(gimbal_deg: float, ratio: float) -> int:
        """云台输出角度 → 电机脉冲数（相对运动量）"""
        motor_deg = gimbal_deg * ratio
        return int(round(motor_deg * PULSES_PER_REV / 360.0))

    @staticmethod
    def _parse_cpos(raw: bytes) -> float:
        """解析 CPOS 返回: [sign, b3, b2, b1, b0] → 电机角度°"""
        if len(raw) < 5:
            return 0.0
        sign = raw[0]
        val = (raw[1] << 24) | (raw[2] << 16) | (raw[3] << 8) | raw[4]
        motor_deg = val * 360.0 / 65536.0
        return -motor_deg if sign else motor_deg

    def _init_positions(self):
        """从编码器读取两轴当前位置，初始化软件位置追踪"""
        try:
            raw_yaw = self._yaw.read_sys_param(SysParam.CPOS)
            raw_pitch = self._pitch.read_sys_param(SysParam.CPOS)
            # CPOS 返回: [sign, b3, b2, b1, b0]
            if len(raw_yaw) >= 5:
                motor_deg = self._parse_cpos(raw_yaw)
                self._yaw_pos = motor_deg / self._cfg.yaw_ratio

            if len(raw_pitch) >= 5:
                motor_deg = self._parse_cpos(raw_pitch)
                self._pitch_pos = motor_deg / self._cfg.pitch_ratio

            self._pos_initialized = True
        except Exception:
            # 如果读取失败，位置保持 0
            self._yaw_pos = 0.0
            self._pitch_pos = 0.0
            self._pos_initialized = True

    def _clamp_yaw(self, deg: float) -> float:
        return max(self._cfg.yaw_min, min(self._cfg.yaw_max, deg))

    def _clamp_pitch(self, deg: float) -> float:
        return max(self._cfg.pitch_min, min(self._cfg.pitch_max, deg))

    def _wait_until_idle(self, timeout_s: float = 5.0):
        """轮询等待两轴到位（位置到达标志位）"""
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            try:
                flags_yaw = self._yaw.status_flags
                flags_pitch = self._pitch.status_flags
                yaw_ok = flags_yaw.get("position_reached", False)
                pitch_ok = flags_pitch.get("position_reached", False)
                if yaw_ok and pitch_ok:
                    return
            except Exception:
                pass
            _sleep_ms(10)
        # 超时，不抛异常，调用方自行处理

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 生命周期
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def enable(self, state: bool = True):
        """使能/去使能两轴"""
        self._yaw.enable(state)
        _sleep_ms(5)
        self._pitch.enable(state)
        _sleep_ms(5)

    def idle(self):
        """去使能两轴（松轴）"""
        self.enable(False)

    def stop(self):
        """紧急停止两轴"""
        self._yaw.stop_now()
        self._pitch.stop_now()

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 角度控制（多机同步）
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def _ensure_positions(self):
        if not self._pos_initialized:
            self._init_positions()

    def move_to(
        self,
        yaw: Optional[float] = None,
        pitch: Optional[float] = None,
        velocity: Optional[int] = None,
        acceleration: Optional[int] = None,
        wait: bool = False,
    ):
        """绝对位置运动 — 多云台同步方式

        两轴同时启动（sync_flag=1 + sync_motion）。

        Args:
            yaw:   目标 Yaw 角 (°)。None=该轴不动
            pitch: 目标 Pitch 角 (°)。None=该轴不动
            velocity:     电机轴速度 RPM，None=使用默认
            acceleration: 电机轴加速度 0~255，None=使用默认
            wait: True=阻塞等待到位
        """
        self._ensure_positions()
        vel = velocity if velocity is not None else self._cfg.default_velocity
        acc = acceleration if acceleration is not None else self._cfg.default_acceleration
        dir_yaw = int(Direction.CW)
        dir_pitch = int(Direction.CW)

        yaw_pulses = 0
        pitch_pulses = 0
        do_yaw = yaw is not None
        do_pitch = pitch is not None

        if do_yaw:
            target = self._clamp_yaw(yaw)
            delta = target - self._yaw_pos
            yaw_pulses = self._gimbal_deg_to_pulses(delta, self._cfg.yaw_ratio)
            dir_yaw = 0 if yaw_pulses >= 0 else 1
            yaw_pulses = abs(yaw_pulses)
            self._yaw_pos = target  # 更新软件位置
        else:
            yaw_pulses = 0

        if do_pitch:
            target = self._clamp_pitch(pitch)
            delta = target - self._pitch_pos
            pitch_pulses = self._gimbal_deg_to_pulses(delta, self._cfg.pitch_ratio)
            dir_pitch = 0 if pitch_pulses >= 0 else 1
            pitch_pulses = abs(pitch_pulses)
            self._pitch_pos = target
        else:
            pitch_pulses = 0

        # 用多机同步方式发送
        if do_yaw and yaw_pulses > 0:
            self._yaw.pos_control(dir_yaw, vel, acc, yaw_pulses,
                                  RunMode.RELATIVE_TO_CURRENT, sync=True)
            _sleep_ms(5)
        if do_pitch and pitch_pulses > 0:
            self._pitch.pos_control(dir_pitch, vel, acc, pitch_pulses,
                                    RunMode.RELATIVE_TO_CURRENT, sync=True)
            _sleep_ms(5)

        # 触发同步启动（至少有一个轴动了才触发）
        if (do_yaw and yaw_pulses > 0) or (do_pitch and pitch_pulses > 0):
            # 用广播地址触发多机同步
            broadcast_motor = StepperMotor(self._proto, addr=ADDR_BROADCAST)
            broadcast_motor.sync_motion()

        if wait:
            self._wait_until_idle()

    def move_by(
        self,
        yaw: Optional[float] = None,
        pitch: Optional[float] = None,
        velocity: Optional[int] = None,
        acceleration: Optional[int] = None,
        wait: bool = False,
    ):
        """相对位置运动 — 多云台同步方式

        Args:
            yaw:   Yaw 轴增量 (°)。None=该轴不动
            pitch: Pitch 轴增量 (°)。None=该轴不动
            其余参数同 move_to
        """
        self._ensure_positions()
        if yaw is not None:
            target = self._clamp_yaw(self._yaw_pos + yaw)
        else:
            target = None
        if pitch is not None:
            p_target = self._clamp_pitch(self._pitch_pos + pitch)
        else:
            p_target = None
        self.move_to(yaw=target, pitch=p_target,
                     velocity=velocity, acceleration=acceleration,
                     wait=wait)

    def set_speed(
        self,
        yaw_velocity: Optional[int] = None,
        pitch_velocity: Optional[int] = None,
        acceleration: Optional[int] = None,
    ):
        """速度模式控制 — 多机同步

        两轴同时开始变速（sync_flag=1 + sync_motion）。
        速度为 0 的轴单独停止，速度为 None 的轴保持当前速度。

        适合视觉伺服场景：每帧根据误差更新速度，两轴同步响应。

        Args:
            yaw_velocity:   Yaw 轴速度 RPM。正=CW, 负=CCW, 0=停止, None=不变
            pitch_velocity: Pitch 轴速度 RPM。同上
            acceleration:   加速度 0~255, None=使用默认值
        """
        acc = acceleration if acceleration is not None else self._cfg.default_acceleration
        has_sync = False

        if yaw_velocity is not None:
            if yaw_velocity == 0:
                self._yaw.stop_now()
            else:
                dir_y = 0 if yaw_velocity > 0 else 1
                self._yaw.vel_control(dir_y, abs(yaw_velocity), acc, sync=True)
                has_sync = True

        if pitch_velocity is not None:
            if pitch_velocity == 0:
                self._pitch.stop_now()
            else:
                dir_p = 0 if pitch_velocity > 0 else 1
                self._pitch.vel_control(dir_p, abs(pitch_velocity), acc, sync=True)
                has_sync = True

        # 有轴缓存了速度命令 → 触发同步启动
        if has_sync:
            broadcast_motor = StepperMotor(self._proto, addr=ADDR_BROADCAST)
            broadcast_motor.sync_motion()

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 归零 / 校准
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def home(self, mode: HomeMode = HomeMode.ABSOLUTE_ZERO, sync: bool = False):
        """触发回零（两轴依次）。

        回零本身不支持多机同步，这里依次触发。

        Args:
            mode: 回零模式
            sync: 是否缓存命令（用于多机同步回零，慎用）
        """
        self._yaw.origin_trigger_return(mode, sync)
        _sleep_ms(10)
        self._pitch.origin_trigger_return(mode, sync)
        # 单圈回零后软件位置归零
        if mode in (HomeMode.NEAREST_SINGLE, HomeMode.DIR_SINGLE, HomeMode.ABSOLUTE_ZERO):
            self._yaw_pos = 0.0
            self._pitch_pos = 0.0

    def set_zero(self, save: bool = False):
        """设置当前位置为单圈零点"""
        self._yaw.origin_set_zero(save)
        _sleep_ms(10)
        self._pitch.origin_set_zero(save)
        self._yaw_pos = 0.0
        self._pitch_pos = 0.0

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 状态读取
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def read_angles(self) -> Tuple[float, float]:
        """读取两轴当前云台输出角度

        Returns:
            (yaw_deg, pitch_deg) — 云台输出端角度
        """
        try:
            raw_yaw = self._yaw.read_sys_param(SysParam.CPOS)
            raw_pitch = self._pitch.read_sys_param(SysParam.CPOS)
            yaw_deg = 0.0
            pitch_deg = 0.0
            if len(raw_yaw) >= 5:
                motor_deg = self._parse_cpos(raw_yaw)
                yaw_deg = motor_deg / self._cfg.yaw_ratio

            if len(raw_pitch) >= 5:
                motor_deg = self._parse_cpos(raw_pitch)
                pitch_deg = motor_deg / self._cfg.pitch_ratio

            return (yaw_deg, pitch_deg)
        except Exception:
            return (self._yaw_pos, self._pitch_pos)

    def read_status(self) -> dict:
        """读取两轴状态标志"""
        return {
            "yaw": self._yaw.status_flags,
            "pitch": self._pitch.status_flags,
        }

    def is_moving(self) -> bool:
        """是否有轴正在运动中"""
        try:
            s = self.read_status()
            yaw_moving = not s["yaw"].get("position_reached", True)
            pitch_moving = not s["pitch"].get("position_reached", True)
            return yaw_moving or pitch_moving
        except Exception:
            return False

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 属性
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    @property
    def yaw_angle(self) -> float:
        return self.read_angles()[0]

    @property
    def pitch_angle(self) -> float:
        return self.read_angles()[1]

    @property
    def enabled(self) -> bool:
        try:
            s = self.read_status()
            return s["yaw"].get("enabled", False) and s["pitch"].get("enabled", False)
        except Exception:
            return False

    @property
    def config(self) -> GimbalConfig:
        return self._cfg

    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    # 配置
    # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

    def set_soft_limits(
        self,
        yaw_min: Optional[float] = None,
        yaw_max: Optional[float] = None,
        pitch_min: Optional[float] = None,
        pitch_max: Optional[float] = None,
    ):
        """修改软限位"""
        if yaw_min is not None:
            self._cfg.yaw_min = yaw_min
        if yaw_max is not None:
            self._cfg.yaw_max = yaw_max
        if pitch_min is not None:
            self._cfg.pitch_min = pitch_min
        if pitch_max is not None:
            self._cfg.pitch_max = pitch_max
