"""
二维云台控制 — 单元测试
========================

测试策略:
  - 坐标换算（含减速比）
  - 多机同步命令验证（sync_flag=1 + sync_motion）
  - 软限位 clamp
  - 软件位置追踪
"""

import sys
import os
import unittest
from typing import Optional, List

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from zdt_stepper import (
    Direction, RunMode, ChecksumMode, StepperProtocol,
    StepperTimeoutError,
)
from gimbal import Gimbal, GimbalConfig


# ── Mock ────────────────────────────────────────────────────────────

def _ack(addr: int, code: int) -> bytes:
    return bytes([addr, code, 0x02, 0x6B])


class _MockUart:
    def __init__(self):
        self.writes: list = []
        self._responses: list = []

    def prep_acks(self, pairs: List[tuple]):
        """预置 ACK 响应列表。每个元素为 (addr, code)"""
        for addr, code in pairs:
            self._responses.append(_ack(addr, code))

    def write(self, data: bytes) -> int:
        self.writes.append(data)
        return len(data)

    def read(self) -> Optional[bytes]:
        if self._responses:
            return self._responses.pop(0)
        return None


def _make_gimbal(yaw_pos=0.0, pitch_pos=0.0) -> tuple:
    u = _MockUart()
    proto = StepperProtocol(u, timeout_s=0.5)
    cfg = GimbalConfig(
        yaw_addr=1, pitch_addr=2,
        yaw_ratio=10, pitch_ratio=5,
        default_velocity=500, default_acceleration=10,
    )
    g = Gimbal(proto, cfg)
    g._pos_initialized = True
    g._yaw_pos = yaw_pos
    g._pitch_pos = pitch_pos
    return g, u, proto


# ── 坐标换算 ──────────────────────────────────────────────────────

class TestConversion(unittest.TestCase):
    def test_deg_to_pulses_0(self):
        self.assertEqual(Gimbal._gimbal_deg_to_pulses(0, 10), 0)

    def test_yaw_36deg(self):
        """Yaw: 36°×10=360°电机 → 3200脉冲"""
        self.assertEqual(Gimbal._gimbal_deg_to_pulses(36, 10), 3200)

    def test_pitch_72deg(self):
        """Pitch: 72°×5=360°电机 → 3200脉冲"""
        self.assertEqual(Gimbal._gimbal_deg_to_pulses(72, 5), 3200)

    def test_yaw_18deg(self):
        """Yaw: 18°×10=180°电机 → 1600脉冲"""
        self.assertEqual(Gimbal._gimbal_deg_to_pulses(18, 10), 1600)

    def test_parse_cpos_zero(self):
        self.assertAlmostEqual(Gimbal._parse_cpos(bytes([0, 0, 0, 0, 0])), 0.0)

    def test_parse_cpos_full(self):
        """65535 → ~359.9945°"""
        self.assertAlmostEqual(Gimbal._parse_cpos(bytes([0, 0x00, 0x00, 0xFF, 0xFF])),
                               359.9945, places=2)

    def test_parse_cpos_90(self):
        """16384(0x4000) → 90°"""
        self.assertAlmostEqual(Gimbal._parse_cpos(bytes([0, 0x00, 0x00, 0x40, 0x00])),
                               90.0, places=1)

    def test_parse_cpos_neg(self):
        """负号+16384(0x4000) → -90°"""
        self.assertAlmostEqual(Gimbal._parse_cpos(bytes([1, 0x00, 0x00, 0x40, 0x00])),
                               -90.0, places=1)


# ── 软限位 ────────────────────────────────────────────────────────

class TestSoftLimits(unittest.TestCase):
    def setUp(self):
        self.g, _, _ = _make_gimbal()

    def test_yaw_in(self):
        self.assertAlmostEqual(self.g._clamp_yaw(45), 45)
    def test_yaw_over(self):
        self.assertAlmostEqual(self.g._clamp_yaw(200), 180)
    def test_yaw_under(self):
        self.assertAlmostEqual(self.g._clamp_yaw(-200), -180)
    def test_pitch_over(self):
        self.assertAlmostEqual(self.g._clamp_pitch(100), 90)
    def test_pitch_under(self):
        self.assertAlmostEqual(self.g._clamp_pitch(-100), -90)
    def test_set_limits(self):
        self.g.set_soft_limits(yaw_min=-90, yaw_max=90)
        self.assertAlmostEqual(self.g._clamp_yaw(100), 90)


# ── 软件位置追踪 ──────────────────────────────────────────────────

class TestPositionTracking(unittest.TestCase):
    def test_move_to_updates_yaw(self):
        g, _, _ = _make_gimbal(0, 0)
        try:
            g.move_to(yaw=36, wait=False)
        except StepperTimeoutError:
            pass
        self.assertAlmostEqual(g._yaw_pos, 36.0, places=1)
        self.assertAlmostEqual(g._pitch_pos, 0.0, places=1)

    def test_move_to_updates_both(self):
        g, _, _ = _make_gimbal(10, 5)
        try:
            g.move_to(yaw=46, pitch=25, wait=False)
        except StepperTimeoutError:
            pass
        self.assertAlmostEqual(g._yaw_pos, 46.0, places=1)
        self.assertAlmostEqual(g._pitch_pos, 25.0, places=1)

    def test_move_by_relative(self):
        g, _, _ = _make_gimbal(10, 0)
        try:
            g.move_by(yaw=36, wait=False)
        except StepperTimeoutError:
            pass
        self.assertAlmostEqual(g._yaw_pos, 46.0, places=1)

    def test_zero_pulses_noop(self):
        g, uart, _ = _make_gimbal(0, 0)
        try:
            g.move_to(yaw=0, wait=False)
        except StepperTimeoutError:
            pass
        all_bytes = b"".join(uart.writes)
        self.assertNotIn(bytes([0xFF, 0x66]), all_bytes)


# ── 多机同步命令 ──────────────────────────────────────────────────

class TestSyncMotion(unittest.TestCase):
    def test_both_axes(self):
        """两轴同步: 2个 pos_control(sync=1) + sync_motion(FF)"""
        g, uart, _ = _make_gimbal(0, 0)
        uart.prep_acks([(1, 0xFD), (2, 0xFD), (1, 0xFF)])
        g.move_to(yaw=36, pitch=72, wait=False)
        all_bytes = b"".join(uart.writes)
        self.assertIn(bytes([0x01, 0xFD]), all_bytes)
        self.assertIn(bytes([0x02, 0xFD]), all_bytes)
        self.assertIn(bytes([0x00, 0xFF, 0x66, 0x6B]), all_bytes)
        # 地址0=广播，地址1电机回复，所以测试中既有addr1又有addr0的命令

    def test_single_axis(self):
        """单轴: 1个 pos_control + sync_motion(FF)"""
        g, uart, _ = _make_gimbal(0, 0)
        uart.prep_acks([(1, 0xFD), (1, 0xFF)])
        g.move_to(yaw=36, wait=False)
        all_bytes = b"".join(uart.writes)
        self.assertIn(bytes([0x01, 0xFD]), all_bytes)
        self.assertNotIn(bytes([0x02, 0xFD]), all_bytes)


# ── 命令字节验证 ──────────────────────────────────────────────────

class TestCommandBytes(unittest.TestCase):
    def test_yaw_36deg_bytes(self):
        """Yaw 36°: 500rpm, acc10, CW, 3200pulses, rel_to_cur, sync=1"""
        g, uart, _ = _make_gimbal(0, 0)
        uart.prep_acks([(1, 0xFD), (1, 0xFF)])
        g.move_to(yaw=36, velocity=500, acceleration=10, wait=False)
        expected = bytes([
            0x01, 0xFD,
            0x00,             # CW
            0x01, 0xF4,       # 500 RPM
            0x0A,             # acc=10
            0x00, 0x00, 0x0C, 0x80,  # 3200 pulses
            0x02,             # RELATIVE_TO_CURRENT
            0x01,             # sync=True
            0x6B,
        ])
        self.assertIn(expected, b"".join(uart.writes))

    def test_pitch_72deg_bytes(self):
        """Pitch 72°: 500rpm, acc10, CW, 3200pulses"""
        g, uart, _ = _make_gimbal(0, 0)
        # pitch pos_control + sync_motion(使用yaw电机地址1)
        uart.prep_acks([(2, 0xFD), (1, 0xFF)])
        g.move_to(pitch=72, velocity=500, acceleration=10, wait=False)
        expected = bytes([
            0x02, 0xFD,
            0x00,
            0x01, 0xF4,
            0x0A,
            0x00, 0x00, 0x0C, 0x80,
            0x02,
            0x01,
            0x6B,
        ])
        self.assertIn(expected, b"".join(uart.writes))

    def test_sync_motion_bytes(self):
        g, uart, _ = _make_gimbal(0, 0)
        uart.prep_acks([(1, 0xFD), (1, 0xFF)])
        g.move_to(yaw=36, wait=False)
        self.assertIn(bytes([0x00, 0xFF, 0x66, 0x6B]),
                      b"".join(uart.writes),
                      "sync_motion 必须用广播地址 0x00")


# ── 速度模式同步测试 ──────────────────────────────────────────────

class TestSpeedModeSync(unittest.TestCase):
    """验证 set_speed 使用多机同步"""

    def test_set_speed_both_axes_sync(self):
        """两轴同时变速: vel_control(sync=1) ×2 + sync_motion"""
        g, uart, _ = _make_gimbal(0, 0)
        uart.prep_acks([(1, 0xF6), (2, 0xF6), (1, 0xFF)])
        g.set_speed(yaw_velocity=500, pitch_velocity=300)

        all_bytes = b"".join(uart.writes)
        # Yaw: 01 F6 00 01 F4 ... 01(sync)
        self.assertIn(bytes([0x01, 0xF6, 0x00, 0x01, 0xF4]), all_bytes)
        # Pitch: 02 F6 00 01 2C ... 01(sync)
        self.assertIn(bytes([0x02, 0xF6, 0x00, 0x01, 0x2C]), all_bytes)
        # sync_motion 广播
        self.assertIn(bytes([0x00, 0xFF, 0x66, 0x6B]), all_bytes)

    def test_set_speed_single_axis(self):
        """单轴变速: 1个 sync + sync_motion"""
        g, uart, _ = _make_gimbal(0, 0)
        uart.prep_acks([(1, 0xF6), (1, 0xFF)])
        g.set_speed(yaw_velocity=500)

        all_bytes = b"".join(uart.writes)
        self.assertIn(bytes([0x01, 0xF6, 0x00, 0x01, 0xF4]), all_bytes)
        self.assertIn(bytes([0x00, 0xFF, 0x66, 0x6B]), all_bytes)

    def test_set_speed_stop_no_sync(self):
        """停止不需要同步"""
        g, uart, _ = _make_gimbal(0, 0)
        uart.prep_acks([(1, 0xFE), (2, 0xFE)])
        g.set_speed(yaw_velocity=0, pitch_velocity=0)

        all_bytes = b"".join(uart.writes)
        self.assertIn(bytes([0x01, 0xFE, 0x98]), all_bytes, "应含 Yaw stop")
        self.assertIn(bytes([0x02, 0xFE, 0x98]), all_bytes, "应含 Pitch stop")
        self.assertNotIn(bytes([0xFF, 0x66]), all_bytes, "停止不应有 sync_motion")

    def test_set_speed_one_stop_one_go(self):
        """一轴停一轴转: 停的直接发 stop, 转的用 sync"""
        g, uart, _ = _make_gimbal(0, 0)
        uart.prep_acks([(1, 0xFE), (2, 0xF6), (1, 0xFF)])
        g.set_speed(yaw_velocity=0, pitch_velocity=300)

        all_bytes = b"".join(uart.writes)
        self.assertIn(bytes([0x01, 0xFE, 0x98]), all_bytes, "Yaw 应 stop")
        self.assertIn(bytes([0x02, 0xF6]), all_bytes, "Pitch 应 vel_control")
        self.assertIn(bytes([0x00, 0xFF, 0x66]), all_bytes, "应有 sync_motion")


# ── 配置 ──────────────────────────────────────────────────────────

class TestConfig(unittest.TestCase):
    def test_defaults(self):
        c = GimbalConfig()
        self.assertEqual(c.yaw_addr, 1)
        self.assertEqual(c.pitch_addr, 2)
        self.assertEqual(c.yaw_ratio, 10.0)
        self.assertEqual(c.pitch_ratio, 5.0)

    def test_custom(self):
        c = GimbalConfig(yaw_addr=3, pitch_addr=4, yaw_ratio=20, pitch_ratio=8)
        self.assertEqual(c.yaw_addr, 3)
        self.assertEqual(c.pitch_addr, 4)
        self.assertEqual(c.yaw_ratio, 20.0)
        self.assertEqual(c.pitch_ratio, 8.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
