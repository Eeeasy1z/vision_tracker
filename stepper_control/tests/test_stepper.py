"""
ZDT_X42S 步进电机驱动 — 单元测试
===================================

测试策略:
  - 协议层: 用 mock 串口验证组包、校验、响应解析
  - 设备层: 验证所有 API 方法构造的命令字节与 C 驱动例程一致
  - 多电机: 验证 MultiMotorCommandBuilder 输出的命令帧结构

运行:
    cd stepper_control
    python -m pytest tests/test_stepper.py -v

    # 或直接运行
    python tests/test_stepper.py
"""

import struct
import sys
import os
import unittest
from typing import Optional

# 将被测试包加入路径
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from zdt_stepper import (
    Direction, RunMode, HomeMode, ChecksumMode, SysParam,
    MotorStatusFlag, HomeStatusFlag,
    PULSES_PER_REV, ADDR_BROADCAST,
    StepperProtocol,
    StepperMotor, MultiMotorCommandBuilder,
    StepperTimeoutError, StepperNakError,
    StepperChecksumError, StepperProtocolError,
)


# ── Helper ───────────────────────────────────────────────────────────

def _ack(addr: int, code: int) -> bytes:
    """构造标准的 02 正确应答: [addr] [code] 02 [checksum=6B]"""
    return bytes([addr, code, 0x02, 0x6B])


# ── Mock 串口 ────────────────────────────────────────────────────────

class MockSerial:
    """模拟串口，记录发送数据并可预设响应"""

    def __init__(self):
        self._sent: list = []
        self._responses: list = []
        self._timeout_s: float = 0.1
        self._closed: bool = False

    def set_next_response(self, data: bytes):
        self._responses.append(data)

    def set_next_responses(self, *datas: bytes):
        self._responses.extend(datas)

    @property
    def sent_bytes(self) -> bytes:
        return b"".join(self._sent)

    @property
    def sent_hex(self) -> str:
        return self.sent_bytes.hex(" ").upper()

    def write(self, data: bytes) -> int:
        self._sent.append(data)
        return len(data)

    def read(self) -> Optional[bytes]:
        if self._responses:
            return self._responses.pop(0)
        return None


def make_proto(mock_ser: MockSerial = None) -> tuple:
    """创建协议和设备实例，默认超时 0.5s"""
    if mock_ser is None:
        mock_ser = MockSerial()
    proto = StepperProtocol(mock_ser, timeout_s=0.5)
    motor = StepperMotor(proto, addr=1)
    return proto, motor, mock_ser


# ════════════════════════════════════════════════════════════════════
# 协议层测试
# ════════════════════════════════════════════════════════════════════

class TestProtocolBuildCommand(unittest.TestCase):
    """测试命令组包"""

    def setUp(self):
        self.mock = MockSerial()
        self.proto, _, _ = make_proto(self.mock)

    def test_simple_command(self):
        """纯地址+功能码+校验码: 01 36 6B"""
        cmd = self.proto.build_command(1, 0x36)
        self.assertEqual(cmd, bytes([0x01, 0x36, 0x6B]))

    def test_cmd_with_aux(self):
        """功能码+辅助码: 01 06 45 6B"""
        cmd = self.proto.build_command(1, 0x06, b"\x45")
        self.assertEqual(cmd, bytes([0x01, 0x06, 0x45, 0x6B]))

    def test_cmd_multi_data(self):
        """位置模式命令 (13 字节)"""
        data = struct.pack(">BHBIB?", 1, 1500, 0, 32000, 0, 0)
        cmd = self.proto.build_command(1, 0xFD, data)
        expected = bytes([
            0x01, 0xFD,
            0x01, 0x05, 0xDC, 0x00,
            0x00, 0x00, 0x7D, 0x00,
            0x00, 0x00,
            0x6B,
        ])
        self.assertEqual(cmd.hex(" ").upper(), expected.hex(" ").upper())

    def test_broadcast_addr(self):
        """广播地址 0x00"""
        cmd = self.proto.build_command(0, 0xFF, b"\x66")
        self.assertEqual(cmd, bytes([0x00, 0xFF, 0x66, 0x6B]))


class TestProtocolChecksum(unittest.TestCase):
    """测试校验码计算"""

    def test_fixed_6b(self):
        mock = MockSerial()
        proto = StepperProtocol(mock)
        self.assertEqual(proto.calc_checksum(bytes([0x01, 0x06, 0x45])), 0x6B)

    def test_xor(self):
        mock = MockSerial()
        proto = StepperProtocol(mock, checksum_mode=ChecksumMode.XOR)
        self.assertEqual(proto.calc_checksum(bytes([0x01, 0x06, 0x45])), 0x42)

    def test_xor_command(self):
        mock = MockSerial()
        proto = StepperProtocol(mock, checksum_mode=ChecksumMode.XOR)
        cmd = proto.build_command(1, 0x06, b"\x45")
        self.assertEqual(cmd, bytes([0x01, 0x06, 0x45, 0x42]))

    def test_crc8(self):
        mock = MockSerial()
        proto = StepperProtocol(mock, checksum_mode=ChecksumMode.CRC8)
        cmd = proto.build_command(1, 0x06, b"\x45")
        self.assertEqual(len(cmd), 4)
        self.assertNotEqual(cmd[-1], 0x6B)


class TestProtocolSendRecv(unittest.TestCase):
    """测试收发与响应解析"""

    def test_send_and_wait_ok(self):
        mock = MockSerial()
        proto, _, _ = make_proto(mock)
        mock.set_next_response(bytes([0x01, 0x36, 0x00, 0x00, 0x10, 0x00, 0x03, 0x6B]))
        result = proto.send_and_wait(1, 0x36)
        self.assertEqual(result, bytes([0x00, 0x00, 0x10, 0x00, 0x03]))

    def test_timeout(self):
        mock = MockSerial()
        proto, _, _ = make_proto(mock)
        with self.assertRaises(StepperTimeoutError):
            proto.send_and_wait(1, 0x36, timeout_s=0.01)

    def test_nak_param_error(self):
        mock = MockSerial()
        proto, _, _ = make_proto(mock)
        mock.set_next_response(bytes([0x01, 0x06, 0xE2, 0x6B]))
        with self.assertRaises(StepperNakError) as ctx:
            proto.send_and_wait(1, 0x06, b"\x45")
        self.assertEqual(ctx.exception.ret_code, 0xE2)

    def test_nak_format_error(self):
        mock = MockSerial()
        proto, _, _ = make_proto(mock)
        mock.set_next_response(bytes([0x01, 0xFD, 0xEE, 0x6B]))
        with self.assertRaises(StepperNakError) as ctx:
            proto.send_and_wait(1, 0xFD, b"\x00" * 10)
        self.assertEqual(ctx.exception.ret_code, 0xEE)

    def test_wrong_addr(self):
        mock = MockSerial()
        proto, _, _ = make_proto(mock)
        mock.set_next_response(bytes([0x02, 0x36, 0x02, 0x6B]))
        with self.assertRaises(StepperProtocolError):
            proto.send_and_wait(1, 0x36)

    def test_wrong_code(self):
        mock = MockSerial()
        proto, _, _ = make_proto(mock)
        mock.set_next_response(bytes([0x01, 0x37, 0x02, 0x6B]))
        with self.assertRaises(StepperProtocolError):
            proto.send_and_wait(1, 0x36)

    def test_checksum_error(self):
        mock = MockSerial()
        proto, _, _ = make_proto(mock)
        mock.set_next_response(bytes([0x01, 0x36, 0x02, 0x00]))  # 00 ≠ 6B
        with self.assertRaises(StepperChecksumError):
            proto.send_and_wait(1, 0x36)


# ════════════════════════════════════════════════════════════════════
# 设备层测试 — 命令字节与 C 例程对照
# ════════════════════════════════════════════════════════════════════

class TestTriggerCommands(unittest.TestCase):
    """触发动作命令"""

    def test_trigger_encoder_cal(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0x06))
        motor.trigger_encoder_calibration()
        self.assertEqual(mock.sent_hex, "01 06 45 6B")

    def test_reset_motor(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0x08))
        motor.reset_motor()
        self.assertEqual(mock.sent_hex, "01 08 97 6B")

    def test_reset_cur_pos_to_zero(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0x0A))
        motor.reset_cur_pos_to_zero()
        self.assertEqual(mock.sent_hex, "01 0A 6D 6B")

    def test_reset_clog_protection(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0x0E))
        motor.reset_clog_protection()
        self.assertEqual(mock.sent_hex, "01 0E 52 6B")

    def test_restore_factory(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0x0F))
        motor.restore_factory()
        self.assertEqual(mock.sent_hex, "01 0F 5F 6B")


class TestMotionCommands(unittest.TestCase):
    """运动控制命令"""

    def test_enable(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0xF3))
        motor.enable(True)
        self.assertEqual(mock.sent_hex, "01 F3 AB 01 00 6B")

    def test_disable(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0xF3))
        motor.enable(False)
        self.assertEqual(mock.sent_hex, "01 F3 AB 00 00 6B")

    def test_enable_with_sync(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0xF3))
        motor.enable(True, sync=True)
        self.assertEqual(mock.sent_hex, "01 F3 AB 01 01 6B")

    def test_vel_control(self):
        """速度模式: CW, 1000RPM, 加速度10 → C 例程对照"""
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0xF6))
        motor.vel_control(Direction.CW, 1000, 10)
        self.assertEqual(mock.sent_hex, "01 F6 00 03 E8 0A 00 6B")

    def test_vel_control_ccw(self):
        """速度模式: CCW, 1500RPM, 加速度10 → 协议文档例程"""
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0xF6))
        motor.vel_control(Direction.CCW, 1500, 10)
        self.assertEqual(mock.sent_hex, "01 F6 01 05 DC 0A 00 6B")

    def test_pos_control(self):
        """位置模式: CW, 1000RPM, acc0, 32000脉冲 → C 例程"""
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0xFD))
        motor.pos_control(Direction.CW, 1000, 0, 32000, RunMode.RELATIVE_TO_LAST_INPUT)
        self.assertEqual(mock.sent_hex, "01 FD 00 03 E8 00 00 00 7D 00 00 00 6B")

    def test_pos_control_ccw(self):
        """位置模式: CCW, 1500RPM, acc0, 32000脉冲 → 协议文档例程"""
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0xFD))
        motor.pos_control(Direction.CCW, 1500, 0, 32000)
        self.assertEqual(mock.sent_hex, "01 FD 01 05 DC 00 00 00 7D 00 00 00 6B")

    def test_qpos_params(self):
        """快速位置模式-设参: 800RPM, 100acc"""
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0xF1))
        motor.set_qpos_params(800, 100, RunMode.RELATIVE_TO_LAST_INPUT)
        self.assertEqual(mock.sent_hex, "01 F1 03 20 64 00 00 6B")

    def test_qpos_control(self):
        """快速位置模式-运动: +3200 脉冲"""
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0xFC))
        motor.qpos_control(3200)
        self.assertEqual(mock.sent_hex, "01 FC 00 00 0C 80 6B")

    def test_qpos_control_negative(self):
        """快速位置模式-运动: -3200 脉冲"""
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0xFC))
        motor.qpos_control(-3200)
        self.assertEqual(mock.sent_hex, "01 FC FF FF F3 80 6B")

    def test_stop_now(self):
        """立即停止"""
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0xFE))
        motor.stop_now()
        self.assertEqual(mock.sent_hex, "01 FE 98 00 6B")

    def test_sync_motion(self):
        """多机同步运动"""
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0xFF))
        motor.sync_motion()
        self.assertEqual(mock.sent_hex, "01 FF 66 6B")


class TestOriginCommands(unittest.TestCase):
    """原点回零命令"""

    def test_origin_set_zero_no_save(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0x93))
        motor.origin_set_zero(save=False)
        self.assertEqual(mock.sent_hex, "01 93 88 00 6B")

    def test_origin_set_zero_save(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0x93))
        motor.origin_set_zero(save=True)
        self.assertEqual(mock.sent_hex, "01 93 88 01 6B")

    def test_origin_trigger_return(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0x9A))
        motor.origin_trigger_return(HomeMode.COLLISION)
        self.assertEqual(mock.sent_hex, "01 9A 02 00 6B")

    def test_origin_interrupt(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0x9C))
        motor.origin_interrupt()
        self.assertEqual(mock.sent_hex, "01 9C 48 6B")


class TestReadSysParams(unittest.TestCase):
    """读取系统参数"""

    def test_read_position(self):
        _, motor, mock = make_proto()
        mock.set_next_response(bytes([0x01, 0x36, 0x00, 0x00, 0x01, 0x00, 0x00, 0x6B]))
        pos = motor.position
        self.assertAlmostEqual(pos, 360.0, places=1)
        self.assertEqual(mock.sent_hex, "01 36 6B")

    def test_read_velocity(self):
        _, motor, mock = make_proto()
        mock.set_next_response(bytes([0x01, 0x35, 0x00, 0x03, 0xE8, 0x6B]))
        vel = motor.velocity
        self.assertAlmostEqual(vel, 1000.0)
        self.assertEqual(mock.sent_hex, "01 35 6B")

    def test_read_status_flags(self):
        _, motor, mock = make_proto()
        mock.set_next_response(bytes([0x01, 0x3A, 0x03, 0x6B]))
        flags = motor.status_flags
        self.assertTrue(flags["enabled"])
        self.assertTrue(flags["position_reached"])
        self.assertEqual(mock.sent_hex, "01 3A 6B")

    def test_read_bus_voltage(self):
        _, motor, mock = make_proto()
        mock.set_next_response(bytes([0x01, 0x24, 0x2E, 0xE0, 0x6B]))
        v = motor.bus_voltage
        self.assertAlmostEqual(v, 12.0, places=1)
        self.assertEqual(mock.sent_hex, "01 24 6B")


class TestModifyDriveParams(unittest.TestCase):
    """读写驱动参数"""

    def test_modify_motor_id(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0xAE))
        motor.modify_motor_id(save=True, new_id=2)
        self.assertEqual(mock.sent_hex, "01 AE 4B 01 02 6B")

    def test_modify_ctrl_mode_open_loop(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0x46))
        motor.modify_ctrl_mode(save=True, closed_loop=False)
        self.assertEqual(mock.sent_hex, "01 46 69 01 00 6B")

    def test_modify_ctrl_mode_closed_loop(self):
        _, motor, mock = make_proto()
        mock.set_next_response(_ack(1, 0x46))
        motor.modify_ctrl_mode(save=True, closed_loop=True)
        self.assertEqual(mock.sent_hex, "01 46 69 01 01 6B")


class TestReadAllParams(unittest.TestCase):
    """读取所有驱动参数"""

    def test_read_system_state(self):
        _, motor, mock = make_proto()
        raw_resp = bytes([
            0x01, 0x43, 0x1F, 0x09,
            0x5C, 0x67, 0x00, 0x03, 0x43, 0xEB,
            0x00, 0x00, 0x01, 0x00, 0x00,
            0x00, 0x00, 0x00,
            0x00, 0x00, 0x01, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x08,
            0x03, 0x03, 0x6B,
        ])
        mock.set_next_response(raw_resp)
        state = motor.read_system_state()
        self.assertEqual(mock.sent_hex, "01 43 7A 6B")
        self.assertIn("bus_voltage_mv", state)

    def test_read_motor_config(self):
        _, motor, mock = make_proto()
        raw_resp = bytes([
            0x01, 0x42, 0x21, 0x15,
            0x32, 0x02, 0x02, 0x02, 0x00,
            0x10, 0x01, 0x00,
            0x04, 0xB0, 0x0C, 0x80, 0x0F, 0xA0,
            0x05, 0x07, 0x01, 0x00, 0x01, 0x01,
            0x00, 0x08, 0x0B, 0xB8, 0x07, 0xD0,
            0x00, 0x08,
            0x6B,
        ])
        mock.set_next_response(raw_resp)
        cfg = motor.read_motor_config()
        self.assertEqual(mock.sent_hex, "01 42 6C 6B")
        self.assertEqual(cfg.get("microstep"), 16)
        self.assertEqual(cfg.get("baudrate"), 115200)


# ════════════════════════════════════════════════════════════════════
# 多电机命令测试
# ════════════════════════════════════════════════════════════════════

class TestMultiMotorCommand(unittest.TestCase):
    """多电机命令 — C 例程对照"""

    def test_build_multi_pos_control(self):
        """多电机位置模式命令 — C 例程 4 电机对照"""
        builder = MultiMotorCommandBuilder()
        builder.add_pos_control(1, 0, 1000, 0, 3200, 0, 0)
        builder.add_pos_control(2, 1, 400, 0, 3200, 0, 0)
        builder.add_pos_control(3, 0, 2000, 0, 32000, 0, 0)
        builder.add_pos_control(4, 0, 1000, 0, 64000, 0, 0)
        cmd = builder.build()
        self.assertEqual(cmd[0], 0x00)
        self.assertEqual(cmd[1], 0xAA)
        self.assertEqual(cmd[-1], 0x6B)
        self.assertIn(bytes([1, 0xFD]), cmd[4:-1])
        self.assertIn(bytes([2, 0xFD]), cmd[4:-1])
        self.assertIn(bytes([3, 0xFD]), cmd[4:-1])
        self.assertIn(bytes([4, 0xFD]), cmd[4:-1])


class TestMultiMotorBuilder(unittest.TestCase):
    """MultiMotorCommandBuilder 各 add_* 方法"""

    def test_add_enable(self):
        builder = MultiMotorCommandBuilder()
        builder.add_enable(1, True)
        cmd = builder.build()
        self.assertIn(bytes([0xF3, 0xAB, 0x01]), cmd)

    def test_add_stop_now(self):
        builder = MultiMotorCommandBuilder()
        builder.add_stop_now(1)
        cmd = builder.build()
        self.assertIn(bytes([0xFE, 0x98]), cmd)

    def test_add_origin_set_zero(self):
        builder = MultiMotorCommandBuilder()
        builder.add_origin_set_zero(1, save=True)
        cmd = builder.build()
        self.assertIn(bytes([0x93, 0x88, 0x01]), cmd)

    def test_add_sync_motion(self):
        builder = MultiMotorCommandBuilder()
        builder.add_sync_motion(1)
        cmd = builder.build()
        self.assertIn(bytes([0xFF, 0x66, 0x6B]), cmd)

    def test_clear(self):
        builder = MultiMotorCommandBuilder()
        builder.add_enable(1, True)
        self.assertEqual(len(builder), 1)
        builder.clear()
        self.assertEqual(len(builder), 0)


# ════════════════════════════════════════════════════════════════════
# 状态标志解析测试
# ════════════════════════════════════════════════════════════════════

class TestStatusFlagParsing(unittest.TestCase):
    """MotorStatusFlag / HomeStatusFlag 解析"""

    def test_motor_all_clear(self):
        d = MotorStatusFlag.decode(0x00)
        self.assertFalse(d["enabled"])

    def test_motor_enabled(self):
        d = MotorStatusFlag.decode(0x01)
        self.assertTrue(d["enabled"])

    def test_motor_reached(self):
        d = MotorStatusFlag.decode(0x02)
        self.assertTrue(d["position_reached"])

    def test_motor_stall(self):
        d = MotorStatusFlag.decode(0x0C)
        self.assertTrue(d["stall_warn"])
        self.assertTrue(d["stall_protect"])

    def test_motor_limit(self):
        d = MotorStatusFlag.decode(0x30)
        self.assertTrue(d["left_limit"])
        self.assertTrue(d["right_limit"])

    def test_home_ready(self):
        d = HomeStatusFlag.decode(0x03)
        self.assertTrue(d["encoder_ready"])
        self.assertTrue(d["calibrated"])

    def test_home_homing(self):
        self.assertEqual(HomeStatusFlag.home_state(0x04), "homing")

    def test_home_failed(self):
        self.assertEqual(HomeStatusFlag.home_state(0x08), "failed")

    def test_home_success(self):
        self.assertEqual(HomeStatusFlag.home_state(0x00), "success")


# ════════════════════════════════════════════════════════════════════
# 异常处理测试
# ════════════════════════════════════════════════════════════════════

class TestExceptions(unittest.TestCase):
    """异常类"""

    def test_timeout_msg(self):
        e = StepperTimeoutError(1, 0x36, 0.5)
        self.assertIn("01", str(e))

    def test_nak_msg(self):
        e = StepperNakError(1, 0x06, 0xE2, bytes([0x01, 0x06, 0xE2, 0x6B]))
        self.assertIn("E2", str(e))

    def test_checksum_msg(self):
        e = StepperChecksumError(bytes([0x01, 0x36, 0x02, 0x00]), 0x6B, 0x00)
        self.assertIn("6B", str(e))


if __name__ == "__main__":
    unittest.main(verbosity=2)
