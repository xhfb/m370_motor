"""串口 Transport、设备构造与多机共享总线单测（无硬件）."""

from unittest.mock import MagicMock

import pytest
from serial import Serial

from m370_motor import (
    ChecksumMode,
    DeviceParams,
    Direction,
    M370Device,
    MotionMode,
    SerialTransport,
    TransportError,
)


def _mock_serial(response: bytes) -> MagicMock:
    ser = MagicMock(spec=Serial)
    ser.timeout = 0.1
    ser.in_waiting = 0
    ser.is_open = True
    data = list(response)

    def read(n=1):
        out = bytearray()
        for _ in range(n):
            if not data:
                break
            out.append(data.pop(0))
        return bytes(out)

    ser.read.side_effect = read
    return ser


def test_serial_transport_skips_junk_and_verifies_checksum():
    ser = _mock_serial(bytes.fromhex("AA BB 01 F3 02 6B"))
    tr = SerialTransport(ser)
    out = tr.request(bytes.fromhex("01 F3 AB 01 00 6B"), expected_len=4)
    assert out == bytes.fromhex("01 F3 02 6B")
    ser.write.assert_called_once()


def test_serial_transport_bad_checksum_raises():
    ser = _mock_serial(bytes.fromhex("01 F3 02 99"))
    tr = SerialTransport(ser)
    with pytest.raises(TransportError, match="校验码不匹配"):
        tr.request(bytes.fromhex("01 F3 AB 01 00 6B"), expected_len=4)


def test_serial_transport_dynamic_read():
    resp = bytes.fromhex(
        "01 43 25 0C 5C 67 00 00 00 03 30 B5 30 B5 "
        "01 00 00 0E 10 00 00 00 00 00 00 0E 10 01 00 00 00 02 00 22 03 03 6B"
    )
    # 模拟残留的广播同步应答帧 01 FF 02 6B 在前，验证双字节头扫描免疫串帧
    ser = _mock_serial(bytes.fromhex("01 FF 02 6B") + resp)
    tr = SerialTransport(ser)
    out = tr.request_dynamic(bytes.fromhex("01 43 7A 6B"), length_index=2)
    assert out == resp


def test_m370device_accepts_serial_and_shared_transport():
    ver_resp = bytes.fromhex("01 1F 00 64 30 0A 6B")
    ser = _mock_serial(ver_resp)
    m1 = M370Device(ser, address=1, auto_test=True)
    assert isinstance(m1.transport, SerialTransport)
    assert m1.device_params.serial_connection is ser
    assert m1.version is not None
    assert m1.version.firmware_version_str == "V1.0.0"

    # 多机共享同一 Transport
    tr = SerialTransport(_mock_serial(b""))
    d1 = M370Device(tr, address=1, auto_test=False)
    d2 = M370Device(tr, address=2, auto_test=False)
    assert d1.bus is d2.bus
    assert d1.address == 1 and d2.address == 2


def test_broadcast_get_id_any_addr():
    ser = _mock_serial(bytes.fromhex("05 15 05 6B"))
    found = M370Device.broadcast_get_id(ser)
    assert found == 5


def test_multi_motor_frame_building():
    # 实机确认: 0xAA 中 ID=1 回复的是其自身子帧功能码 (01 F6 02 6B)
    tr = SerialTransport(_mock_serial(bytes.fromhex("01 F6 02 6B")))
    m1 = M370Device(tr, address=1, auto_test=False)
    m2 = M370Device(tr, address=2, auto_test=False)

    f1 = m1.build_speed_frame(-150.0, acceleration=1000)
    f2 = m2.build_position_frame(360.0, speed_rpm=200.0, mode="direct", motion_mode=MotionMode.ABSOLUTE)
    assert f1 == bytes.fromhex("01 F6 01 03 E8 05 DC 00 6B")
    assert f2 == bytes.fromhex("02 FB 00 07 D0 00 00 0E 10 01 00 6B")

    ok = M370Device.multi_motor(tr, [f1, f2], expect_ack=True)
    assert ok is True
    sent = tr.serial.write.call_args[0][0]
    expected_total = 5 + len(f1) + len(f2)
    assert sent[:4] == bytes([0x00, 0xAA, (expected_total >> 8) & 0xFF, expected_total & 0xFF])
    assert sent[-1] == 0x6B


def test_signed_auto_direction_helpers():
    tr = SerialTransport(_mock_serial(bytes.fromhex("01 F6 02 6B")))
    m1 = M370Device(tr, address=1, auto_test=False)
    assert m1.jog(-120.0, acceleration=500) is True
    sent = tr.serial.write.call_args[0][0]
    assert sent == bytes.fromhex("01 F6 01 01 F4 04 B0 00 6B")
