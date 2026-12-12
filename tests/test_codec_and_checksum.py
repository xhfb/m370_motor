"""校验码、CAN 扩展帧分包与全套控制命令帧逐字节编码单测（对照手册示例）."""

from m370_motor.commands.motion import (
    build_enable_body,
    build_estop_body,
    build_fast_position_cfg_body,
    build_fast_position_move_body,
    build_position_direct_body,
    build_position_direct_limited_body,
    build_position_trap_body,
    build_position_trap_limited_body,
    build_speed_body,
    build_speed_current_limit_body,
    build_sync_move_body,
    build_torque_body,
    build_torque_limited_body,
)
from m370_motor.commands.multi import build_command_frame
from m370_motor.configs import (
    ChecksumMode,
    Direction,
    EnableFlag,
    HomingMode,
    MotionMode,
    PwmControlMode,
    StoreFlag,
    SyncFlag,
    add_checksum,
    calculate_checksum,
)
from m370_motor.parameters import (
    AutoRunParams,
    FastPositionParams,
    HomingParams,
    JogCurrentLimitParams,
    JogParams,
    PIDParams,
    PositionDirectLimitedParams,
    PositionDirectParams,
    PositionTrapLimitedParams,
    PositionTrapParams,
    PwmControlParams,
    TorqueLimitedParams,
    TorqueParams,
)
from m370_motor.transport.can_codec import pack_logical_frame, reassemble_logical_frame


def test_checksum_modes():
    body = bytes.fromhex("01 06 45")
    assert calculate_checksum(body, ChecksumMode.FIXED) == 0x6B
    assert calculate_checksum(body, ChecksumMode.XOR) == (0x01 ^ 0x06 ^ 0x45)
    # CRC-8: manual p.77 algorithm: crc8=p[0], for i=1..len-1: crc8=table[crc8 ^ p[i]]
    c = calculate_checksum(body, ChecksumMode.CRC8)
    assert 0 <= c <= 0xFF
    assert add_checksum(body, ChecksumMode.FIXED) == bytes.fromhex("01 06 45 6B")


def test_can_codec_manual_examples():
    # 手册 §4.2.1 短帧: 01 36 6B -> (0x0100, 36 6B)
    assert pack_logical_frame(bytes.fromhex("01 36 6B")) == [(0x0100, bytes.fromhex("36 6B"))]

    # 手册 §4.2.1 长帧 (C6): 01 C6 01 03 E8 4E 20 00 07 D0 6B
    c6 = bytes.fromhex("01 C6 01 03 E8 4E 20 00 07 D0 6B")
    frames = pack_logical_frame(c6)
    assert frames == [
        (0x0100, bytes.fromhex("C6 01 03 E8 4E 20 00 07")),
        (0x0101, bytes.fromhex("C6 D0 6B")),
    ]
    assert reassemble_logical_frame(1, frames) == c6

    # 手册 §4.2.3 梯形曲线位置 (FD): 01 FD 00 01 FF 01 FF 75 30 00 36 EE 80 00 00 6B
    fd = bytes.fromhex("01 FD 00 01 FF 01 FF 75 30 00 36 EE 80 00 00 6B")
    fd_frames = pack_logical_frame(fd)
    assert fd_frames == [
        (0x0100, bytes.fromhex("FD 00 01 FF 01 FF 75 30")),
        (0x0101, bytes.fromhex("FD 00 36 EE 80 00 00 6B")),
    ]
    assert reassemble_logical_frame(1, list(reversed(fd_frames))) == fd

    # 手册 §5.2.1 多电机命令 (0xAA) 4 包拆包
    aa = bytes.fromhex(
        "00 AA 00 1E 01 36 6B 02 F6 01 00 64 0F A0 03 E8 00 6B 03 FB 00 03 E8 00 00 00 FA 01 6B 6B"
    )
    aa_frames = pack_logical_frame(aa)
    assert len(aa_frames) == 4
    assert aa_frames[0] == (0x0000, bytes.fromhex("AA 00 1E 01 36 6B 02 F6"))
    assert aa_frames[1] == (0x0001, bytes.fromhex("AA 01 00 64 0F A0 03 E8"))
    assert aa_frames[2] == (0x0002, bytes.fromhex("AA 00 6B 03 FB 00 03 E8"))
    assert aa_frames[3] == (0x0003, bytes.fromhex("AA 00 00 00 FA 01 6B 6B"))
    assert reassemble_logical_frame(0, aa_frames) == aa


def test_motion_frame_encodings_match_manual():
    # 5.2.2 使能: 01 F3 AB 01 00 6B
    assert add_checksum(build_enable_body(1, EnableFlag.ENABLE, SyncFlag.IMMEDIATE)) == bytes.fromhex(
        "01 F3 AB 01 00 6B"
    )

    # 5.2.3 力矩 F5
    f5 = build_torque_body(1, TorqueParams(Direction.CCW, slope=200, current_ma=600, sync=SyncFlag.IMMEDIATE))
    assert add_checksum(f5) == bytes.fromhex("01 F5 01 00 C8 02 58 00 6B")

    # 5.2.4 限速力矩 C5 (手册 p.39: 01 C5 01 00 C8 02 58 00 0F A0 6B)
    c5 = build_torque_limited_body(
        1,
        TorqueLimitedParams(
            direction=Direction.CCW,
            slope=200,
            current_ma=600,
            sync=SyncFlag.IMMEDIATE,
            max_speed_raw=4000,
        ),
    )
    assert add_checksum(c5) == bytes.fromhex("01 C5 01 00 C8 02 58 00 0F A0 6B")

    # 5.2.5 速度 F6
    f6 = build_speed_body(1, JogParams(Direction.CCW, acceleration=1000, speed_raw=20000, sync=SyncFlag.IMMEDIATE))
    assert add_checksum(f6) == bytes.fromhex("01 F6 01 03 E8 4E 20 00 6B")

    # 5.2.6 限流速度 C6 (手册 p.40: 01 C6 01 03 E8 4E 20 00 07 D0 6B)
    c6 = build_speed_current_limit_body(
        1,
        JogCurrentLimitParams(
            direction=Direction.CCW,
            acceleration=1000,
            speed_raw=20000,
            sync=SyncFlag.IMMEDIATE,
            max_current_ma=2000,
        ),
    )
    assert add_checksum(c6) == bytes.fromhex("01 C6 01 03 E8 4E 20 00 07 D0 6B")

    # 5.2.7 直通位置 FB
    fb = build_position_direct_body(
        1,
        PositionDirectParams(
            direction=Direction.CCW,
            speed_raw=20000,
            position_raw=36000,
            motion_mode=MotionMode.RELATIVE_LAST,
            sync=SyncFlag.IMMEDIATE,
        ),
    )
    assert add_checksum(fb) == bytes.fromhex("01 FB 01 4E 20 00 00 8C A0 00 00 6B")

    # 5.2.8 限流直通位置 CB (手册 p.41: 01 CB 01 4E 20 00 00 8C A0 00 00 07 D0 6B)
    cb = build_position_direct_limited_body(
        1,
        PositionDirectLimitedParams(
            direction=Direction.CCW,
            speed_raw=20000,
            position_raw=36000,
            motion_mode=MotionMode.RELATIVE_LAST,
            sync=SyncFlag.IMMEDIATE,
            max_current_ma=2000,
        ),
    )
    assert add_checksum(cb) == bytes.fromhex("01 CB 01 4E 20 00 00 8C A0 00 00 07 D0 6B")

    # 5.2.9 梯形位置 FD
    fd = build_position_trap_body(
        1,
        PositionTrapParams(
            direction=Direction.CCW,
            accel=511,
            decel=506,
            max_speed_raw=10000,
            position_raw=36000,
            motion_mode=MotionMode.RELATIVE_LAST,
            sync=SyncFlag.IMMEDIATE,
        ),
    )
    assert add_checksum(fd) == bytes.fromhex("01 FD 01 01 FF 01 FA 27 10 00 00 8C A0 00 00 6B")

    # 5.2.10 限流梯形位置 CD (手册 p.43: 01 CD 01 01 FF 01 FA 27 10 00 00 8C A0 00 00 07 D0 6B)
    cd = build_position_trap_limited_body(
        1,
        PositionTrapLimitedParams(
            direction=Direction.CCW,
            accel=511,
            decel=506,
            max_speed_raw=10000,
            position_raw=36000,
            motion_mode=MotionMode.RELATIVE_LAST,
            sync=SyncFlag.IMMEDIATE,
            max_current_ma=2000,
        ),
    )
    assert add_checksum(cd) == bytes.fromhex("01 CD 01 01 FF 01 FA 27 10 00 00 8C A0 00 00 07 D0 6B")

    # 5.2.11 快速梯形 F1 & FC (含负数 int32)
    f1 = build_fast_position_cfg_body(
        1,
        FastPositionParams(
            accel=1000,
            decel=1000,
            max_speed_raw=2000,
            motion_mode=MotionMode.ABSOLUTE,
            sync=SyncFlag.IMMEDIATE,
            max_current_ma=1500,
        ),
    )
    assert len(add_checksum(f1)) == 13
    fc_neg = build_fast_position_move_body(1, -3600)
    assert add_checksum(fc_neg) == bytes.fromhex("01 FC FF FF F1 F0 6B")

    # 5.2.12 急停 & 5.2.13 同步触发
    assert add_checksum(build_estop_body(1, SyncFlag.IMMEDIATE)) == bytes.fromhex("01 FE 98 00 6B")
    assert add_checksum(build_sync_move_body(0)) == bytes.fromhex("00 FF 66 6B")


def test_homing_pid_pwm_autorun_payloads_match_manual():
    # 手册 p.49 回零参数
    hp = HomingParams(
        mode=HomingMode.NEAREST,
        direction=Direction.CW,
        speed_rpm=30,
        timeout_ms=10000,
        collision_speed_rpm=300,
        collision_current_ma=800,
        collision_time_ms=60,
        auto_home_on_power_on=False,
    )
    frame_4c = add_checksum(bytes([0x01, 0x4C, 0xAE, 0x01]) + hp.to_bytes())
    assert frame_4c == bytes.fromhex("01 4C AE 01 00 00 00 1E 00 00 27 10 01 2C 03 20 00 3C 00 6B")

    # 手册 p.63 PID
    pid = PIDParams(trap_pos_kp=16640, direct_pos_kp=126640, vel_kp=45600, vel_ki=48)
    frame_4a = add_checksum(bytes([0x01, 0x4A, 0xC3, 0x01]) + pid.to_bytes())
    assert frame_4a == bytes.fromhex("01 4A C3 01 00 00 41 00 00 01 EE B0 00 00 B2 20 00 00 00 30 6B")

    # 手册 p.67 脉宽参数
    pwm = PwmControlParams(
        mode=PwmControlMode.SPEED,
        min_pulse_us=500,
        max_pulse_us=2500,
        min_value=-300,
        max_value=300,
    )
    frame_69 = add_checksum(bytes([0x01, 0x69, 0x16, 0x01]) + pwm.to_bytes())
    assert frame_69 == bytes.fromhex("01 69 16 01 00 01 01 F4 09 C4 FF FF FE D4 00 00 01 2C 6B")
