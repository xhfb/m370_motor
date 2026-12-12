"""协议响应解析器单测（基于手册原始十六进制示例）."""

from m370_motor.configs import (
    BaudRate,
    CanRate,
    ChecksumMode,
    DirLevel,
    Direction,
    EnableLevel,
    HomingMode,
    PulsePortMode,
    PwmControlMode,
    ResponseMode,
    SerialPortMode,
    StallProtect,
)
from m370_motor.parameters import (
    ConfigParams,
    HomingParams,
    HomingStatus,
    IOStatus,
    MotorStatus,
    PIDParams,
    PwmControlParams,
    SystemStatusParams,
    VersionParams,
)


def test_parse_system_status_0x43_manual_example():
    # 手册 p.70 示例
    raw = bytes.fromhex(
        "01 43 25 0C 5C 67 00 00 00 03 30 B5 30 B5 "
        "01 00 00 0E 10 00 00 00 00 00 00 0E 10 01 00 00 00 02 00 22 03 03 6B"
    )
    assert len(raw) == 37
    st = SystemStatusParams.from_bytes(raw[2:-1])
    assert st.bus_voltage_mv == 23655
    assert st.bus_current_ma == 0
    assert st.phase_current_ma == 3
    assert st.encoder_raw == 12469
    assert st.encoder_calibrated == 12469
    assert st.target_position_deg == -360.0
    assert st.realtime_speed_rpm == 0.0
    assert st.realtime_position_deg == 360.0
    assert st.position_error_deg == -0.02
    assert st.temperature_c == 34
    assert st.homing_status.encoder_ready is True
    assert st.homing_status.calibrated is True
    assert st.homing_status.is_success is True
    assert st.motor_status.enabled is True
    assert st.motor_status.in_position is True


def test_parse_and_roundtrip_config_0x42_manual_example():
    # 手册 p.74 示例
    raw = bytes.fromhex(
        "01 42 25 18 00 00 01 02 02 00 10 00 00 00 00 00 "
        "07 D0 0B B8 03 E8 05 07 00 01 00 01 00 02 03 E8 07 D0 00 08 6B"
    )
    assert len(raw) == 37
    cfg = ConfigParams.from_bytes(raw[2:-1])
    assert cfg.lock_button is False
    assert cfg.pulse_port_mode == PulsePortMode.PUL_ENA
    assert cfg.serial_port_mode == SerialPortMode.UART_FUN
    assert cfg.en_level == EnableLevel.HOLD
    assert cfg.dir_level == DirLevel.CW
    assert cfg.microstep == 16
    assert cfg.max_current_ma == 2000
    assert cfg.max_speed_rpm == 3000
    assert cfg.current_loop_bw == 1000
    assert cfg.uart_baud == BaudRate.BAUD_115200
    assert cfg.can_rate == CanRate.CAN_500K
    assert cfg.checksum_mode == ChecksumMode.FIXED
    assert cfg.response_mode == ResponseMode.RECEIVE
    assert cfg.stall_protect == StallProtect.ENABLE
    assert cfg.stall_speed_rpm == 2
    assert cfg.stall_current_ma == 1000
    assert cfg.stall_time_ms == 2000
    assert cfg.position_window_deg == 0.8
    # 往返序列化与原始 32 字节配置体逐字节完全一致
    assert cfg.to_bytes() == raw[4:-1]


def test_parse_version_0x1f():
    # 手册示例: FW=100 (0x0064 -> V1.0.0), HW_Series=3 (M370), HW_Type=0, HW_Ver=0x0A (V1.0)
    raw = bytes.fromhex("01 1F 00 64 30 0A 6B")
    ver = VersionParams.from_bytes(raw[2:-1])
    assert ver.firmware_version_str == "V1.0.0"
    assert ver.hardware_series_str == "M370"
    assert ver.hardware_version_str == "V1.0"

    # 实机 M370_V1.0 抓包: 0x3010 (BCD 0x10 -> V1.0)
    raw_hw = bytes.fromhex("01 1F 00 64 30 10 6B")
    ver_hw = VersionParams.from_bytes(raw_hw[2:-1])
    assert ver_hw.hardware_series_str == "M370"
    assert ver_hw.hardware_version_str == "V1.0"


def test_parse_homing_params_and_flags():
    # 手册 p.50 示例
    raw = bytes.fromhex("01 22 00 00 00 1E 00 00 27 10 01 2C 03 20 00 3C 00 6B")
    hp = HomingParams.from_bytes(raw[2:-1])
    assert hp.mode == HomingMode.NEAREST
    assert hp.direction == Direction.CW
    assert hp.speed_rpm == 30
    assert hp.timeout_ms == 10000
    assert hp.collision_speed_rpm == 300
    assert hp.collision_current_ma == 800
    assert hp.collision_time_ms == 60
    assert hp.auto_home_on_power_on is False
    assert hp.to_bytes() == raw[2:-1]

    hs = HomingStatus.from_byte(0x03)
    assert hs.encoder_ready and hs.calibrated and not hs.homing_in_progress and hs.is_success

    ms = MotorStatus.from_byte(0x03)
    assert ms.enabled and ms.in_position and not ms.stall_protected

    io = IOStatus.from_byte(0x35)  # bit0=1, bit2=1, bit4=1, bit5=1
    assert io.en_pin and io.stp_pin and io.dir_pin and io.dir_output_mode


def test_parse_pid_and_pwm():
    pid_raw = bytes.fromhex("01 21 00 00 41 00 00 01 EE B0 00 00 B2 20 00 00 00 30 6B")
    assert len(pid_raw) == 19
    pid = PIDParams.from_bytes(pid_raw[2:-1])
    assert (pid.trap_pos_kp, pid.direct_pos_kp, pid.vel_kp, pid.vel_ki) == (16640, 126640, 45600, 48)

    pwm_raw = bytes.fromhex("01 4D 00 01 01 F4 09 C4 FF FF FE D4 00 00 01 2C 6B")
    assert len(pwm_raw) == 17
    pwm = PwmControlParams.from_bytes(pwm_raw[2:-1])
    assert pwm.mode == PwmControlMode.SPEED
    assert pwm.min_pulse_us == 500
    assert pwm.max_pulse_us == 2500
    assert pwm.min_value == -300
    assert pwm.max_value == 300
