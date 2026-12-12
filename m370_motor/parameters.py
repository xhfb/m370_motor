"""ZDT M370 命令与响应数据结构."""

from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Any, Optional, TYPE_CHECKING

from .configs import (
    Address,
    BaudRate,
    CanRate,
    ChecksumMode,
    DirLevel,
    Direction,
    EnableLevel,
    HardwareSeries,
    HomingMode,
    MotionMode,
    PulsePortMode,
    PwmControlMode,
    ResponseMode,
    SerialPortMode,
    StallProtect,
    StoreFlag,
    SyncFlag,
)
from .units import (
    error_raw_to_deg,
    normalize_microstep,
    raw_to_deg,
    signed_error_deg,
    signed_from_sign_byte,
    signed_position_deg,
    signed_speed_rpm,
    speed_raw_to_rpm,
)

if TYPE_CHECKING:
    from serial import Serial
    from .transport.base import Transport

MAX_SPEED_RPM: float = 3000.0
MAX_SPEED_RAW: int = 30000  # 0x7530 (0.1 RPM)
MAX_CURRENT_MA: int = 5000  # 0x1388 (协议字段上限; M370 硬件推荐 <= 3000 mA)
MAX_ACCEL_RPM_S: int = 65535


@dataclass
class DeviceParams:
    """设备通信上下文（多台电机可共享同一个 Transport 实例）."""

    transport: Any  # Transport 实例 (SerialTransport / CanTransport)
    address: Address = field(default_factory=lambda: Address(Address.DEFAULT))
    checksum_mode: ChecksumMode = ChecksumMode.FIXED
    delay: float = 0.0
    timeout: Optional[float] = None

    def __post_init__(self) -> None:
        if not isinstance(self.address, Address):
            self.address = Address(int(self.address))

    @property
    def serial_connection(self) -> Optional["Serial"]:
        """若底层为 SerialTransport，则返回其 pyserial.Serial 对象，否则返回 None."""
        return getattr(self.transport, "serial", None)


# ============================================================================
# 运动控制参数
# ============================================================================


@dataclass
class TorqueParams:
    """力矩模式参数 (0xF5)."""

    direction: Direction = Direction.CW
    slope: int = 1000  # mA/s, 0..65535
    current_ma: int = 0  # mA, 0..5000
    sync: SyncFlag = SyncFlag.IMMEDIATE

    def __post_init__(self) -> None:
        if not 0 <= self.slope <= 65535:
            raise ValueError(f"斜率超出范围 (0-65535 mA/s): {self.slope}")
        if not 0 <= self.current_ma <= MAX_CURRENT_MA:
            raise ValueError(f"电流超出范围 (0-{MAX_CURRENT_MA} mA): {self.current_ma}")


@dataclass
class TorqueLimitedParams(TorqueParams):
    """力矩模式限速参数 (0xC5)."""

    max_speed_raw: int = 1000  # 0.1 RPM, 0..30000

    def __post_init__(self) -> None:
        super().__post_init__()
        if not 0 <= self.max_speed_raw <= MAX_SPEED_RAW:
            raise ValueError(f"最大速度原始值超出范围 (0-{MAX_SPEED_RAW}): {self.max_speed_raw}")


@dataclass
class JogParams:
    """速度模式参数 (0xF6)."""

    direction: Direction = Direction.CW
    acceleration: int = 1000  # RPM/s, 0..65535
    speed_raw: int = 0  # 0.1 RPM, 0..30000
    sync: SyncFlag = SyncFlag.IMMEDIATE

    def __post_init__(self) -> None:
        if not 0 <= self.acceleration <= MAX_ACCEL_RPM_S:
            raise ValueError(f"加速度超出范围 (0-{MAX_ACCEL_RPM_S} RPM/s): {self.acceleration}")
        if not 0 <= self.speed_raw <= MAX_SPEED_RAW:
            raise ValueError(f"速度原始值超出范围 (0-{MAX_SPEED_RAW}): {self.speed_raw}")


@dataclass
class JogCurrentLimitParams(JogParams):
    """速度模式限电流参数 (0xC6)."""

    max_current_ma: int = 2000  # mA, 0..5000

    def __post_init__(self) -> None:
        super().__post_init__()
        if not 0 <= self.max_current_ma <= MAX_CURRENT_MA:
            raise ValueError(f"最大电流超出范围 (0-{MAX_CURRENT_MA} mA): {self.max_current_ma}")


@dataclass
class PositionDirectParams:
    """直通限速位置模式参数 (0xFB)."""

    direction: Direction = Direction.CW
    speed_raw: int = 1000  # 0.1 RPM, 0..30000
    position_raw: int = 0  # 0.1°, 0..0xFFFFFFFF
    motion_mode: MotionMode = MotionMode.RELATIVE_LAST
    sync: SyncFlag = SyncFlag.IMMEDIATE

    def __post_init__(self) -> None:
        if not 0 <= self.speed_raw <= MAX_SPEED_RAW:
            raise ValueError(f"速度原始值超出范围 (0-{MAX_SPEED_RAW}): {self.speed_raw}")
        if not 0 <= self.position_raw <= 0xFFFFFFFF:
            raise ValueError(f"位置原始值超出范围: {self.position_raw}")


@dataclass
class PositionDirectLimitedParams(PositionDirectParams):
    """直通限速位置模式限电流参数 (0xCB)."""

    max_current_ma: int = 2000  # mA, 0..5000

    def __post_init__(self) -> None:
        super().__post_init__()
        if not 0 <= self.max_current_ma <= MAX_CURRENT_MA:
            raise ValueError(f"最大电流超出范围 (0-{MAX_CURRENT_MA} mA): {self.max_current_ma}")


@dataclass
class PositionTrapParams:
    """梯形曲线加减速位置模式参数 (0xFD)."""

    direction: Direction = Direction.CW
    accel: int = 1000  # RPM/s, 0..65535
    decel: int = 1000  # RPM/s, 0..65535
    max_speed_raw: int = 1000  # 0.1 RPM, 0..30000
    position_raw: int = 0  # 0.1°, 0..0xFFFFFFFF
    motion_mode: MotionMode = MotionMode.RELATIVE_LAST
    sync: SyncFlag = SyncFlag.IMMEDIATE

    def __post_init__(self) -> None:
        if not 0 <= self.accel <= MAX_ACCEL_RPM_S:
            raise ValueError(f"加速加速度超出范围: {self.accel}")
        if not 0 <= self.decel <= MAX_ACCEL_RPM_S:
            raise ValueError(f"减速加速度超出范围: {self.decel}")
        if not 0 <= self.max_speed_raw <= MAX_SPEED_RAW:
            raise ValueError(f"最大速度原始值超出范围: {self.max_speed_raw}")
        if not 0 <= self.position_raw <= 0xFFFFFFFF:
            raise ValueError(f"位置原始值超出范围: {self.position_raw}")


@dataclass
class PositionTrapLimitedParams(PositionTrapParams):
    """梯形曲线加减速位置模式限电流参数 (0xCD)."""

    max_current_ma: int = 2000  # mA, 0..5000

    def __post_init__(self) -> None:
        super().__post_init__()
        if not 0 <= self.max_current_ma <= MAX_CURRENT_MA:
            raise ValueError(f"最大电流超出范围 (0-{MAX_CURRENT_MA} mA): {self.max_current_ma}")


@dataclass
class FastPositionParams:
    """快速梯形曲线位置模式设参 (0xF1)."""

    accel: int = 1000  # RPM/s, 0..65535
    decel: int = 1000  # RPM/s, 0..65535
    max_speed_raw: int = 1000  # 0.1 RPM, 0..30000
    motion_mode: MotionMode = MotionMode.ABSOLUTE
    sync: SyncFlag = SyncFlag.IMMEDIATE
    max_current_ma: int = 2000  # mA, 0..5000

    def __post_init__(self) -> None:
        if not 0 <= self.accel <= MAX_ACCEL_RPM_S:
            raise ValueError(f"加速加速度超出范围: {self.accel}")
        if not 0 <= self.decel <= MAX_ACCEL_RPM_S:
            raise ValueError(f"减速加速度超出范围: {self.decel}")
        if not 0 <= self.max_speed_raw <= MAX_SPEED_RAW:
            raise ValueError(f"最大速度原始值超出范围: {self.max_speed_raw}")
        if not 0 <= self.max_current_ma <= MAX_CURRENT_MA:
            raise ValueError(f"最大电流超出范围: {self.max_current_ma}")


# ============================================================================
# 回零与状态数据结构
# ============================================================================


@dataclass
class HomingParams:
    """原点回零参数 (0x22 / 0x4C)."""

    mode: HomingMode = HomingMode.NEAREST
    direction: Direction = Direction.CW
    speed_rpm: int = 30  # 0..3000 RPM
    timeout_ms: int = 10000  # ms, uint32
    collision_speed_rpm: int = 300  # 0..3000 RPM
    collision_current_ma: int = 800  # 0..5000 mA
    collision_time_ms: int = 60  # 0..65535 ms
    auto_home_on_power_on: bool = False  # O_POT_En

    def __post_init__(self) -> None:
        if not 0 <= self.speed_rpm <= 3000:
            raise ValueError(f"回零速度超出范围 (0-3000 RPM): {self.speed_rpm}")
        if not 0 <= self.timeout_ms <= 0xFFFFFFFF:
            raise ValueError(f"回零超时超出范围: {self.timeout_ms}")
        if not 0 <= self.collision_speed_rpm <= 3000:
            raise ValueError(f"碰撞检测转速超出范围: {self.collision_speed_rpm}")
        if not 0 <= self.collision_current_ma <= MAX_CURRENT_MA:
            raise ValueError(f"碰撞检测电流超出范围: {self.collision_current_ma}")
        if not 0 <= self.collision_time_ms <= 65535:
            raise ValueError(f"碰撞检测时间超出范围: {self.collision_time_ms}")

    @classmethod
    def from_bytes(cls, data: bytes) -> "HomingParams":
        """解析 0x22 载荷 (15 字节)."""
        if len(data) < 15:
            raise ValueError(f"回零参数数据长度不足: 期望 15, 实际 {len(data)}")
        mode, direction, speed, timeout_ms, col_spd, col_cur, col_ms, pot_en = struct.unpack(
            ">BBHIHHHB", data[:15]
        )
        return cls(
            mode=HomingMode(mode),
            direction=Direction(direction),
            speed_rpm=speed,
            timeout_ms=timeout_ms,
            collision_speed_rpm=col_spd,
            collision_current_ma=col_cur,
            collision_time_ms=col_ms,
            auto_home_on_power_on=bool(pot_en),
        )

    def to_bytes(self) -> bytes:
        """序列化为 15 字节载荷 (用于 0x4C)."""
        return struct.pack(
            ">BBHIHHHB",
            int(self.mode),
            int(self.direction),
            self.speed_rpm,
            self.timeout_ms,
            self.collision_speed_rpm,
            self.collision_current_ma,
            self.collision_time_ms,
            1 if self.auto_home_on_power_on else 0,
        )


@dataclass
class HomingStatus:
    """回零状态标志 (0x3B)."""

    raw: int
    encoder_ready: bool  # bit0: Enc_Rdy
    calibrated: bool  # bit1: Cal_Rdy
    homing_in_progress: bool  # bit2: Org_SF
    homing_failed: bool  # bit3: Org_CF
    over_temp: bool  # bit4: Otp_TF
    over_current: bool  # bit5: Ocp_TF

    @classmethod
    def from_byte(cls, value: int) -> "HomingStatus":
        return cls(
            raw=value,
            encoder_ready=bool(value & 0x01),
            calibrated=bool(value & 0x02),
            homing_in_progress=bool(value & 0x04),
            homing_failed=bool(value & 0x08),
            over_temp=bool(value & 0x10),
            over_current=bool(value & 0x20),
        )

    @property
    def is_success(self) -> bool:
        """非正在回零且未失败 (raw & 0x0C == 0x00)."""
        return (self.raw & 0x0C) == 0x00


@dataclass
class MotorStatus:
    """电机状态标志 (0x3A)."""

    raw: int
    enabled: bool  # bit0: Ens_TF
    in_position: bool  # bit1: Prf_TF
    over_current: bool  # bit2: Cgi_TF (过流/堵转标志)
    stall_protected: bool  # bit3: Cgp_TF (堵转保护触发)
    left_limit: bool  # bit4: Esi_LF
    right_limit: bool  # bit5: Esi_RF
    oac_flag: bool  # bit7: Oac_TF (手册示例代码列出)

    @classmethod
    def from_byte(cls, value: int) -> "MotorStatus":
        return cls(
            raw=value,
            enabled=bool(value & 0x01),
            in_position=bool(value & 0x02),
            over_current=bool(value & 0x04),
            stall_protected=bool(value & 0x08),
            left_limit=bool(value & 0x10),
            right_limit=bool(value & 0x20),
            oac_flag=bool(value & 0x80),
        )


@dataclass
class HomeMotorStatus:
    """回零状态标志 + 电机状态标志组合 (0x3C)."""

    homing: HomingStatus
    motor: MotorStatus


@dataclass
class IOStatus:
    """引脚 IO 电平状态 (0x3D)."""

    raw: int
    en_pin: bool  # bit0
    stp_pin: bool  # bit2
    dir_pin: bool  # bit4
    dir_output_mode: bool  # bit5 (0=输入, 1=输出)

    @classmethod
    def from_byte(cls, value: int) -> "IOStatus":
        return cls(
            raw=value,
            en_pin=bool(value & 0x01),
            stp_pin=bool(value & 0x04),
            dir_pin=bool(value & 0x10),
            dir_output_mode=bool(value & 0x20),
        )


@dataclass
class VersionParams:
    """固件版本和硬件版本 (0x1F)."""

    firmware_raw: int
    hardware_raw: int
    hw_series: int  # bit15..12 (3=M370, 4=M520)
    hw_type: int  # bit11..8
    hw_ver_raw: int  # bit7..0 (如 0x0A=10 -> V1.0)

    @classmethod
    def from_bytes(cls, data: bytes) -> "VersionParams":
        if len(data) < 4:
            raise ValueError(f"版本数据长度不足: 期望 4, 实际 {len(data)}")
        fw_raw, hw_raw = struct.unpack(">HH", data[:4])
        hw_series = (hw_raw >> 12) & 0x0F
        hw_type = (hw_raw >> 8) & 0x0F
        hw_ver_raw = hw_raw & 0xFF
        return cls(
            firmware_raw=fw_raw,
            hardware_raw=hw_raw,
            hw_series=hw_series,
            hw_type=hw_type,
            hw_ver_raw=hw_ver_raw,
        )

    @property
    def firmware_version_str(self) -> str:
        """如 100 -> 'V1.0.0'."""
        major = self.firmware_raw // 100
        minor = (self.firmware_raw % 100) // 10
        patch = self.firmware_raw % 10
        return f"V{major}.{minor}.{patch}"

    @property
    def hardware_series_str(self) -> str:
        try:
            return HardwareSeries(self.hw_series).name
        except ValueError:
            return f"SERIES_{self.hw_series}"

    @property
    def hardware_version_str(self) -> str:
        """硬件版本号字符串.

        注: 实机 M370_V1.0 (0x3010) 低字节为 BCD 0x10 -> V1.0；
        兼容手册示例 0x0A (十进制 10) -> V1.0。
        """
        if self.hw_ver_raw >= 0x10 and (self.hw_ver_raw & 0x0F) < 10 and (self.hw_ver_raw >> 4) < 10:
            return f"V{self.hw_ver_raw >> 4}.{self.hw_ver_raw & 0x0F}"
        return f"V{self.hw_ver_raw // 10}.{self.hw_ver_raw % 10}"


@dataclass
class PIDParams:
    """PID 参数 (0x21 / 0x4A)."""

    trap_pos_kp: int = 16640  # pTkp: 梯形曲线位置环 Kp
    direct_pos_kp: int = 126640  # pBkp: 直通限速位置环 Kp
    vel_kp: int = 45600  # vkp: 速度环 Kp
    vel_ki: int = 48  # vki: 速度环 Ki

    @classmethod
    def from_bytes(cls, data: bytes) -> "PIDParams":
        if len(data) < 16:
            raise ValueError(f"PID 数据长度不足: 期望 16, 实际 {len(data)}")
        ptkp, pbkp, vkp, vki = struct.unpack(">IIII", data[:16])
        return cls(trap_pos_kp=ptkp, direct_pos_kp=pbkp, vel_kp=vkp, vel_ki=vki)

    def to_bytes(self) -> bytes:
        return struct.pack(
            ">IIII",
            self.trap_pos_kp,
            self.direct_pos_kp,
            self.vel_kp,
            self.vel_ki,
        )


@dataclass
class PwmControlParams:
    """脉宽控制参数 (0x4D / 0x69)."""

    mode: PwmControlMode = PwmControlMode.POSITION
    min_pulse_us: int = 500
    max_pulse_us: int = 2500
    min_value: int = 0  # int32: 力矩(mA) / 速度(RPM) / 位置(0.1°)
    max_value: int = 1800  # int32

    def __post_init__(self) -> None:
        if not 0 <= self.min_pulse_us <= 65535:
            raise ValueError(f"最短脉宽超出范围: {self.min_pulse_us}")
        if not 0 <= self.max_pulse_us <= 65535:
            raise ValueError(f"最长脉宽超出范围: {self.max_pulse_us}")

    @classmethod
    def from_bytes(cls, data: bytes) -> "PwmControlParams":
        """解析 0x4D 载荷 (14 字节: mode:u16, min_us:u16, max_us:u16, min_val:i32, max_val:i32)."""
        if len(data) < 14:
            raise ValueError(f"脉宽参数长度不足: 期望 14, 实际 {len(data)}")
        mode_raw, min_us, max_us, min_val, max_val = struct.unpack(">HHHii", data[:14])
        return cls(
            mode=PwmControlMode(mode_raw),
            min_pulse_us=min_us,
            max_pulse_us=max_us,
            min_value=min_val,
            max_value=max_val,
        )

    def to_bytes(self) -> bytes:
        return struct.pack(
            ">HHHii",
            int(self.mode),
            self.min_pulse_us,
            self.max_pulse_us,
            self.min_value,
            self.max_value,
        )


@dataclass
class AutoRunParams:
    """上电自动运行参数 (0xF7)."""

    store: StoreFlag = StoreFlag.STORE
    direction: Direction = Direction.CW
    acceleration: int = 500  # RPM/s
    speed_raw: int = 6000  # 0.1 RPM (600.0 RPM)
    en_pin_control: bool = False  # 是否使能 En 引脚控制启停

    def __post_init__(self) -> None:
        if not 0 <= self.acceleration <= MAX_ACCEL_RPM_S:
            raise ValueError(f"加速度超出范围: {self.acceleration}")
        if not 0 <= self.speed_raw <= MAX_SPEED_RAW:
            raise ValueError(f"速度原始值超出范围: {self.speed_raw}")


@dataclass
class SystemStatusParams:
    """系统状态全量参数 (0x43, 整帧 37 字节, 12 个参数)."""

    bus_voltage_mv: int
    bus_current_ma: int
    phase_current_ma: int
    encoder_raw: int
    encoder_calibrated: int
    target_position_deg: float
    realtime_speed_rpm: float
    realtime_position_deg: float
    position_error_deg: float
    temperature_c: int
    homing_status: HomingStatus
    motor_status: MotorStatus

    @classmethod
    def from_bytes(cls, data: bytes) -> "SystemStatusParams":
        """解析 0x43 数据段 (response[2:-1], 长度 34 字节: [total_len=0x25][param_cnt=0x0C][32B payload])."""
        if len(data) < 34:
            raise ValueError(f"系统状态数据长度不足: 期望 34, 实际 {len(data)}")
        payload = data[2:34]
        bus_v, bus_i, phase_i, enc_raw, enc_cal = struct.unpack(">HHHHH", payload[0:10])
        tgt_sign = payload[10]
        tgt_raw = struct.unpack(">I", payload[11:15])[0]
        spd_sign = payload[15]
        spd_raw = struct.unpack(">H", payload[16:18])[0]
        pos_sign = payload[18]
        pos_raw = struct.unpack(">I", payload[19:23])[0]
        err_sign = payload[23]
        err_raw = struct.unpack(">I", payload[24:28])[0]
        temp_sign = payload[28]
        temp_val = payload[29]
        homing_byte = payload[30]
        motor_byte = payload[31]

        return cls(
            bus_voltage_mv=bus_v,
            bus_current_ma=bus_i,
            phase_current_ma=phase_i,
            encoder_raw=enc_raw,
            encoder_calibrated=enc_cal,
            target_position_deg=signed_position_deg(tgt_sign, tgt_raw),
            realtime_speed_rpm=signed_speed_rpm(spd_sign, spd_raw),
            realtime_position_deg=signed_position_deg(pos_sign, pos_raw),
            position_error_deg=signed_error_deg(err_sign, err_raw),
            temperature_c=signed_from_sign_byte(temp_sign, temp_val),
            homing_status=HomingStatus.from_byte(homing_byte),
            motor_status=MotorStatus.from_byte(motor_byte),
        )


@dataclass
class ConfigParams:
    """驱动配置参数 (0x42 读取 / 0x48 修改, 整帧 37 字节, 32 字节配置体)."""

    lock_button: bool = False
    reserved_1: int = 0
    pulse_port_mode: PulsePortMode = PulsePortMode.PUL_ENA
    serial_port_mode: SerialPortMode = SerialPortMode.UART_FUN
    en_level: EnableLevel = EnableLevel.HOLD
    dir_level: DirLevel = DirLevel.CW
    microstep_raw: int = 16  # 0x00=256, 0x01-0xFF=1-255
    reserved_2: int = 0
    reserved_3: int = 0
    reserved_4: int = 0
    reserved_5: int = 0  # 2 字节保留位 (原样保留以防篡改固件内部字段)
    max_current_ma: int = 2000
    max_speed_rpm: int = 3000
    current_loop_bw: int = 1000
    uart_baud: BaudRate = BaudRate.BAUD_115200
    can_rate: CanRate = CanRate.CAN_500K
    checksum_mode: ChecksumMode = ChecksumMode.FIXED
    response_mode: ResponseMode = ResponseMode.RECEIVE
    reserved_6: int = 0
    stall_protect: StallProtect = StallProtect.ENABLE
    stall_speed_rpm: int = 2
    stall_current_ma: int = 1000
    stall_time_ms: int = 4000
    position_window_raw: int = 8  # 0.1°, 默认 0.8°

    @property
    def microstep(self) -> int:
        return normalize_microstep(self.microstep_raw)

    @property
    def position_window_deg(self) -> float:
        return raw_to_deg(self.position_window_raw)

    @classmethod
    def from_bytes(cls, data: bytes) -> "ConfigParams":
        """解析 0x42 数据段 (response[2:-1], 34 字节: [0x25][0x18][32B config])."""
        if len(data) < 34:
            raise ValueError(f"驱动配置数据长度不足: 期望 34, 实际 {len(data)}")
        p = data[2:34]
        (
            lock_btn,
            res1,
            pulse_mode,
            serial_mode,
            en_lvl,
            dir_lvl,
            mstep,
            res2,
            res3,
            res4,
            res5,
            max_cur,
            max_spd,
            cur_bw,
            baud,
            can_r,
            chk_mode,
            resp_mode,
            res6,
            stall_pro,
            stall_spd,
            stall_cur,
            stall_ms,
            pos_win,
        ) = struct.unpack(">BBBBBBBBBBHHHHBBBBBBHHHH", p)
        return cls(
            lock_button=bool(lock_btn),
            reserved_1=res1,
            pulse_port_mode=PulsePortMode(pulse_mode),
            serial_port_mode=SerialPortMode(serial_mode),
            en_level=EnableLevel(en_lvl),
            dir_level=DirLevel(dir_lvl),
            microstep_raw=mstep,
            reserved_2=res2,
            reserved_3=res3,
            reserved_4=res4,
            reserved_5=res5,
            max_current_ma=max_cur,
            max_speed_rpm=max_spd,
            current_loop_bw=cur_bw,
            uart_baud=BaudRate(baud),
            can_rate=CanRate(can_r),
            checksum_mode=ChecksumMode(chk_mode),
            response_mode=ResponseMode(resp_mode),
            reserved_6=res6,
            stall_protect=StallProtect(stall_pro),
            stall_speed_rpm=stall_spd,
            stall_current_ma=stall_cur,
            stall_time_ms=stall_ms,
            position_window_raw=pos_win,
        )

    def to_bytes(self) -> bytes:
        """序列化为 32 字节配置体 (用于 0x48)."""
        return struct.pack(
            ">BBBBBBBBBBHHHHBBBBBBHHHH",
            1 if self.lock_button else 0,
            self.reserved_1,
            int(self.pulse_port_mode),
            int(self.serial_port_mode),
            int(self.en_level),
            int(self.dir_level),
            self.microstep_raw & 0xFF,
            self.reserved_2,
            self.reserved_3,
            self.reserved_4,
            self.reserved_5,
            self.max_current_ma,
            self.max_speed_rpm,
            self.current_loop_bw,
            int(self.uart_baud),
            int(self.can_rate),
            int(self.checksum_mode),
            int(self.response_mode),
            self.reserved_6,
            int(self.stall_protect),
            self.stall_speed_rpm,
            self.stall_current_ma,
            self.stall_time_ms,
            self.position_window_raw,
        )
