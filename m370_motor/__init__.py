"""ZDT M370 FOC 全闭环直流减速电机控制库 (Serial TTL/RS485 & SocketCAN)."""

from .commands.base import CommandError
from .configs import (
    Address,
    BaudRate,
    CanRate,
    ChecksumMode,
    Code,
    DirLevel,
    Direction,
    EnableFlag,
    EnableLevel,
    HardwareSeries,
    HomingMode,
    MotionMode,
    PulsePortMode,
    PwmControlMode,
    ResponseMode,
    SerialPortMode,
    StallProtect,
    StatusCode,
    StoreFlag,
    SyncFlag,
    add_checksum,
    calculate_checksum,
)
from .device import M370Device
from .parameters import (
    AutoRunParams,
    ConfigParams,
    DeviceParams,
    FastPositionParams,
    HomeMotorStatus,
    HomingParams,
    HomingStatus,
    IOStatus,
    JogCurrentLimitParams,
    JogParams,
    MAX_ACCEL_RPM_S,
    MAX_CURRENT_MA,
    MAX_SPEED_RAW,
    MAX_SPEED_RPM,
    MotorStatus,
    PIDParams,
    PositionDirectLimitedParams,
    PositionDirectParams,
    PositionTrapLimitedParams,
    PositionTrapParams,
    PwmControlParams,
    SystemStatusParams,
    TorqueLimitedParams,
    TorqueParams,
    VersionParams,
)
from .transport.base import Transport, TransportError
from .transport.serial import SerialTransport

__version__ = "0.1.0"

__all__ = [
    "M370Device",
    "__version__",
    "CommandError",
    "Transport",
    "TransportError",
    "SerialTransport",
    "CanTransport",
    "CanBus",
    "CanBusError",
    # Enums & checksums
    "Address",
    "BaudRate",
    "CanRate",
    "ChecksumMode",
    "Code",
    "DirLevel",
    "Direction",
    "EnableFlag",
    "EnableLevel",
    "HardwareSeries",
    "HomingMode",
    "MotionMode",
    "PulsePortMode",
    "PwmControlMode",
    "ResponseMode",
    "SerialPortMode",
    "StallProtect",
    "StatusCode",
    "StoreFlag",
    "SyncFlag",
    "calculate_checksum",
    "add_checksum",
    # Parameters
    "DeviceParams",
    "TorqueParams",
    "TorqueLimitedParams",
    "JogParams",
    "JogCurrentLimitParams",
    "PositionDirectParams",
    "PositionDirectLimitedParams",
    "PositionTrapParams",
    "PositionTrapLimitedParams",
    "FastPositionParams",
    "HomingParams",
    "HomingStatus",
    "MotorStatus",
    "HomeMotorStatus",
    "IOStatus",
    "VersionParams",
    "PIDParams",
    "PwmControlParams",
    "AutoRunParams",
    "SystemStatusParams",
    "ConfigParams",
    "MAX_SPEED_RPM",
    "MAX_SPEED_RAW",
    "MAX_CURRENT_MA",
    "MAX_ACCEL_RPM_S",
]


def __getattr__(name: str):
    """延迟导出 CanTransport，避免未安装 python-can 时影响串口导入."""
    if name in ("CanTransport", "CanBus", "CanBusError"):
        from .transport.can import CanBus, CanBusError, CanTransport

        return {
            "CanTransport": CanTransport,
            "CanBus": CanBus,
            "CanBusError": CanBusError,
        }[name]
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
