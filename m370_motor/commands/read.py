"""ZDT M370 系统参数读取与定时上报命令 (§5.4 / §5.5 读 / §5.7 读)."""

from __future__ import annotations

import logging
import struct
from time import sleep

from ..configs import Address, Code, Protocol, StatusCode
from ..parameters import (
    ConfigParams,
    DeviceParams,
    HomeMotorStatus,
    HomingStatus,
    IOStatus,
    MotorStatus,
    PIDParams,
    PwmControlParams,
    SystemStatusParams,
    VersionParams,
)
from ..units import (
    gear_ratio_raw_to_float,
    signed_error_deg,
    signed_from_sign_byte,
    signed_position_deg,
    signed_speed_rpm,
)
from .base import Command, DynamicLengthCommand, ReadCommand, SimpleCommand

logger = logging.getLogger(__name__)


class SetTimedReturn(SimpleCommand):
    """5.4.1 定时主动上报信息命令 (11 18 <info_code> <period_ms:u16>).

    实机核验确认:
      - 开启 (period_ms > 0) 与关闭 (period_ms == 0) 均先返回标准 4 字节确认帧 Addr 11 02 6B
        （手册 p.52 示例 3 的 3 字节 "02 11 6B" 为印刷笔误）；
      - 关闭后做短暂排空，清除关停前已在途的定时上报帧。
    """

    _code = Code.TIMED_RETURN
    _protocol = Protocol.TIMED_RETURN
    _allow_retry = False

    def __init__(
        self,
        device: DeviceParams,
        info_code: Code,
        period_ms: int,
        settle_s: float = 0.015,
    ):
        if not 0 <= period_ms <= 0xFFFF:
            raise ValueError(f"定时时间超出范围 (0-65535 ms): {period_ms}")
        self.info_code = info_code
        self.period_ms = period_ms
        self.settle_s = settle_s
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return struct.pack(
            ">BBBBH",
            int(self.address),
            int(self._code),
            int(self._protocol),
            int(self.info_code),
            self.period_ms,
        )

    def _execute(self) -> None:
        super()._execute()
        if self.period_ms == 0 and self.settle_s > 0:
            sleep(self.settle_s)
            self.transport.flush()


class GetVersion(ReadCommand[VersionParams]):
    """5.4.2 读取固件版本和硬件版本 (1F, 7 字节)."""

    _code = Code.GET_VERSION
    _response_length = 7

    def _parse_response(self, data: bytes) -> VersionParams:
        return VersionParams.from_bytes(data)


class GetBusVoltage(ReadCommand[int]):
    """5.4.3 读取总线电压 (24, 5 字节, 单位 mV)."""

    _code = Code.GET_BUS_VOLTAGE
    _response_length = 5

    def _parse_response(self, data: bytes) -> int:
        return struct.unpack(">H", data[:2])[0]


class GetBusCurrent(ReadCommand[int]):
    """5.4.4 读取总线电流 (26, 5 字节, 单位 mA)."""

    _code = Code.GET_BUS_CURRENT
    _response_length = 5

    def _parse_response(self, data: bytes) -> int:
        return struct.unpack(">H", data[:2])[0]


class GetPhaseCurrent(ReadCommand[int]):
    """5.4.5 读取力矩电流/相电流 (27, 5 字节, 单位 mA)."""

    _code = Code.GET_PHASE_CURRENT
    _response_length = 5

    def _parse_response(self, data: bytes) -> int:
        return struct.unpack(">H", data[:2])[0]


class GetEncoderRaw(ReadCommand[int]):
    """5.4.6 读取编码器原始值/线性化编码器值 (29, 5 字节, 0-65535 表示 0-360°)."""

    _code = Code.GET_ENCODER_RAW
    _response_length = 5

    def _parse_response(self, data: bytes) -> int:
        return struct.unpack(">H", data[:2])[0]


class GetPulseCount(ReadCommand[int]):
    """5.4.7 读取输入脉冲数 (32, 8 字节, 有符号)."""

    _code = Code.GET_PULSE_COUNT
    _response_length = 8

    def _parse_response(self, data: bytes) -> int:
        sign = data[0]
        mag = struct.unpack(">I", data[1:5])[0]
        return signed_from_sign_byte(sign, mag)


class GetTargetPosition(ReadCommand[float]):
    """5.4.8 读取电机目标位置 (33, 8 字节, 度)."""

    _code = Code.GET_TARGET_POSITION
    _response_length = 8

    def _parse_response(self, data: bytes) -> float:
        return signed_position_deg(data[0], struct.unpack(">I", data[1:5])[0])


class GetRealtimeTarget(ReadCommand[float]):
    """5.4.9 读取电机实时设定的目标位置 (34, 8 字节, 度)."""

    _code = Code.GET_REALTIME_TARGET
    _response_length = 8

    def _parse_response(self, data: bytes) -> float:
        return signed_position_deg(data[0], struct.unpack(">I", data[1:5])[0])


class GetRealtimeSpeed(ReadCommand[float]):
    """5.4.10 读取电机实时转速 (35, 6 字节, RPM)."""

    _code = Code.GET_REALTIME_SPEED
    _response_length = 6

    def _parse_response(self, data: bytes) -> float:
        return signed_speed_rpm(data[0], struct.unpack(">H", data[1:3])[0])


class GetTemperature(ReadCommand[int]):
    """5.4.11 读取驱动温度 (39, 5 字节, °C).

    注：符号字节约定按标准 00=正 / 01=负（手册 p.57 文案与 p.70 冲突，将在实机核验确认）。
    """

    _code = Code.GET_TEMPERATURE
    _response_length = 5

    def _parse_response(self, data: bytes) -> int:
        return signed_from_sign_byte(data[0], data[1])


class GetRealtimePosition(ReadCommand[float]):
    """5.4.12 读取电机实时位置 (36, 8 字节, 度)."""

    _code = Code.GET_REALTIME_POSITION
    _response_length = 8

    def _parse_response(self, data: bytes) -> float:
        return signed_position_deg(data[0], struct.unpack(">I", data[1:5])[0])


class GetPositionError(ReadCommand[float]):
    """5.4.13 读取电机位置误差 (37, 8 字节, 度)."""

    _code = Code.GET_POSITION_ERROR
    _response_length = 8

    def _parse_response(self, data: bytes) -> float:
        return signed_error_deg(data[0], struct.unpack(">I", data[1:5])[0])


class GetMotorStatus(ReadCommand[MotorStatus]):
    """5.4.14 读取电机状态标志 (3A, 4 字节)."""

    _code = Code.GET_MOTOR_STATUS
    _response_length = 4

    def _parse_response(self, data: bytes) -> MotorStatus:
        return MotorStatus.from_byte(data[0])


class GetHomeMotorStatus(ReadCommand[HomeMotorStatus]):
    """5.4.15 读取回零状态标志 + 电机状态标志 (3C, 5 字节)."""

    _code = Code.GET_HOME_MOTOR_STATUS
    _response_length = 5

    def _parse_response(self, data: bytes) -> HomeMotorStatus:
        return HomeMotorStatus(
            homing=HomingStatus.from_byte(data[0]),
            motor=MotorStatus.from_byte(data[1]),
        )


class GetIOStatus(ReadCommand[IOStatus]):
    """5.4.16 读取引脚 IO 电平状态 (3D, 4 字节)."""

    _code = Code.GET_IO_STATUS
    _response_length = 4

    def _parse_response(self, data: bytes) -> IOStatus:
        return IOStatus.from_byte(data[0])


class BroadcastGetId(Command[int]):
    """5.5.1 广播读取 ID 地址 (00 15 6B -> Addr 15 Addr 6B, 仅单机接线时使用)."""

    _code = Code.BROADCAST_GET_ID
    _response_length = 4
    _any_addr = True

    def __init__(self, device: DeviceParams):
        broadcast_dev = DeviceParams(
            transport=device.transport,
            address=Address(Address.BROADCAST),
            checksum_mode=device.checksum_mode,
            delay=device.delay,
            timeout=device.timeout,
        )
        super().__init__(broadcast_dev)

    def _build_command_body(self) -> bytes:
        return bytes([Address.BROADCAST, int(self._code)])

    def _parse_response(self, data: bytes) -> int:
        return data[0]


class GetPID(ReadCommand[PIDParams]):
    """5.5.4 读取 PID 参数 (21, 19 字节: Addr 21 + 16B + 6B)."""

    _code = Code.GET_PID
    _response_length = 19

    def _parse_response(self, data: bytes) -> PIDParams:
        return PIDParams.from_bytes(data)


class GetGearRatio(ReadCommand[float]):
    """5.5.6 读取减速比 (47, 7 字节, 单位 0.01)."""

    _code = Code.GET_GEAR_RATIO
    _response_length = 7

    def _parse_response(self, data: bytes) -> float:
        raw = struct.unpack(">I", data[:4])[0]
        return gear_ratio_raw_to_float(raw)


class GetPwmParams(ReadCommand[PwmControlParams]):
    """5.5.8 读取脉宽控制参数 (4D, 17 字节)."""

    _code = Code.GET_PWM_PARAM
    _response_length = 17

    def _parse_response(self, data: bytes) -> PwmControlParams:
        return PwmControlParams.from_bytes(data)


class GetSystemStatus(DynamicLengthCommand[SystemStatusParams]):
    """5.7.1 读取系统状态参数 (43 7A, 37 字节)."""

    _code = Code.GET_SYS_STATUS
    _protocol = Protocol.GET_SYS_STATUS

    def _build_command_body(self) -> bytes:
        return bytes([int(self.address), int(self._code), int(self._protocol)])

    def _parse_response(self, data: bytes) -> SystemStatusParams:
        return SystemStatusParams.from_bytes(data)


class GetConfig(DynamicLengthCommand[ConfigParams]):
    """5.7.2 读取驱动配置参数 (42 6C, 37 字节)."""

    _code = Code.GET_CONFIG
    _protocol = Protocol.GET_CONFIG

    def _build_command_body(self) -> bytes:
        return bytes([int(self.address), int(self._code), int(self._protocol)])

    def _parse_response(self, data: bytes) -> ConfigParams:
        return ConfigParams.from_bytes(data)
