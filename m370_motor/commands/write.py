"""ZDT M370 驱动参数写入与上电自动运行命令 (§5.5 写 / §5.6 / §5.7 写)."""

from __future__ import annotations

import struct

from ..configs import Code, Protocol, StoreFlag
from ..parameters import (
    AutoRunParams,
    ConfigParams,
    DeviceParams,
    PIDParams,
    PwmControlParams,
)
from ..units import encode_microstep, gear_ratio_float_to_raw
from .base import SimpleCommand


class SetId(SimpleCommand):
    """5.5.2 修改电机 ID/地址 (AE 4B)."""

    _code = Code.SET_ID
    _protocol = Protocol.SET_ID
    _allow_retry = False

    def __init__(
        self,
        device: DeviceParams,
        new_id: int,
        store: StoreFlag = StoreFlag.STORE,
    ):
        if not 1 <= new_id <= 255:
            raise ValueError(f"新电机 ID 必须在 1-255 之间，当前为 {new_id}")
        self.new_id = new_id
        self.store = store
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return bytes(
            [int(self.address), int(self._code), int(self._protocol), int(self.store), self.new_id]
        )


class SetMicrostep(SimpleCommand):
    """5.5.3 修改细分值 (84 8A, 1-256, 256 编码为 0x00)."""

    _code = Code.SET_MICROSTEP
    _protocol = Protocol.SET_MICROSTEP

    def __init__(
        self,
        device: DeviceParams,
        microstep: int,
        store: StoreFlag = StoreFlag.NO_STORE,
    ):
        self.microstep_byte = encode_microstep(microstep)
        self.store = store
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return bytes(
            [
                int(self.address),
                int(self._code),
                int(self._protocol),
                int(self.store),
                self.microstep_byte,
            ]
        )


class SetPID(SimpleCommand):
    """5.5.5 修改 PID 参数 (4A C3, 21 字节)."""

    _code = Code.SET_PID
    _protocol = Protocol.SET_PID

    def __init__(
        self,
        device: DeviceParams,
        params: PIDParams,
        store: StoreFlag = StoreFlag.NO_STORE,
    ):
        self.params = params
        self.store = store
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return (
            bytes([int(self.address), int(self._code), int(self._protocol), int(self.store)])
            + self.params.to_bytes()
        )


class SetGearRatio(SimpleCommand):
    """5.5.7 修改减速比 (6A 51, 9 字节, 单位 0.01)."""

    _code = Code.SET_GEAR_RATIO
    _protocol = Protocol.SET_GEAR_RATIO

    def __init__(
        self,
        device: DeviceParams,
        ratio: float,
        store: StoreFlag = StoreFlag.NO_STORE,
    ):
        self.ratio_raw = gear_ratio_float_to_raw(ratio)
        self.store = store
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return struct.pack(
            ">BBBBI",
            int(self.address),
            int(self._code),
            int(self._protocol),
            int(self.store),
            self.ratio_raw,
        )


class SetPwmParams(SimpleCommand):
    """5.5.9 修改脉宽控制参数 (69 16, 19 字节)."""

    _code = Code.SET_PWM_PARAM
    _protocol = Protocol.SET_PWM_PARAM

    def __init__(
        self,
        device: DeviceParams,
        params: PwmControlParams,
        store: StoreFlag = StoreFlag.NO_STORE,
    ):
        self.params = params
        self.store = store
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return (
            bytes([int(self.address), int(self._code), int(self._protocol), int(self.store)])
            + self.params.to_bytes()
        )


class SetAutoRun(SimpleCommand):
    """5.6.1 存储一组速度参数，上电自动运行 (F7 1C, 11 字节)."""

    _code = Code.SET_AUTO_RUN
    _protocol = Protocol.SET_AUTO_RUN

    def __init__(self, device: DeviceParams, params: AutoRunParams):
        self.params = params
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return struct.pack(
            ">BBBBBHHB",
            int(self.address),
            int(self._code),
            int(self._protocol),
            int(self.params.store),
            int(self.params.direction),
            self.params.acceleration,
            self.params.speed_raw,
            1 if self.params.en_pin_control else 0,
        )


class SetConfig(SimpleCommand):
    """5.7.3 修改驱动配置参数 (48 D1, 37 字节)."""

    _code = Code.SET_CONFIG
    _protocol = Protocol.SET_CONFIG

    def __init__(
        self,
        device: DeviceParams,
        config: ConfigParams,
        store: StoreFlag = StoreFlag.NO_STORE,
    ):
        self.config = config
        self.store = store
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return (
            bytes([int(self.address), int(self._code), int(self._protocol), int(self.store)])
            + self.config.to_bytes()
        )
