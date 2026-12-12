"""ZDT M370 原点回零命令 (§5.3)."""

from __future__ import annotations

import struct

from ..configs import Code, HomingMode, Protocol, StoreFlag, SyncFlag
from ..parameters import DeviceParams, HomingParams, HomingStatus
from ..units import raw_to_deg
from .base import ReadCommand, SimpleCommand


class SetHomeZero(SimpleCommand):
    """5.3.1 设置单圈回零的零点位置 (93 88)."""

    _code = Code.SET_HOME_ZERO
    _protocol = Protocol.SET_HOME_ZERO

    def __init__(self, device: DeviceParams, store: StoreFlag = StoreFlag.STORE):
        self.store = store
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return bytes([int(self.address), int(self._code), int(self._protocol), int(self.store)])


class TriggerHoming(SimpleCommand):
    """5.3.2 触发回零 (9A)."""

    _code = Code.HOME
    _allow_retry = False

    def __init__(
        self,
        device: DeviceParams,
        mode: HomingMode = HomingMode.COLLISION,
        sync: SyncFlag = SyncFlag.IMMEDIATE,
    ):
        self.mode = mode
        self.sync = sync
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return bytes([int(self.address), int(self._code), int(self.mode), int(self.sync)])


class StopHoming(SimpleCommand):
    """5.3.3 强制中断并退出回零操作 (9C 48)."""

    _code = Code.STOP_HOME
    _protocol = Protocol.STOP_HOME

    def _build_command_body(self) -> bytes:
        return bytes([int(self.address), int(self._code), int(self._protocol)])


class GetHomeStatus(ReadCommand[HomingStatus]):
    """5.3.4 读取回零状态标志 (3B)."""

    _code = Code.GET_HOME_STATUS
    _response_length = 4

    def _parse_response(self, data: bytes) -> HomingStatus:
        return HomingStatus.from_byte(data[0])


class GetHomeParams(ReadCommand[HomingParams]):
    """5.3.5 读取回零参数 (22, 18 字节)."""

    _code = Code.GET_HOME_PARAM
    _response_length = 18

    def _parse_response(self, data: bytes) -> HomingParams:
        return HomingParams.from_bytes(data)


class SetHomeParams(SimpleCommand):
    """5.3.6 修改回零参数 (4C AE, 20 字节)."""

    _code = Code.SET_HOME_PARAM
    _protocol = Protocol.SET_HOME_PARAM

    def __init__(
        self,
        device: DeviceParams,
        params: HomingParams,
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


class GetCollisionReturnAngle(ReadCommand[float]):
    """5.3.7 读取碰撞回零返回角度 (3F, 5 字节, 单位 0.1°)."""

    _code = Code.GET_COLLISION_RETURN_ANGLE
    _response_length = 5

    def _parse_response(self, data: bytes) -> float:
        raw = struct.unpack(">H", data[:2])[0]
        return raw_to_deg(raw)


class SetCollisionReturnAngle(SimpleCommand):
    """5.3.8 修改碰撞回零返回角度 (5C AC, 单位 0.1°)."""

    _code = Code.SET_COLLISION_RETURN_ANGLE
    _protocol = Protocol.SET_COLLISION_RETURN_ANGLE

    def __init__(
        self,
        device: DeviceParams,
        angle_raw: int,
        store: StoreFlag = StoreFlag.NO_STORE,
    ):
        if not 0 <= angle_raw <= 0xFFFF:
            raise ValueError(f"碰撞返回角度原始值超出范围 (0-65535): {angle_raw}")
        self.angle_raw = angle_raw
        self.store = store
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return struct.pack(
            ">BBBBH",
            int(self.address),
            int(self._code),
            int(self._protocol),
            int(self.store),
            self.angle_raw,
        )
