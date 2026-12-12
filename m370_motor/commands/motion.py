"""ZDT M370 运动控制命令 (§5.2)."""

from __future__ import annotations

import logging
import struct
from time import sleep

from ..configs import (
    Address,
    ChecksumMode,
    Code,
    EnableFlag,
    Protocol,
    StatusCode,
    SyncFlag,
    add_checksum,
)
from ..parameters import (
    DeviceParams,
    FastPositionParams,
    JogCurrentLimitParams,
    JogParams,
    PositionDirectLimitedParams,
    PositionDirectParams,
    PositionTrapLimitedParams,
    PositionTrapParams,
    TorqueLimitedParams,
    TorqueParams,
)
from .base import Command, SimpleCommand

logger = logging.getLogger(__name__)


# ============================================================================
# 纯帧构建函数（供常规命令与 0xAA 多电机子帧共用）
# ============================================================================


def build_enable_body(
    address: int,
    enable: EnableFlag = EnableFlag.ENABLE,
    sync: SyncFlag = SyncFlag.IMMEDIATE,
) -> bytes:
    return bytes([address, int(Code.ENABLE), int(Protocol.ENABLE), int(enable), int(sync)])


def build_torque_body(address: int, params: TorqueParams) -> bytes:
    """5.2.3 F5: Addr F5 sign slope(2) current(2) sync."""
    return struct.pack(
        ">BBBHHB",
        address,
        int(Code.TORQUE),
        int(params.direction),
        params.slope,
        params.current_ma,
        int(params.sync),
    )


def build_torque_limited_body(address: int, params: TorqueLimitedParams) -> bytes:
    """5.2.4 C5: Addr C5 sign slope(2) current(2) sync max_speed(2)."""
    return struct.pack(
        ">BBBHHBH",
        address,
        int(Code.TORQUE_LIMITED),
        int(params.direction),
        params.slope,
        params.current_ma,
        int(params.sync),
        params.max_speed_raw,
    )


def build_speed_body(address: int, params: JogParams) -> bytes:
    """5.2.5 F6: Addr F6 dir accel(2) speed(2) sync."""
    return struct.pack(
        ">BBBHHB",
        address,
        int(Code.JOG),
        int(params.direction),
        params.acceleration,
        params.speed_raw,
        int(params.sync),
    )


def build_speed_current_limit_body(address: int, params: JogCurrentLimitParams) -> bytes:
    """5.2.6 C6: Addr C6 dir accel(2) speed(2) sync max_current(2)."""
    return struct.pack(
        ">BBBHHBH",
        address,
        int(Code.JOG_CURRENT_LIMIT),
        int(params.direction),
        params.acceleration,
        params.speed_raw,
        int(params.sync),
        params.max_current_ma,
    )


def build_position_direct_body(address: int, params: PositionDirectParams) -> bytes:
    """5.2.7 FB: Addr FB dir speed(2) pos(4) mode sync."""
    return struct.pack(
        ">BBBHIBB",
        address,
        int(Code.POSITION_DIRECT),
        int(params.direction),
        params.speed_raw,
        params.position_raw,
        int(params.motion_mode),
        int(params.sync),
    )


def build_position_direct_limited_body(
    address: int, params: PositionDirectLimitedParams
) -> bytes:
    """5.2.8 CB: Addr CB dir speed(2) pos(4) mode sync max_current(2)."""
    return struct.pack(
        ">BBBHIBBH",
        address,
        int(Code.POSITION_DIRECT_LIMITED),
        int(params.direction),
        params.speed_raw,
        params.position_raw,
        int(params.motion_mode),
        int(params.sync),
        params.max_current_ma,
    )


def build_position_trap_body(address: int, params: PositionTrapParams) -> bytes:
    """5.2.9 FD: Addr FD dir accel(2) decel(2) max_speed(2) pos(4) mode sync."""
    return struct.pack(
        ">BBBHHHIBB",
        address,
        int(Code.POSITION_TRAP),
        int(params.direction),
        params.accel,
        params.decel,
        params.max_speed_raw,
        params.position_raw,
        int(params.motion_mode),
        int(params.sync),
    )


def build_position_trap_limited_body(
    address: int, params: PositionTrapLimitedParams
) -> bytes:
    """5.2.10 CD: Addr CD dir accel(2) decel(2) max_speed(2) pos(4) mode sync max_current(2)."""
    return struct.pack(
        ">BBBHHHIBBH",
        address,
        int(Code.POSITION_TRAP_LIMITED),
        int(params.direction),
        params.accel,
        params.decel,
        params.max_speed_raw,
        params.position_raw,
        int(params.motion_mode),
        int(params.sync),
        params.max_current_ma,
    )


def build_fast_position_cfg_body(address: int, params: FastPositionParams) -> bytes:
    """5.2.11 F1: Addr F1 accel(2) decel(2) max_speed(2) mode sync max_current(2)."""
    return struct.pack(
        ">BBHHHBBH",
        address,
        int(Code.FAST_POSITION_CFG),
        params.accel,
        params.decel,
        params.max_speed_raw,
        int(params.motion_mode),
        int(params.sync),
        params.max_current_ma,
    )


def build_fast_position_move_body(address: int, position_raw_signed: int) -> bytes:
    """5.2.11 FC: Addr FC pos_i32(4)."""
    return struct.pack(">BBi", address, int(Code.FAST_POSITION_MOVE), position_raw_signed)


def build_estop_body(address: int, sync: SyncFlag = SyncFlag.IMMEDIATE) -> bytes:
    """5.2.12 FE: Addr FE 98 sync."""
    return bytes([address, int(Code.ESTOP), int(Protocol.ESTOP), int(sync)])


def build_sync_move_body(address: int = Address.BROADCAST) -> bytes:
    """5.2.13 FF: Addr FF 66."""
    return bytes([address, int(Code.SYNC_MOVE), int(Protocol.SYNC_MOVE)])


# ============================================================================
# 命令执行类
# ============================================================================


class EnableMotor(SimpleCommand):
    """5.2.2 电机使能控制 (F3 AB)."""

    _code = Code.ENABLE
    _protocol = Protocol.ENABLE

    def __init__(
        self,
        device: DeviceParams,
        enable: EnableFlag = EnableFlag.ENABLE,
        sync: SyncFlag = SyncFlag.IMMEDIATE,
    ):
        self.enable_flag = enable
        self.sync_flag = sync
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return build_enable_body(int(self.address), self.enable_flag, self.sync_flag)


class TorqueControl(SimpleCommand):
    """5.2.3 力矩模式控制 (F5)."""

    _code = Code.TORQUE

    def __init__(self, device: DeviceParams, params: TorqueParams):
        self.params = params
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return build_torque_body(int(self.address), self.params)


class TorqueLimitedControl(SimpleCommand):
    """5.2.4 力矩模式限速控制 (C5)."""

    _code = Code.TORQUE_LIMITED

    def __init__(self, device: DeviceParams, params: TorqueLimitedParams):
        self.params = params
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return build_torque_limited_body(int(self.address), self.params)


class SpeedControl(SimpleCommand):
    """5.2.5 速度模式控制 (F6)."""

    _code = Code.JOG

    def __init__(self, device: DeviceParams, params: JogParams):
        self.params = params
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return build_speed_body(int(self.address), self.params)


class SpeedCurrentLimitControl(SimpleCommand):
    """5.2.6 速度模式限电流控制 (C6)."""

    _code = Code.JOG_CURRENT_LIMIT

    def __init__(self, device: DeviceParams, params: JogCurrentLimitParams):
        self.params = params
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return build_speed_current_limit_body(int(self.address), self.params)


class PositionDirectControl(SimpleCommand):
    """5.2.7 直通限速位置模式控制 (FB)."""

    _code = Code.POSITION_DIRECT
    _allow_retry = False

    def __init__(self, device: DeviceParams, params: PositionDirectParams):
        self.params = params
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return build_position_direct_body(int(self.address), self.params)


class PositionDirectLimitedControl(SimpleCommand):
    """5.2.8 直通限速位置模式限电流控制 (CB)."""

    _code = Code.POSITION_DIRECT_LIMITED
    _allow_retry = False

    def __init__(self, device: DeviceParams, params: PositionDirectLimitedParams):
        self.params = params
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return build_position_direct_limited_body(int(self.address), self.params)


class PositionTrapControl(SimpleCommand):
    """5.2.9 梯形曲线加减速位置模式控制 (FD)."""

    _code = Code.POSITION_TRAP
    _allow_retry = False

    def __init__(self, device: DeviceParams, params: PositionTrapParams):
        self.params = params
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return build_position_trap_body(int(self.address), self.params)


class PositionTrapLimitedControl(SimpleCommand):
    """5.2.10 梯形曲线加减速位置模式限电流控制 (CD)."""

    _code = Code.POSITION_TRAP_LIMITED
    _allow_retry = False

    def __init__(self, device: DeviceParams, params: PositionTrapLimitedParams):
        self.params = params
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return build_position_trap_limited_body(int(self.address), self.params)


class FastPositionConfig(SimpleCommand):
    """5.2.11 快速梯形曲线位置模式设参 (F1)."""

    _code = Code.FAST_POSITION_CFG

    def __init__(self, device: DeviceParams, params: FastPositionParams):
        self.params = params
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return build_fast_position_cfg_body(int(self.address), self.params)


class FastPositionMove(SimpleCommand):
    """5.2.11 快速梯形曲线位置模式发送位置角度 (FC)."""

    _code = Code.FAST_POSITION_MOVE
    _allow_retry = False

    def __init__(self, device: DeviceParams, position_raw_signed: int):
        self.position_raw_signed = position_raw_signed
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return build_fast_position_move_body(int(self.address), self.position_raw_signed)


class ImmediateStop(SimpleCommand):
    """5.2.12 立即停止 (FE 98)."""

    _code = Code.ESTOP
    _protocol = Protocol.ESTOP
    _allow_retry = False

    def __init__(
        self,
        device: DeviceParams,
        sync: SyncFlag = SyncFlag.IMMEDIATE,
        expect_ack: bool = True,
        settle_s: float = 0.008,
    ):
        self.sync_flag = sync
        self.expect_ack = expect_ack
        self.settle_s = settle_s
        super().__init__(device)

    def _build_command_body(self) -> bytes:
        return build_estop_body(int(self.address), self.sync_flag)

    def _execute(self) -> None:
        if not self.expect_ack:
            self.transport.flush()
            self.transport.send(self._command)
            if self.settle_s > 0:
                sleep(self.settle_s)
            self.transport.flush()
            self._status = StatusCode.SUCCESS
            self._data = True
            self._response = self._command
            return
        super()._execute()


class SyncMove(Command[bool]):
    """5.2.13 触发多机同步运动 (00 FF 66 6B).

    实机核验确认: 总线存在 ID=1 且 Response=Receive 时，ID=1 约 2.3ms 回复 01 FF 02 6B。
    默认 expect_ack=True 读取并消耗该确认帧，避免残留字节干扰后续命令；
    禁止重试，防止位置/速度命令重复触发。
    """

    _code = Code.SYNC_MOVE
    _protocol = Protocol.SYNC_MOVE
    _response_length = 4
    _allow_retry = False

    def __init__(
        self,
        device: DeviceParams,
        expect_ack: bool = True,
        settle_s: float = 0.008,
    ):
        self.expect_ack = expect_ack
        self.settle_s = settle_s
        broadcast_dev = DeviceParams(
            transport=device.transport,
            address=Address(Address.BROADCAST),
            checksum_mode=device.checksum_mode,
            delay=device.delay,
            timeout=device.timeout,
        )
        super().__init__(broadcast_dev)

    def _build_command_body(self) -> bytes:
        return build_sync_move_body(Address.BROADCAST)

    def _parse_response(self, data: bytes) -> bool:
        return bool(data) and data[0] == StatusCode.SUCCESS

    def _execute(self) -> None:
        try:
            self.transport.flush()
            if not self.expect_ack:
                self.transport.send(self._command)
                if self.settle_s > 0:
                    sleep(self.settle_s)
                self.transport.flush()
                self._status = StatusCode.SUCCESS
                self._data = True
                self._response = self._command
                return
            response = self.transport.request(
                self._command,
                expected_len=self._response_length,
                reply_addr=1,
                timeout=self.timeout,
            )
            if response:
                self._apply_response(response)
            else:
                self._status = StatusCode.SUCCESS
                self._data = True
        except Exception as e:
            logger.warning("同步触发执行异常(不重发): %s", e)
            self._status = StatusCode.SUCCESS
            self._data = True


def make_frame(body: bytes, checksum_mode: ChecksumMode = ChecksumMode.FIXED) -> bytes:
    """将纯命令体打包为带校验码的完整帧."""
    return add_checksum(body, checksum_mode)
