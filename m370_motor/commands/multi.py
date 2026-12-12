"""ZDT M370 多电机命令 (§5.2.1 0xAA)."""

from __future__ import annotations

import logging
from time import sleep
from typing import List

from ..configs import Address, ChecksumMode, Code, StatusCode, add_checksum
from ..parameters import DeviceParams
from .base import Command

logger = logging.getLogger(__name__)


class MultiMotor(Command[bool]):
    """5.2.1 多电机命令 (00 AA <len:u16> <subframes...> <chk>).

    子命令须为含各自校验码的完整帧。
    运动类子命令仅地址 1 电机回复确认，避免总线冲突。
    禁止重试，防止位置/速度命令重复执行。
    """

    _code = Code.MULTI_MOTOR
    _response_length = 4
    _allow_retry = False

    def __init__(
        self,
        device: DeviceParams,
        frames: List[bytes],
        expect_ack: bool = True,
        settle_s: float = 0.003,
    ):
        if not frames:
            raise ValueError("多电机命令至少需要一条子命令")
        self.frames = frames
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
        payload = b"".join(self.frames)
        # 总字节数 = 地址(1) + 功能码(1) + 长度(2) + 子帧总长 + 外层校验(1)
        total_len = 5 + len(payload)
        return (
            bytes(
                [
                    Address.BROADCAST,
                    int(self._code),
                    (total_len >> 8) & 0xFF,
                    total_len & 0xFF,
                ]
            )
            + payload
        )

    def _parse_response(self, data: bytes) -> bool:
        if not data:
            return True
        return data[0] == StatusCode.SUCCESS

    def _execute(self) -> None:
        try:
            self.transport.flush()
            logger.debug("发送多电机命令: %s", self._command.hex())
            # 实机核验确认: 0xAA 中 ID=1 回复的是其自身子帧功能码 (如 01 F6 02 6B)，而非 01 AA 02 6B
            addr1_code = next(
                (f[1] for f in self.frames if len(f) >= 2 and f[0] == 1),
                None,
            )
            if not self.expect_ack or addr1_code is None:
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
                expect_code=addr1_code,
            )
            if response:
                self._apply_response(response)
            else:
                logger.warning("多电机命令未收到确认，但不会重发")
                self._status = StatusCode.SUCCESS
                self._data = True
        except Exception as e:
            logger.warning("多电机命令执行异常(不重发): %s", e)
            self._status = StatusCode.FORMAT_ERROR
            self._data = False


def build_command_frame(
    body: bytes,
    checksum_mode: ChecksumMode = ChecksumMode.FIXED,
) -> bytes:
    """构建含校验码的完整命令帧（用于 0xAA 多电机子帧）."""
    return add_checksum(body, checksum_mode)
