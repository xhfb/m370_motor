"""串口 Transport：包装 pyserial，线程安全、支持跳过前导杂字节与多校验模式."""

from __future__ import annotations

import logging
import threading
from typing import Optional

from serial import Serial

from ..configs import Address, ChecksumMode, calculate_checksum
from .base import Transport, TransportError

logger = logging.getLogger(__name__)


class SerialTransport(Transport):
    """基于 pyserial.Serial 的线程安全逻辑帧收发."""

    def __init__(
        self,
        serial_connection: Serial,
        checksum_mode: ChecksumMode = ChecksumMode.FIXED,
        timeout: Optional[float] = None,
    ):
        self._serial = serial_connection
        self.checksum_mode = checksum_mode
        self._lock = threading.RLock()
        if timeout is not None:
            self._serial.timeout = timeout

    @property
    def serial(self) -> Serial:
        return self._serial

    def flush(self) -> None:
        with self._lock:
            in_waiting = self._serial.in_waiting
            if in_waiting > 0:
                stale = self._serial.read(in_waiting)
                logger.debug("清空残留数据 (%s 字节): %s", in_waiting, stale.hex())
            self._serial.reset_input_buffer()
            self._serial.reset_output_buffer()

    def send(self, frame: bytes) -> None:
        with self._lock:
            logger.debug("发送命令: %s", frame.hex())
            self._serial.write(frame)
            self._serial.flush()

    def request(
        self,
        frame: bytes,
        expected_len: int,
        reply_addr: Optional[int] = None,
        timeout: Optional[float] = None,
        *,
        any_addr: bool = False,
        expect_code: Optional[int] = None,
    ) -> bytes:
        send_addr = frame[0] if frame else Address.DEFAULT
        expected_addr = send_addr if reply_addr is None else reply_addr
        if not any_addr and expected_addr == Address.BROADCAST:
            expected_addr = 1

        with self._lock:
            old_timeout = self._serial.timeout
            if timeout is not None:
                self._serial.timeout = timeout
            try:
                self.send(frame)
                return self._read_fixed(
                    expected_addr=expected_addr,
                    expected_len=expected_len,
                    frame=frame,
                    any_addr=any_addr,
                    expect_code=expect_code,
                )
            finally:
                if timeout is not None:
                    self._serial.timeout = old_timeout

    def request_dynamic(
        self,
        frame: bytes,
        length_index: int = 2,
        timeout: Optional[float] = None,
    ) -> bytes:
        send_addr = frame[0] if frame else Address.DEFAULT
        expected_addr = 1 if send_addr == Address.BROADCAST else send_addr

        with self._lock:
            old_timeout = self._serial.timeout
            if timeout is not None:
                self._serial.timeout = timeout
            try:
                self.send(frame)
                return self._read_dynamic(expected_addr, length_index, frame)
            finally:
                if timeout is not None:
                    self._serial.timeout = old_timeout

    def read_frame(
        self,
        expected_addr: int,
        expected_code: int,
        expected_len: int,
        timeout: Optional[float] = None,
    ) -> bytes:
        """被动读取一帧电机主动上报数据（用于 0x11 定时上报或 9F 到位回报）."""
        with self._lock:
            old_timeout = self._serial.timeout
            if timeout is not None:
                self._serial.timeout = timeout
            try:
                return self._read_fixed(
                    expected_addr=expected_addr,
                    expected_len=expected_len,
                    frame=bytes([expected_addr, expected_code]),
                    any_addr=False,
                )
            finally:
                if timeout is not None:
                    self._serial.timeout = old_timeout

    def close(self) -> None:
        with self._lock:
            if self._serial and self._serial.is_open:
                self._serial.close()

    def _read_header(
        self,
        expected_addr: int,
        expected_code: int,
        frame: bytes,
        tag: str = "",
        any_addr: bool = False,
    ) -> bytes:
        """扫描匹配的 2 字节帧头 [addr, code]，自动跳过残留/异步帧杂字节."""
        skipped = bytearray()
        prev: Optional[int] = None
        for _ in range(32):
            raw = self._serial.read(1)
            if not raw:
                if skipped:
                    logger.debug("%s跳过非预期字节后超时: %s", tag, skipped.hex())
                raise TransportError("未收到响应")
            b = raw[0]
            if prev is not None and b == expected_code:
                addr_ok = (any_addr and prev != 0) or (not any_addr and prev == expected_addr)
                if addr_ok:
                    # 从 skipped 中剔除刚才作为 prev 暂存的地址字节
                    if len(skipped) > 1:
                        logger.debug(
                            "%s跳过了 %s 个非预期字节: %s, 命令=%s",
                            tag,
                            len(skipped) - 1,
                            bytes(skipped[:-1]).hex(),
                            frame.hex(),
                        )
                    return bytes([prev, b])
            skipped.append(b)
            prev = b

        raise TransportError(
            f"帧头不匹配: 期望 ({expected_addr:02X}, {expected_code:02X}), 跳过了 {skipped.hex()}"
        )

    def _verify_checksum(self, body: bytes, checksum: int) -> None:
        expected = calculate_checksum(body, self.checksum_mode)
        if checksum != expected:
            raise TransportError(
                f"校验码不匹配: 期望 0x{expected:02X}, 收到 0x{checksum:02X}"
            )

    def _read_fixed(
        self,
        expected_addr: int,
        expected_len: int,
        frame: bytes,
        any_addr: bool = False,
        expect_code: Optional[int] = None,
    ) -> bytes:
        expected_code = (frame[1] if len(frame) >= 2 else 0) if expect_code is None else expect_code
        header = self._read_header(expected_addr, expected_code, frame, any_addr=any_addr)

        data_length = expected_len - 3
        data = self._serial.read(data_length) if data_length > 0 else b""
        if data_length > 0 and len(data) < data_length:
            raise TransportError(
                f"数据不完整: 期望 {data_length} 字节, 收到 {len(data)} 字节"
            )

        checksum = self._serial.read(1)
        if not checksum:
            raise TransportError("未收到校验码")

        body = header + data
        self._verify_checksum(body, checksum[0])
        return body + checksum

    def _read_dynamic(
        self, expected_addr: int, length_index: int, frame: bytes
    ) -> bytes:
        tag = "[动态长度] "
        expected_code = frame[1] if len(frame) >= 2 else 0
        prefix = self._read_header(expected_addr, expected_code, frame, tag=tag)

        while len(prefix) <= length_index:
            b = self._serial.read(1)
            if not b:
                raise TransportError("未收到长度字节")
            prefix += b

        total = prefix[length_index]
        remaining = total - len(prefix)
        if remaining < 1:
            raise TransportError(f"非法响应长度: {total}")

        rest = self._serial.read(remaining)
        if len(rest) < remaining:
            raise TransportError(
                f"数据不完整: 期望 {remaining} 字节, 收到 {len(rest)} 字节"
            )

        response = prefix + rest
        body, checksum = response[:-1], response[-1]
        self._verify_checksum(body, checksum)
        return response
