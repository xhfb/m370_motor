"""ZDT M370 命令基类."""

from __future__ import annotations

import logging
from abc import ABC, abstractmethod
from time import sleep, time
from typing import Generic, Optional, TypeVar

from ..configs import (
    Address,
    Code,
    Protocol,
    StatusCode,
    SystemConstants,
    add_checksum,
)
from ..parameters import DeviceParams
from ..transport.base import TransportError

logger = logging.getLogger(__name__)

T = TypeVar("T")


class CommandError(Exception):
    """命令执行错误."""


class Command(ABC, Generic[T]):
    """命令基类（与 x42s_stepper 保持一致的执行与重试模型）."""

    _code: Code
    _protocol: Optional[Protocol] = None
    _response_length: int = 4  # 默认: Addr + Code + Status + Chk
    _allow_retry: bool = True
    _any_addr: bool = False

    def __init__(self, device: DeviceParams):
        self._timestamp = time()
        self._response: Optional[bytes] = None
        self._data: Optional[T] = None
        self._status: StatusCode = StatusCode.FORMAT_ERROR
        self._raw_status_byte: Optional[int] = None

        self.device = device
        self.address = device.address
        self.checksum_mode = device.checksum_mode
        self.delay = device.delay
        self.timeout = device.timeout
        self.transport = device.transport
        self.serial = device.serial_connection

        self._command = self._build_command()
        self._execute()

    @abstractmethod
    def _build_command_body(self) -> bytes:
        """构建命令体（不含校验码）."""

    @abstractmethod
    def _parse_response(self, data: bytes) -> T:
        """解析数据段（位于 Addr+Code 与末尾校验码之间）."""

    def _build_command(self) -> bytes:
        return add_checksum(self._build_command_body(), self.checksum_mode)

    def _reply_addr(self) -> int:
        return 1 if self.address == Address.BROADCAST else int(self.address)

    def _apply_response(self, response: bytes) -> None:
        self._response = response
        self._status = StatusCode.SUCCESS
        if len(response) >= 3:
            data = response[2:-1]
            if data:
                self._raw_status_byte = data[0]
                self._data = self._parse_response(data)

    def _execute(self) -> None:
        max_retries = SystemConstants().MAX_RETRIES if self._allow_retry else 1
        tries = 0
        while tries < max_retries:
            try:
                self.transport.flush()
                logger.debug("发送命令 (地址=%s): %s", self.address, self._command.hex())
                response = self.transport.request(
                    self._command,
                    expected_len=self._response_length,
                    reply_addr=self._reply_addr(),
                    timeout=self.timeout,
                    any_addr=self._any_addr,
                )
                if response:
                    self._apply_response(response)
                    break
            except Exception as e:
                logger.warning("命令执行失败 (尝试 %s/%s): %s", tries + 1, max_retries, e)
                tries += 1
            if self.delay:
                sleep(self.delay)

        if tries >= max_retries:
            logger.error("命令执行失败: 超过最大重试次数 (%s)", self._code.name)

    @property
    def command_bytes(self) -> bytes:
        """实际发送的完整命令帧."""
        return self._command

    @property
    def response(self) -> Optional[bytes]:
        return self._response

    @property
    def data(self) -> Optional[T]:
        return self._data

    @property
    def raw_status_byte(self) -> Optional[int]:
        return self._raw_status_byte

    @property
    def is_success(self) -> bool:
        return self._status == StatusCode.SUCCESS

    @property
    def status(self) -> str:
        return self._status.name


class SimpleCommand(Command[bool]):
    """返回单字节状态码的命令 (02/12/22/E2/EE/9F)."""

    def _parse_response(self, data: bytes) -> bool:
        st = data[0]
        if st == StatusCode.SUCCESS:
            self._status = StatusCode.SUCCESS
            return True
        if st in (StatusCode.AT_ZERO, StatusCode.LIMIT_TRIGGERED):
            self._status = StatusCode(st)
            logger.warning("零点或限位条件阻止动作 (0x%02X)", st)
            return False
        if st == StatusCode.PARAM_ERROR:
            self._status = StatusCode.PARAM_ERROR
            logger.warning("命令参数错误或保护触发 (0xE2)")
            return False
        if st == StatusCode.ACTION_COMPLETE:
            self._status = StatusCode.ACTION_COMPLETE
            return True
        self._status = StatusCode.FORMAT_ERROR
        logger.warning("命令格式错误或未知状态 (0x%02X)", st)
        return False

    @property
    def is_success(self) -> bool:
        return bool(self._data)


class ReadCommand(Command[T]):
    """无载荷读取命令基类 (Addr + Code + Chk)."""

    def _build_command_body(self) -> bytes:
        return bytes([int(self.address), int(self._code)])


class DynamicLengthCommand(Command[T]):
    """动态长度响应命令基类 (字节 3 为整帧总字节数)."""

    def _execute(self) -> None:
        max_retries = SystemConstants().MAX_RETRIES if self._allow_retry else 1
        tries = 0
        while tries < max_retries:
            try:
                self.transport.flush()
                logger.debug("发送动态命令 (地址=%s): %s", self.address, self._command.hex())
                response = self.transport.request_dynamic(
                    self._command,
                    length_index=2,
                    timeout=self.timeout,
                )
                if response:
                    self._apply_response(response)
                    break
            except (TransportError, Exception) as e:
                logger.warning("动态命令执行失败 (尝试 %s/%s): %s", tries + 1, max_retries, e)
                tries += 1
            if self.delay:
                sleep(self.delay)

        if tries >= max_retries:
            logger.error("动态命令执行失败: 超过最大重试次数 (%s)", self._code.name)
