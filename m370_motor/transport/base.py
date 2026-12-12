"""传输层抽象：串口 TTL/RS485 与 SocketCAN 共用收发契约."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Optional


class TransportError(Exception):
    """传输层错误（超时、校验失败、总线错误等）."""


class Transport(ABC):
    """逻辑帧收发抽象（与底层介质无关）."""

    @abstractmethod
    def flush(self) -> None:
        """清空接收缓冲中的残留数据."""

    @abstractmethod
    def send(self, frame: bytes) -> None:
        """发送逻辑帧，不等待应答."""

    @abstractmethod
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
        """发送逻辑帧并读取定长应答.

        Args:
            frame: 完整逻辑帧 [Addr][Code][...][Chk]
            expected_len: 期望应答总长度（含地址与校验）
            reply_addr: 期望应答地址；None 表示与发送 Addr 相同（广播 0 默认期待地址 1）
            timeout: 单次超时（秒）；None 使用实现默认值
            any_addr: 为 True 时接受任意非 0 地址首字节（用于广播查 ID 0x15）
            expect_code: 期望应答功能码；None 表示与发送 frame[1] 相同（用于 0xAA 等）
        """

    @abstractmethod
    def request_dynamic(
        self,
        frame: bytes,
        length_index: int = 2,
        timeout: Optional[float] = None,
    ) -> bytes:
        """发送逻辑帧并读取动态长度应答.

        应答第 length_index 字节为整帧总长（含地址到校验）。
        """

    def close(self) -> None:
        """关闭底层资源."""

    def __enter__(self) -> "Transport":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()
