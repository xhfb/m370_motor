"""传输层导出."""

from .base import Transport, TransportError
from .serial import SerialTransport

__all__ = ["Transport", "TransportError", "SerialTransport", "CanTransport", "CanBus", "CanBusError"]


def __getattr__(name: str):
    if name in ("CanTransport", "CanBus", "CanBusError"):
        from .can import CanBus, CanBusError, CanTransport

        return {
            "CanTransport": CanTransport,
            "CanBus": CanBus,
            "CanBusError": CanBusError,
        }[name]
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
