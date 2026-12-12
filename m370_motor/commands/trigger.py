"""ZDT M370 触发动作命令 (§5.1)."""

from ..configs import Code, Protocol
from ..parameters import DeviceParams
from .base import SimpleCommand


class CalibrateEncoder(SimpleCommand):
    """5.1.1 触发校准 (06 45)."""

    _code = Code.CAL_ENCODER
    _protocol = Protocol.CAL_ENCODER
    _allow_retry = False

    def _build_command_body(self) -> bytes:
        return bytes([int(self.address), int(self._code), int(self._protocol)])


class RestartMotor(SimpleCommand):
    """5.1.2 重启电机 (08 97)."""

    _code = Code.RESTART
    _protocol = Protocol.RESTART
    _allow_retry = False

    def _build_command_body(self) -> bytes:
        return bytes([int(self.address), int(self._code), int(self._protocol)])


class ZeroPosition(SimpleCommand):
    """5.1.3 将当前位置角度清零 (0A 6D)."""

    _code = Code.ZERO_POSITION
    _protocol = Protocol.ZERO_POSITION

    def _build_command_body(self) -> bytes:
        return bytes([int(self.address), int(self._code), int(self._protocol)])


class RestoreDefaults(SimpleCommand):
    """5.1.4 恢复默认参数 (0C 3C, M370 专属)."""

    _code = Code.RESTORE_DEFAULTS
    _protocol = Protocol.RESTORE_DEFAULTS
    _allow_retry = False

    def _build_command_body(self) -> bytes:
        return bytes([int(self.address), int(self._code), int(self._protocol)])


class ClearProtection(SimpleCommand):
    """5.1.5 解除堵转/过流保护 (0E 52)."""

    _code = Code.CLEAR_PROTECTION
    _protocol = Protocol.CLEAR_PROTECTION

    def _build_command_body(self) -> bytes:
        return bytes([int(self.address), int(self._code), int(self._protocol)])


class FactoryReset(SimpleCommand):
    """5.1.6 恢复出厂设置 (0F 5F)."""

    _code = Code.FACTORY_RESET
    _protocol = Protocol.FACTORY_RESET
    _allow_retry = False

    def _build_command_body(self) -> bytes:
        return bytes([int(self.address), int(self._code), int(self._protocol)])
