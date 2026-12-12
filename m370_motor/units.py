"""ZDT M370 物理单位换算工具.

M370 协议单位约定:
  - 位置角度: 原始值单位 0.1°
  - 位置误差: 原始值单位 0.01°
  - 转速: 原始值单位 0.1 RPM (回零/堵转配置中的转速为整数 RPM)
  - 减速比: 原始值单位 0.01 (如 1880 -> 18.80)
  - 碰撞回零返回角度: 原始值单位 0.1°
  - 位置到达窗口: 原始值单位 0.1°
"""

from typing import Tuple


def signed_from_sign_byte(sign: int, magnitude: int) -> int:
    """根据标准符号字节 (00=正, 01=负) 还原有符号整数."""
    return -magnitude if sign == 1 else magnitude


def sign_and_magnitude(value: int) -> Tuple[int, int]:
    """将有符号整数拆为 (sign_byte, magnitude)."""
    if value < 0:
        return 1, -value
    return 0, value


def raw_to_deg(raw: int) -> float:
    """位置原始值 (0.1°) -> 度."""
    return raw / 10.0


def deg_to_raw(deg: float) -> int:
    """度 -> 位置原始值 (round(deg * 10))."""
    return int(round(deg * 10.0))


def error_raw_to_deg(raw: int) -> float:
    """位置误差原始值 (0.01°) -> 度."""
    return raw / 100.0


def error_deg_to_raw(deg: float) -> int:
    """度 -> 位置误差原始值 (round(deg * 100))."""
    return int(round(deg * 100.0))


def speed_raw_to_rpm(raw: int) -> float:
    """速度原始值 (0.1 RPM) -> RPM."""
    return raw / 10.0


def rpm_to_speed_raw(rpm: float) -> int:
    """RPM -> 速度原始值 (round(rpm * 10))."""
    return int(round(rpm * 10.0))


def gear_ratio_raw_to_float(raw: int) -> float:
    """减速比原始值 (0.01) -> 浮点减速比."""
    return raw / 100.0


def gear_ratio_float_to_raw(ratio: float) -> int:
    """浮点减速比 -> 原始值 (round(ratio * 100))."""
    if ratio <= 0:
        raise ValueError(f"减速比必须大于 0，当前为 {ratio}")
    return int(round(ratio * 100.0))


def normalize_microstep(microstep: int) -> int:
    """细分值规范化: 协议 0x00 表示 256 细分."""
    return 256 if microstep == 0 else microstep


def encode_microstep(microstep: int) -> int:
    """将 1..256 细分值编码为协议单字节 (256 -> 0x00)."""
    if not 1 <= microstep <= 256:
        raise ValueError(f"细分值必须在 1-256 之间，当前为 {microstep}")
    return 0 if microstep == 256 else microstep


def signed_position_deg(sign: int, raw: int) -> float:
    """符号字节 + 无符号位置原始值 -> 有符号角度 (度)."""
    return signed_from_sign_byte(sign, 1) * raw_to_deg(raw)


def signed_error_deg(sign: int, raw: int) -> float:
    """符号字节 + 无符号误差原始值 -> 有符号位置误差 (度)."""
    return signed_from_sign_byte(sign, 1) * error_raw_to_deg(raw)


def signed_speed_rpm(sign: int, raw: int) -> float:
    """符号字节 + 无符号速度原始值 -> 有符号转速 (RPM)."""
    return signed_from_sign_byte(sign, 1) * speed_raw_to_rpm(raw)
