"""ZDT M370 FOC 全闭环直流减速电机配置常量与校验算法.

基于《ZDT_M370 FOC全闭环直流减速电机用户手册 V1.0.0_260820》。
"""

from dataclasses import dataclass, field
from enum import IntEnum


class ExtendedIntEnum(IntEnum):
    """扩展的整数枚举，支持单字节序列化."""

    @property
    def bytes(self) -> bytes:
        return self.value.to_bytes(1, "big")


@dataclass(frozen=True)
class SystemConstants:
    """系统默认通信常量."""

    SERIAL_TIMEOUT: float = field(default=0.15)
    MAX_RETRIES: int = field(default=3)
    DEFAULT_BAUDRATE: int = field(default=115200)


class Code(ExtendedIntEnum):
    """命令功能码 - ZDT M370 V1.0.0 (第 5 章全集)."""

    # 5.1 触发动作命令
    CAL_ENCODER = 0x06  # 触发校准
    RESTART = 0x08  # 重启电机
    ZERO_POSITION = 0x0A  # 将当前位置角度清零
    RESTORE_DEFAULTS = 0x0C  # 恢复默认参数
    CLEAR_PROTECTION = 0x0E  # 解除堵转/过流保护
    FACTORY_RESET = 0x0F  # 恢复出厂设置

    # 5.2 运动控制命令
    MULTI_MOTOR = 0xAA  # 多电机命令
    ENABLE = 0xF3  # 电机使能控制
    TORQUE = 0xF5  # 力矩模式控制
    TORQUE_LIMITED = 0xC5  # 力矩模式限速控制
    JOG = 0xF6  # 速度模式控制
    JOG_CURRENT_LIMIT = 0xC6  # 速度模式限电流控制
    POSITION_DIRECT = 0xFB  # 直通限速位置模式控制
    POSITION_DIRECT_LIMITED = 0xCB  # 直通限速位置模式限电流控制
    POSITION_TRAP = 0xFD  # 梯形曲线加减速位置模式控制
    POSITION_TRAP_LIMITED = 0xCD  # 梯形曲线加减速位置模式限电流控制
    FAST_POSITION_CFG = 0xF1  # 快速梯形曲线位置模式设参
    FAST_POSITION_MOVE = 0xFC  # 快速梯形曲线位置模式发送位置角度
    ESTOP = 0xFE  # 立即停止
    SYNC_MOVE = 0xFF  # 触发多机同步运动

    # 5.3 原点回零命令
    SET_HOME_ZERO = 0x93  # 设置单圈回零的零点位置
    HOME = 0x9A  # 触发回零
    STOP_HOME = 0x9C  # 强制中断并退出回零操作
    GET_HOME_STATUS = 0x3B  # 读取回零状态标志
    GET_HOME_PARAM = 0x22  # 读取回零参数
    SET_HOME_PARAM = 0x4C  # 修改回零参数
    GET_COLLISION_RETURN_ANGLE = 0x3F  # 读取碰撞回零返回角度
    SET_COLLISION_RETURN_ANGLE = 0x5C  # 修改碰撞回零返回角度

    # 5.4 读取系统参数命令
    TIMED_RETURN = 0x11  # 定时主动上报信息命令
    GET_VERSION = 0x1F  # 读取固件版本和硬件版本
    GET_BUS_VOLTAGE = 0x24  # 读取总线电压
    GET_BUS_CURRENT = 0x26  # 读取总线电流
    GET_PHASE_CURRENT = 0x27  # 读取力矩电流(相电流)
    GET_ENCODER_RAW = 0x29  # 读取编码器原始值(线性化编码器值 0-65535)
    GET_PULSE_COUNT = 0x32  # 读取输入脉冲数
    GET_TARGET_POSITION = 0x33  # 读取电机目标位置
    GET_REALTIME_TARGET = 0x34  # 读取电机实时设定的目标位置
    GET_REALTIME_SPEED = 0x35  # 读取电机实时转速
    GET_REALTIME_POSITION = 0x36  # 读取电机实时位置
    GET_POSITION_ERROR = 0x37  # 读取电机位置误差
    GET_TEMPERATURE = 0x39  # 读取驱动温度
    GET_MOTOR_STATUS = 0x3A  # 读取电机状态标志
    GET_HOME_MOTOR_STATUS = 0x3C  # 读取回零状态标志 + 电机状态标志
    GET_IO_STATUS = 0x3D  # 读取引脚 IO 电平状态

    # 5.5 读写驱动参数命令
    BROADCAST_GET_ID = 0x15  # 广播读取 ID 地址
    SET_ID = 0xAE  # 修改电机 ID/地址
    SET_MICROSTEP = 0x84  # 修改细分值
    GET_PID = 0x21  # 读取 PID 参数
    SET_PID = 0x4A  # 修改 PID 参数
    GET_GEAR_RATIO = 0x47  # 读取减速比
    SET_GEAR_RATIO = 0x6A  # 修改减速比
    GET_PWM_PARAM = 0x4D  # 读取脉宽控制参数
    SET_PWM_PARAM = 0x69  # 修改脉宽控制参数

    # 5.6 上电自动运行命令
    SET_AUTO_RUN = 0xF7  # 存储一组速度参数，上电自动运行

    # 5.7 读取/修改所有驱动参数命令
    GET_SYS_STATUS = 0x43  # 读取系统状态参数
    GET_CONFIG = 0x42  # 读取驱动配置参数
    SET_CONFIG = 0x48  # 修改驱动配置参数


class Protocol(ExtendedIntEnum):
    """协议辅助码 (第 5 章)."""

    # 5.1 触发动作命令
    CAL_ENCODER = 0x45
    RESTART = 0x97
    ZERO_POSITION = 0x6D
    RESTORE_DEFAULTS = 0x3C
    CLEAR_PROTECTION = 0x52
    FACTORY_RESET = 0x5F

    # 5.2 运动控制命令
    ENABLE = 0xAB
    ESTOP = 0x98
    SYNC_MOVE = 0x66

    # 5.3 原点回零命令
    SET_HOME_ZERO = 0x88
    STOP_HOME = 0x48
    SET_HOME_PARAM = 0xAE
    SET_COLLISION_RETURN_ANGLE = 0xAC

    # 5.4 定时主动上报
    TIMED_RETURN = 0x18

    # 5.5 读写驱动参数
    SET_ID = 0x4B
    SET_MICROSTEP = 0x8A
    SET_PID = 0xC3
    SET_GEAR_RATIO = 0x51
    SET_PWM_PARAM = 0x16

    # 5.6 上电自动运行
    SET_AUTO_RUN = 0x1C

    # 5.7 读取/修改所有驱动参数
    GET_SYS_STATUS = 0x7A
    GET_CONFIG = 0x6C
    SET_CONFIG = 0xD1


class StatusCode(ExtendedIntEnum):
    """返回状态码 (§4.1.2)."""

    FIXED_CHECKSUM = 0x6B  # 固定校验码
    SUCCESS = 0x02  # 命令正确
    AT_ZERO = 0x12  # 当前就在零点处或左限位已触发，电机不动
    LIMIT_TRIGGERED = 0x22  # 右限位已触发，电机不动
    PARAM_ERROR = 0xE2  # 命令参数错误或条件不满足(低压/堵转/过流等)
    FORMAT_ERROR = 0xEE  # 命令格式错误
    ACTION_COMPLETE = 0x9F  # 动作执行完成(到位/回零完成/夹爪夹紧主动返回)


class ChecksumMode(ExtendedIntEnum):
    """通讯校验方式 (§5.7.3)."""

    FIXED = 0  # 固定 0x6B
    XOR = 1  # 异或校验
    CRC8 = 2  # CRC-8 校验
    MODBUS = 3  # Modbus-RTU 协议 (单独协议栈)

    default = FIXED


class Address(int):
    """电机地址 (1-255, 0 为广播地址)."""

    BROADCAST = 0
    MIN = 0
    MAX = 255
    DEFAULT = 1

    def __new__(cls, value: int = DEFAULT) -> "Address":
        if not cls.MIN <= value <= cls.MAX:
            raise ValueError(f"地址必须在 {cls.MIN} 到 {cls.MAX} 之间，当前为 {value}")
        return super().__new__(cls, value)

    @property
    def bytes(self) -> bytes:
        return self.to_bytes(1, "big")


class Direction(ExtendedIntEnum):
    """运动方向 / 符号位."""

    CW = 0  # 顺时针 / 正
    CCW = 1  # 逆时针 / 负

    default = CW


class SyncFlag(ExtendedIntEnum):
    """多机同步标志."""

    IMMEDIATE = 0  # 立即执行
    SYNC = 1  # 先缓存，等待 FF 66 同步触发

    default = IMMEDIATE


class StoreFlag(ExtendedIntEnum):
    """掉电保存标志."""

    NO_STORE = 0  # 不存储
    STORE = 1  # 存储(掉电不丢失)

    default = NO_STORE


class EnableFlag(ExtendedIntEnum):
    """使能状态."""

    DISABLE = 0  # 不使能(松轴)
    ENABLE = 1  # 使能(锁轴)

    default = ENABLE


class MotionMode(ExtendedIntEnum):
    """位置运动模式 (§5.2.8 / §5.2.10)."""

    RELATIVE_LAST = 0  # 相对上一输入目标位置进行相对位置运动
    ABSOLUTE = 1  # 相对坐标零点进行绝对位置运动
    RELATIVE_CURRENT = 2  # 相对当前实时位置进行相对位置运动

    default = RELATIVE_LAST


class HomingMode(ExtendedIntEnum):
    """回零模式 (§5.3.2 / §5.3.6)."""

    NEAREST = 0  # 单圈就近回零 (减速电机基本无作用)
    DIRECTION = 1  # 单圈方向回零
    COLLISION = 2  # 多圈无限位碰撞回零 (Senless)
    LIMIT_SWITCH = 3  # 多圈有限位开关回零 (EndStop)

    default = COLLISION


class BaudRate(ExtendedIntEnum):
    """串口通讯波特率 (§5.7.3)."""

    BAUD_9600 = 0
    BAUD_19200 = 1
    BAUD_25000 = 2
    BAUD_38400 = 3
    BAUD_57600 = 4
    BAUD_115200 = 5
    BAUD_256000 = 6
    BAUD_512000 = 7
    BAUD_921600 = 8

    default = BAUD_115200

    @property
    def value_hz(self) -> int:
        rates = [9600, 19200, 25000, 38400, 57600, 115200, 256000, 512000, 921600]
        return rates[self.value]


class CanRate(ExtendedIntEnum):
    """CAN 通讯速率 (§5.7.3)."""

    CAN_10K = 0
    CAN_20K = 1
    CAN_50K = 2
    CAN_83K = 3
    CAN_100K = 4
    CAN_125K = 5
    CAN_250K = 6
    CAN_500K = 7
    CAN_800K = 8
    CAN_1M = 9

    default = CAN_500K


class ResponseMode(ExtendedIntEnum):
    """控制命令应答方式 (§5.7.3)."""

    NONE = 0  # 不返回任何命令
    RECEIVE = 1  # 只返回确认收到命令(默认)
    REACHED = 2  # 只返回到位/回零完成/夹爪夹紧命令
    BOTH = 3  # 既返回确认收到命令，也返回动作完成命令
    OTHER = 4  # 位置模式返回动作完成命令，其他控制动作命令返回确认收到命令

    default = RECEIVE


class StallProtect(ExtendedIntEnum):
    """堵转保护模式 (§5.7.3)."""

    DISABLE = 0  # 关闭堵转保护
    ENABLE = 1  # 使能堵转保护(默认)
    AUTO_ZERO = 2  # 堵转后复位为零点而不关闭电机(不松轴)

    default = ENABLE


class PulsePortMode(ExtendedIntEnum):
    """脉冲端口复用模式 (M370 §5.7.3, 注意枚举值与 X42S 不同)."""

    PUL_OFF = 0  # 关闭脉冲端口
    PUL_ENA = 1  # 脉冲控制模式(默认)
    ESI_RCO = 2  # En 限位回零输入, Dir 到位输出
    PLR_ESI = 3  # En/Stp 左右限位开关输入, Dir 到位输出
    PUL_WID = 4  # Stp 脉宽输入, En 使能控制, Dir 到位输出

    default = PUL_ENA


class SerialPortMode(ExtendedIntEnum):
    """通讯端口复用模式 (M370 §5.7.3)."""

    RXTX_OFF = 0  # 关闭通讯端口
    ESI_ALO = 1  # R/A/H 限位输入/复位堵转, T/B/L 报警输出
    UART_FUN = 2  # 串口通讯功能(默认)
    CAN_MAP = 3  # CAN 通讯功能(需插 CAN 小板)
    ULR_ESI = 4  # R/A/H 和 T/B/L 复用为左右限位开关输入

    default = UART_FUN


class EnableLevel(ExtendedIntEnum):
    """En 引脚有效电平 (§5.7.3)."""

    LOW = 0  # 低电平有效
    HIGH = 1  # 高电平有效
    HOLD = 2  # 一直有效(默认)

    default = HOLD


class DirLevel(ExtendedIntEnum):
    """Dir 引脚有效电平 (§5.7.3)."""

    CW = 0  # 顺时针(默认)
    CCW = 1  # 逆时针

    default = CW


class PwmControlMode(ExtendedIntEnum):
    """脉宽控制模式 (§5.5.9)."""

    TORQUE = 0  # 脉宽力矩控制模式
    SPEED = 1  # 脉宽速度控制模式
    POSITION = 2  # 脉宽位置控制模式(默认)

    default = POSITION


class HardwareSeries(ExtendedIntEnum):
    """硬件板卡系列 (§5.4.2)."""

    M370 = 3
    M520 = 4


# CRC-8 查找表 (手册第 7 章附录 7.1, 256 字节完整核对)
CRC8_TABLE = bytes([
    0x00, 0x5E, 0xBC, 0xE2, 0x61, 0x3F, 0xDD, 0x83,  # 0
    0xC2, 0x9C, 0x7E, 0x20, 0xA3, 0xFD, 0x1F, 0x41,  # 8
    0x9D, 0xC3, 0x21, 0x7F, 0xFC, 0xA2, 0x40, 0x1E,  # 16
    0x5F, 0x01, 0xE3, 0xBD, 0x3E, 0x60, 0x82, 0xDC,  # 24
    0x23, 0x7D, 0x9F, 0xC1, 0x42, 0x1C, 0xFE, 0xA0,  # 32
    0xE1, 0xBF, 0x5D, 0x03, 0x80, 0xDE, 0x3C, 0x62,  # 40
    0xBE, 0xE0, 0x02, 0x5C, 0xDF, 0x81, 0x63, 0x3D,  # 48
    0x7C, 0x22, 0xC0, 0x9E, 0x1D, 0x43, 0xA1, 0xFF,  # 56
    0x46, 0x18, 0xFA, 0xA4, 0x27, 0x79, 0x9B, 0xC5,  # 64
    0x84, 0xDA, 0x38, 0x66, 0xE5, 0xBB, 0x59, 0x07,  # 72
    0xDB, 0x85, 0x67, 0x39, 0xBA, 0xE4, 0x06, 0x58,  # 80
    0x19, 0x47, 0xA5, 0xFB, 0x78, 0x26, 0xC4, 0x9A,  # 88
    0x65, 0x3B, 0xD9, 0x87, 0x04, 0x5A, 0xB8, 0xE6,  # 96
    0xA7, 0xF9, 0x1B, 0x45, 0xC6, 0x98, 0x7A, 0x24,  # 104
    0xF8, 0xA6, 0x44, 0x1A, 0x99, 0xC7, 0x25, 0x7B,  # 112
    0x3A, 0x64, 0x86, 0xD8, 0x5B, 0x05, 0xE7, 0xB9,  # 120
    0x8C, 0xD2, 0x30, 0x6E, 0xED, 0xB3, 0x51, 0x0F,  # 128
    0x4E, 0x10, 0xF2, 0xAC, 0x2F, 0x71, 0x93, 0xCD,  # 136
    0x11, 0x4F, 0xAD, 0xF3, 0x70, 0x2E, 0xCC, 0x92,  # 144
    0xD3, 0x8D, 0x6F, 0x31, 0xB2, 0xEC, 0x0E, 0x50,  # 152
    0xAF, 0xF1, 0x13, 0x4D, 0xCE, 0x90, 0x72, 0x2C,  # 160
    0x6D, 0x33, 0xD1, 0x8F, 0x0C, 0x52, 0xB0, 0xEE,  # 168
    0x32, 0x6C, 0x8E, 0xD0, 0x53, 0x0D, 0xEF, 0xB1,  # 176
    0xF0, 0xAE, 0x4C, 0x12, 0x91, 0xCF, 0x2D, 0x73,  # 184
    0xCA, 0x94, 0x76, 0x28, 0xAB, 0xF5, 0x17, 0x49,  # 192
    0x08, 0x56, 0xB4, 0xEA, 0x69, 0x37, 0xD5, 0x8B,  # 200
    0x57, 0x09, 0xEB, 0xB5, 0x36, 0x68, 0x8A, 0xD4,  # 208
    0x95, 0xCB, 0x29, 0x77, 0xF4, 0xAA, 0x48, 0x16,  # 216
    0xE9, 0xB7, 0x55, 0x0B, 0x88, 0xD6, 0x34, 0x6A,  # 224
    0x2B, 0x75, 0x97, 0xC9, 0x4A, 0x14, 0xF6, 0xA8,  # 232
    0x74, 0x2A, 0xC8, 0x96, 0x15, 0x4B, 0xA9, 0xF7,  # 240
    0xB6, 0xE8, 0x0A, 0x54, 0xD7, 0x89, 0x6B, 0x35,  # 248
])


def calculate_checksum(data: bytes, mode: ChecksumMode = ChecksumMode.FIXED) -> int:
    """计算单字节校验码 (0x6B / XOR / CRC-8)."""
    if mode == ChecksumMode.FIXED:
        return int(StatusCode.FIXED_CHECKSUM)
    if mode == ChecksumMode.XOR:
        checksum = 0
        for byte in data:
            checksum ^= byte
        return checksum
    if mode == ChecksumMode.CRC8:
        if not data:
            return 0
        crc8 = data[0]
        for b in data[1:]:
            crc8 = CRC8_TABLE[crc8 ^ b]
        return crc8
    raise ValueError(f"不支持的校验模式: {mode!r} (Modbus-RTU 需使用独立协议)")


def add_checksum(data: bytes, mode: ChecksumMode = ChecksumMode.FIXED) -> bytes:
    """在命令体末尾附加校验码字节."""
    return data + bytes([calculate_checksum(data, mode)])
