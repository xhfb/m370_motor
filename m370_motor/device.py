"""ZDT M370 高层设备控制类 (参考 x42s_stepper.X42SDevice 风格)."""

from __future__ import annotations

import logging
import time
from typing import List, Optional, Union

from serial import Serial

from .commands import (
    BroadcastGetId,
    CalibrateEncoder,
    ClearProtection,
    CommandError,
    EnableMotor,
    FactoryReset,
    FastPositionConfig,
    FastPositionMove,
    GetBusCurrent,
    GetBusVoltage,
    GetCollisionReturnAngle,
    GetConfig,
    GetEncoderRaw,
    GetGearRatio,
    GetHomeMotorStatus,
    GetHomeParams,
    GetHomeStatus,
    GetIOStatus,
    GetMotorStatus,
    GetPID,
    GetPhaseCurrent,
    GetPositionError,
    GetPulseCount,
    GetPwmParams,
    GetRealtimePosition,
    GetRealtimeSpeed,
    GetRealtimeTarget,
    GetSystemStatus,
    GetTargetPosition,
    GetTemperature,
    GetVersion,
    ImmediateStop,
    MultiMotor,
    PositionDirectControl,
    PositionDirectLimitedControl,
    PositionTrapControl,
    PositionTrapLimitedControl,
    RestartMotor,
    RestoreDefaults,
    SetAutoRun,
    SetCollisionReturnAngle,
    SetConfig,
    SetGearRatio,
    SetHomeParams,
    SetHomeZero,
    SetId,
    SetMicrostep,
    SetPID,
    SetPwmParams,
    SetTimedReturn,
    SpeedControl,
    SpeedCurrentLimitControl,
    StopHoming,
    SyncMove,
    TorqueControl,
    TorqueLimitedControl,
    TriggerHoming,
    ZeroPosition,
    build_command_frame,
    build_enable_body,
    build_estop_body,
    build_fast_position_move_body,
    build_position_direct_body,
    build_position_direct_limited_body,
    build_position_trap_body,
    build_position_trap_limited_body,
    build_speed_body,
    build_speed_current_limit_body,
    build_torque_body,
    build_torque_limited_body,
)
from .configs import (
    Address,
    ChecksumMode,
    Code,
    Direction,
    EnableFlag,
    HomingMode,
    MotionMode,
    StoreFlag,
    SyncFlag,
)
from .parameters import (
    AutoRunParams,
    ConfigParams,
    DeviceParams,
    FastPositionParams,
    HomeMotorStatus,
    HomingParams,
    HomingStatus,
    IOStatus,
    JogCurrentLimitParams,
    JogParams,
    MotorStatus,
    PIDParams,
    PositionDirectLimitedParams,
    PositionDirectParams,
    PositionTrapLimitedParams,
    PositionTrapParams,
    PwmControlParams,
    SystemStatusParams,
    TorqueLimitedParams,
    TorqueParams,
    VersionParams,
)
from .transport.base import Transport
from .transport.serial import SerialTransport
from .units import deg_to_raw, rpm_to_speed_raw

logger = logging.getLogger(__name__)

ConnectionLike = Union[Serial, Transport, DeviceParams]


def _resolve_device_params(
    connection: ConnectionLike,
    address: int = Address.DEFAULT,
    checksum_mode: ChecksumMode = ChecksumMode.FIXED,
    delay: float = 0.0,
    timeout: Optional[float] = None,
) -> DeviceParams:
    if isinstance(connection, DeviceParams):
        return connection
    if isinstance(connection, Transport):
        transport = connection
    elif isinstance(connection, Serial):
        transport = SerialTransport(connection, checksum_mode=checksum_mode, timeout=timeout)
    else:
        raise TypeError(f"不支持的连接类型: {type(connection)!r}，请传入 Serial / Transport / DeviceParams")
    return DeviceParams(
        transport=transport,
        address=Address(address),
        checksum_mode=checksum_mode,
        delay=delay,
        timeout=timeout,
    )


def _split_signed_direction(value: float, direction: Optional[Direction]) -> tuple[Direction, float]:
    """若 direction 为 None，则根据数值正负自动推导 CW(>=0) / CCW(<0)."""
    if direction is not None:
        return direction, abs(value)
    if value < 0:
        return Direction.CCW, abs(value)
    return Direction.CW, abs(value)


class M370Device:
    """ZDT M370 FOC 全闭环直流减速电机高层设备控制类.

    用法示例:
        ser = Serial("COM49", 115200, timeout=0.15)
        tr = SerialTransport(ser)
        m1 = M370Device(tr, address=1)
        m2 = M370Device(tr, address=2)
    """

    def __init__(
        self,
        connection: Union[Serial, Transport],
        address: int = Address.DEFAULT,
        checksum_mode: ChecksumMode = ChecksumMode.FIXED,
        delay: float = 0.0,
        timeout: Optional[float] = None,
        auto_test: bool = True,
    ):
        self._params = _resolve_device_params(
            connection=connection,
            address=address,
            checksum_mode=checksum_mode,
            delay=delay,
            timeout=timeout,
        )
        self._version: Optional[VersionParams] = None
        if auto_test:
            self._version = self.ping()

    # ------------------------------------------------------------------
    # 属性与总线引用
    # ------------------------------------------------------------------

    @property
    def device_params(self) -> DeviceParams:
        return self._params

    @property
    def transport(self) -> Transport:
        return self._params.transport

    @property
    def bus(self) -> Transport:
        """别名，与 x42s_stepper CAN/总线示例兼容."""
        return self._params.transport

    @property
    def address(self) -> int:
        return int(self._params.address)

    @property
    def version(self) -> Optional[VersionParams]:
        return self._version

    @staticmethod
    def _sync_flag(sync: bool) -> SyncFlag:
        return SyncFlag.SYNC if sync else SyncFlag.IMMEDIATE

    @staticmethod
    def _store_flag(store: bool) -> StoreFlag:
        return StoreFlag.STORE if store else StoreFlag.NO_STORE

    # ------------------------------------------------------------------
    # 连接探测与 5.1 触发动作命令
    # ------------------------------------------------------------------

    def ping(self) -> VersionParams:
        """读取固件/硬件版本以验证通信链路."""
        ver = self.get_version()
        if ver is None:
            raise CommandError(f"无法连接电机 ID={self.address}")
        self._version = ver
        return ver

    def calibrate_encoder(self) -> bool:
        """5.1.1 触发校准 (06 45)."""
        return CalibrateEncoder(self._params).is_success

    def restart(self) -> bool:
        """5.1.2 重启电机 (08 97)."""
        return RestartMotor(self._params).is_success

    def zero_position(self) -> bool:
        """5.1.3 将当前位置角度清零 (0A 6D)."""
        return ZeroPosition(self._params).is_success

    def restore_defaults(self) -> bool:
        """5.1.4 恢复默认参数 (0C 3C)."""
        return RestoreDefaults(self._params).is_success

    def clear_protection(self) -> bool:
        """5.1.5 解除堵转/过流保护 (0E 52)."""
        return ClearProtection(self._params).is_success

    def factory_reset(self) -> bool:
        """5.1.6 恢复出厂设置 (0F 5F)."""
        return FactoryReset(self._params).is_success

    # ------------------------------------------------------------------
    # 5.2 运动控制命令
    # ------------------------------------------------------------------

    def enable(self, sync: bool = False) -> bool:
        """5.2.2 使能电机锁轴 (F3 AB 01)."""
        return EnableMotor(self._params, EnableFlag.ENABLE, self._sync_flag(sync)).is_success

    def disable(self, sync: bool = False) -> bool:
        """5.2.2 失能电机松轴 (F3 AB 00)."""
        return EnableMotor(self._params, EnableFlag.DISABLE, self._sync_flag(sync)).is_success

    def stop(self, sync: bool = False) -> bool:
        """5.2.12 立即停止 (FE 98)."""
        return ImmediateStop(self._params, self._sync_flag(sync)).is_success

    def torque(
        self,
        current_ma: int,
        direction: Optional[Direction] = None,
        slope: int = 1000,
        max_speed_rpm: Optional[float] = None,
        sync: bool = False,
    ) -> bool:
        """5.2.3 / 5.2.4 力矩模式控制 (F5) 或限速力矩模式控制 (C5).

        direction=None 时由 current_ma 正负自动推导方向。
        """
        dir_val, mag = _split_signed_direction(float(current_ma), direction)
        cur_int = int(round(mag))
        if max_speed_rpm is not None:
            params = TorqueLimitedParams(
                direction=dir_val,
                slope=slope,
                current_ma=cur_int,
                sync=self._sync_flag(sync),
                max_speed_raw=rpm_to_speed_raw(abs(max_speed_rpm)),
            )
            return TorqueLimitedControl(self._params, params).is_success
        params = TorqueParams(
            direction=dir_val,
            slope=slope,
            current_ma=cur_int,
            sync=self._sync_flag(sync),
        )
        return TorqueControl(self._params, params).is_success

    def jog(
        self,
        speed_rpm: float,
        direction: Optional[Direction] = None,
        acceleration: int = 1000,
        max_current_ma: Optional[int] = None,
        sync: bool = False,
    ) -> bool:
        """5.2.5 / 5.2.6 速度模式控制 (F6) 或限电流速度模式控制 (C6).

        direction=None 时由 speed_rpm 正负自动推导方向。
        """
        dir_val, mag = _split_signed_direction(speed_rpm, direction)
        spd_raw = rpm_to_speed_raw(mag)
        if max_current_ma is not None:
            params = JogCurrentLimitParams(
                direction=dir_val,
                acceleration=acceleration,
                speed_raw=spd_raw,
                sync=self._sync_flag(sync),
                max_current_ma=max_current_ma,
            )
            return SpeedCurrentLimitControl(self._params, params).is_success
        params = JogParams(
            direction=dir_val,
            acceleration=acceleration,
            speed_raw=spd_raw,
            sync=self._sync_flag(sync),
        )
        return SpeedControl(self._params, params).is_success

    # 别名
    set_speed = jog

    def move_position(
        self,
        angle_deg: float,
        speed_rpm: float = 200.0,
        *,
        direction: Optional[Direction] = None,
        mode: str = "trap",
        acceleration: int = 1000,
        deceleration: Optional[int] = None,
        motion_mode: MotionMode = MotionMode.RELATIVE_CURRENT,
        max_current_ma: Optional[int] = None,
        sync: bool = False,
    ) -> bool:
        """5.2.7–5.2.10 位置模式统一入口 (direct: FB/CB, trap: FD/CD).

        Args:
            angle_deg: 目标角度 (度); direction=None 时负值自动映射为 CCW
            speed_rpm: 最大转速 (RPM)
            mode: "trap" (梯形加减速 FD/CD) 或 "direct" (直通限速 FB/CB)
            acceleration: 加速加速度 (RPM/s, 仅 trap 有效)
            deceleration: 减速加速度 (RPM/s, None 时等于 acceleration)
            motion_mode: RELATIVE_LAST / ABSOLUTE / RELATIVE_CURRENT
            max_current_ma: 可选限电流 (mA)，传入时自动使用 CB/CD 命令
            sync: True 表示缓存等待 FF 66 同步触发
        """
        dir_val, mag_deg = _split_signed_direction(angle_deg, direction)
        pos_raw = deg_to_raw(mag_deg)
        spd_raw = rpm_to_speed_raw(abs(speed_rpm))
        sync_flag = self._sync_flag(sync)

        if mode == "direct":
            if max_current_ma is not None:
                p = PositionDirectLimitedParams(
                    direction=dir_val,
                    speed_raw=spd_raw,
                    position_raw=pos_raw,
                    motion_mode=motion_mode,
                    sync=sync_flag,
                    max_current_ma=max_current_ma,
                )
                return PositionDirectLimitedControl(self._params, p).is_success
            p = PositionDirectParams(
                direction=dir_val,
                speed_raw=spd_raw,
                position_raw=pos_raw,
                motion_mode=motion_mode,
                sync=sync_flag,
            )
            return PositionDirectControl(self._params, p).is_success

        if mode == "trap":
            decel = acceleration if deceleration is None else deceleration
            if max_current_ma is not None:
                p = PositionTrapLimitedParams(
                    direction=dir_val,
                    accel=acceleration,
                    decel=decel,
                    max_speed_raw=spd_raw,
                    position_raw=pos_raw,
                    motion_mode=motion_mode,
                    sync=sync_flag,
                    max_current_ma=max_current_ma,
                )
                return PositionTrapLimitedControl(self._params, p).is_success
            p = PositionTrapParams(
                direction=dir_val,
                accel=acceleration,
                decel=decel,
                max_speed_raw=spd_raw,
                position_raw=pos_raw,
                motion_mode=motion_mode,
                sync=sync_flag,
            )
            return PositionTrapControl(self._params, p).is_success

        raise ValueError(f"不支持的位置模式: {mode!r}，请使用 'trap' 或 'direct'")

    def configure_fast_position(
        self,
        speed_rpm: float = 200.0,
        acceleration: int = 1000,
        deceleration: Optional[int] = None,
        motion_mode: MotionMode = MotionMode.ABSOLUTE,
        max_current_ma: int = 2000,
        sync: bool = False,
    ) -> bool:
        """5.2.11 快速梯形曲线位置模式设参 (F1)."""
        decel = acceleration if deceleration is None else deceleration
        params = FastPositionParams(
            accel=acceleration,
            decel=decel,
            max_speed_raw=rpm_to_speed_raw(abs(speed_rpm)),
            motion_mode=motion_mode,
            sync=self._sync_flag(sync),
            max_current_ma=max_current_ma,
        )
        return FastPositionConfig(self._params, params).is_success

    def move_fast_degrees(self, angle_deg: float) -> bool:
        """5.2.11 快速梯形曲线位置模式发送有符号角度 (FC, int32 0.1°)."""
        return FastPositionMove(self._params, deg_to_raw(angle_deg)).is_success

    def wait_position_reached(
        self,
        timeout: float = 10.0,
        poll_interval: float = 0.02,
        min_wait: float = 0.05,
    ) -> bool:
        """轮询电机状态标志 (0x3A) 等待到位标志 Prf_TF 置位."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            elapsed = time.monotonic() - t0
            st = self.get_motor_status()
            if st is not None and st.in_position and elapsed >= min_wait:
                return True
            time.sleep(poll_interval)
        return False

    # ------------------------------------------------------------------
    # 5.3 原点回零命令
    # ------------------------------------------------------------------

    def set_home_zero(self, store: bool = True) -> bool:
        """5.3.1 设置单圈回零的零点位置 (93 88)."""
        return SetHomeZero(self._params, self._store_flag(store)).is_success

    def home(self, mode: HomingMode = HomingMode.COLLISION, sync: bool = False) -> bool:
        """5.3.2 触发回零 (9A)."""
        return TriggerHoming(self._params, mode=mode, sync=self._sync_flag(sync)).is_success

    def stop_home(self) -> bool:
        """5.3.3 强制中断并退出回零操作 (9C 48)."""
        return StopHoming(self._params).is_success

    def get_home_status(self) -> Optional[HomingStatus]:
        """5.3.4 读取回零状态标志 (3B)."""
        return GetHomeStatus(self._params).data

    def get_home_params(self) -> Optional[HomingParams]:
        """5.3.5 读取回零参数 (22)."""
        return GetHomeParams(self._params).data

    def set_home_params(self, params: HomingParams, store: bool = False) -> bool:
        """5.3.6 修改回零参数 (4C AE)."""
        return SetHomeParams(self._params, params, self._store_flag(store)).is_success

    def get_collision_return_angle(self) -> Optional[float]:
        """5.3.7 读取碰撞回零返回角度 (3F, 度)."""
        return GetCollisionReturnAngle(self._params).data

    def set_collision_return_angle(self, angle_deg: float, store: bool = False) -> bool:
        """5.3.8 修改碰撞回零返回角度 (5C AC, 度)."""
        return SetCollisionReturnAngle(
            self._params, deg_to_raw(abs(angle_deg)), self._store_flag(store)
        ).is_success

    def wait_homing_complete(
        self,
        timeout: float = 15.0,
        poll_interval: float = 0.05,
        min_wait: float = 0.1,
    ) -> bool:
        """等待回零完成 (成功返回 True, 失败或超时返回 False)."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            st = self.get_home_status()
            if st is not None and (time.monotonic() - t0) >= min_wait:
                if st.homing_failed:
                    return False
                if not st.homing_in_progress:
                    return True
            time.sleep(poll_interval)
        return False

    # ------------------------------------------------------------------
    # 5.4 读取系统参数 & 定时主动上报
    # ------------------------------------------------------------------

    def set_timed_return(self, info_code: Code, period_ms: int) -> bool:
        """5.4.1 设置定时主动上报 (11 18); period_ms=0 停止上报."""
        return SetTimedReturn(self._params, info_code=info_code, period_ms=period_ms).is_success

    def get_version(self) -> Optional[VersionParams]:
        """5.4.2 读取固件版本和硬件版本 (1F)."""
        return GetVersion(self._params).data

    def get_bus_voltage(self) -> Optional[int]:
        """5.4.3 读取总线电压 (24, mV)."""
        return GetBusVoltage(self._params).data

    def get_bus_current(self) -> Optional[int]:
        """5.4.4 读取总线电流 (26, mA)."""
        return GetBusCurrent(self._params).data

    def get_phase_current(self) -> Optional[int]:
        """5.4.5 读取力矩电流/相电流 (27, mA)."""
        return GetPhaseCurrent(self._params).data

    def get_encoder_raw(self) -> Optional[int]:
        """5.4.6 读取编码器原始值 (29, 0-65535)."""
        return GetEncoderRaw(self._params).data

    def get_pulse_count(self) -> Optional[int]:
        """5.4.7 读取输入脉冲数 (32)."""
        return GetPulseCount(self._params).data

    def get_target_position(self) -> Optional[float]:
        """5.4.8 读取电机目标位置 (33, 度)."""
        return GetTargetPosition(self._params).data

    def get_realtime_target(self) -> Optional[float]:
        """5.4.9 读取电机实时设定的目标位置 (34, 度)."""
        return GetRealtimeTarget(self._params).data

    def get_realtime_speed(self) -> Optional[float]:
        """5.4.10 读取电机实时转速 (35, RPM)."""
        return GetRealtimeSpeed(self._params).data

    def get_temperature(self) -> Optional[int]:
        """5.4.11 读取驱动温度 (39, °C)."""
        return GetTemperature(self._params).data

    def get_realtime_position(self) -> Optional[float]:
        """5.4.12 读取电机实时位置 (36, 度)."""
        return GetRealtimePosition(self._params).data

    def get_position_error(self) -> Optional[float]:
        """5.4.13 读取电机位置误差 (37, 度)."""
        return GetPositionError(self._params).data

    def get_motor_status(self) -> Optional[MotorStatus]:
        """5.4.14 读取电机状态标志 (3A)."""
        return GetMotorStatus(self._params).data

    def get_home_motor_status(self) -> Optional[HomeMotorStatus]:
        """5.4.15 读取回零状态标志 + 电机状态标志 (3C)."""
        return GetHomeMotorStatus(self._params).data

    def get_io_status(self) -> Optional[IOStatus]:
        """5.4.16 读取引脚 IO 电平状态 (3D)."""
        return GetIOStatus(self._params).data

    # ------------------------------------------------------------------
    # 5.5 读写驱动参数 & 5.6 上电自动运行 & 5.7 批量读取/修改
    # ------------------------------------------------------------------

    def set_id(self, new_id: int, store: bool = True) -> bool:
        """5.5.2 修改电机 ID/地址 (AE 4B)."""
        ok = SetId(self._params, new_id=new_id, store=self._store_flag(store)).is_success
        if ok:
            self._params.address = Address(new_id)
        return ok

    def set_microstep(self, microstep: int, store: bool = False) -> bool:
        """5.5.3 修改细分值 (84 8A, 1-256)."""
        return SetMicrostep(self._params, microstep=microstep, store=self._store_flag(store)).is_success

    def get_pid(self) -> Optional[PIDParams]:
        """5.5.4 读取 PID 参数 (21)."""
        return GetPID(self._params).data

    def set_pid(self, params: PIDParams, store: bool = False) -> bool:
        """5.5.5 修改 PID 参数 (4A C3)."""
        return SetPID(self._params, params=params, store=self._store_flag(store)).is_success

    def get_gear_ratio(self) -> Optional[float]:
        """5.5.6 读取减速比 (47)."""
        return GetGearRatio(self._params).data

    def set_gear_ratio(self, ratio: float, store: bool = False) -> bool:
        """5.5.7 修改减速比 (6A 51)."""
        return SetGearRatio(self._params, ratio=ratio, store=self._store_flag(store)).is_success

    def get_pwm_params(self) -> Optional[PwmControlParams]:
        """5.5.8 读取脉宽控制参数 (4D)."""
        return GetPwmParams(self._params).data

    def set_pwm_params(self, params: PwmControlParams, store: bool = False) -> bool:
        """5.5.9 修改脉宽控制参数 (69 16)."""
        return SetPwmParams(self._params, params=params, store=self._store_flag(store)).is_success

    def set_auto_run(
        self,
        speed_rpm: float,
        acceleration: int = 500,
        *,
        direction: Optional[Direction] = None,
        store: bool = True,
        en_pin_control: bool = False,
    ) -> bool:
        """5.6.1 存储/清除上电自动运行速度参数 (F7 1C)."""
        dir_val, mag = _split_signed_direction(speed_rpm, direction)
        params = AutoRunParams(
            store=self._store_flag(store),
            direction=dir_val,
            acceleration=acceleration,
            speed_raw=rpm_to_speed_raw(mag),
            en_pin_control=en_pin_control,
        )
        return SetAutoRun(self._params, params).is_success

    def get_system_status(self) -> Optional[SystemStatusParams]:
        """5.7.1 读取系统状态参数全集 (43 7A, 37 字节)."""
        return GetSystemStatus(self._params).data

    def get_config(self) -> Optional[ConfigParams]:
        """5.7.2 读取驱动配置参数全集 (42 6C, 37 字节)."""
        return GetConfig(self._params).data

    def set_config(self, config: ConfigParams, store: bool = False) -> bool:
        """5.7.3 修改驱动配置参数全集 (48 D1, 37 字节)."""
        return SetConfig(self._params, config=config, store=self._store_flag(store)).is_success

    # ------------------------------------------------------------------
    # 子帧构建器（配合 M370Device.multi_motor 0xAA 使用）
    # ------------------------------------------------------------------

    def build_speed_frame(
        self,
        speed_rpm: float,
        direction: Optional[Direction] = None,
        acceleration: int = 1000,
        max_current_ma: Optional[int] = None,
        sync: bool = False,
    ) -> bytes:
        """构建完整速度控制子帧 (F6 / C6)，供 0xAA 多电机命令使用."""
        dir_val, mag = _split_signed_direction(speed_rpm, direction)
        spd_raw = rpm_to_speed_raw(mag)
        if max_current_ma is not None:
            body = build_speed_current_limit_body(
                self.address,
                JogCurrentLimitParams(
                    direction=dir_val,
                    acceleration=acceleration,
                    speed_raw=spd_raw,
                    sync=self._sync_flag(sync),
                    max_current_ma=max_current_ma,
                ),
            )
        else:
            body = build_speed_body(
                self.address,
                JogParams(
                    direction=dir_val,
                    acceleration=acceleration,
                    speed_raw=spd_raw,
                    sync=self._sync_flag(sync),
                ),
            )
        return build_command_frame(body, self._params.checksum_mode)

    def build_position_frame(
        self,
        angle_deg: float,
        speed_rpm: float = 200.0,
        *,
        direction: Optional[Direction] = None,
        mode: str = "trap",
        acceleration: int = 1000,
        deceleration: Optional[int] = None,
        motion_mode: MotionMode = MotionMode.RELATIVE_CURRENT,
        max_current_ma: Optional[int] = None,
        report_reached: bool = False,
    ) -> bytes:
        """构建完整位置控制子帧 (FB/CB/FD/CD)，供 0xAA 多电机命令使用.

        注：在 0xAA 多电机命令中，位置命令的 sync 字段用于控制到位返回 (0=不返回, 1=到位返回)。
        """
        dir_val, mag_deg = _split_signed_direction(angle_deg, direction)
        pos_raw = deg_to_raw(mag_deg)
        spd_raw = rpm_to_speed_raw(abs(speed_rpm))
        sync_flag = SyncFlag.SYNC if report_reached else SyncFlag.IMMEDIATE

        if mode == "direct":
            if max_current_ma is not None:
                body = build_position_direct_limited_body(
                    self.address,
                    PositionDirectLimitedParams(
                        direction=dir_val,
                        speed_raw=spd_raw,
                        position_raw=pos_raw,
                        motion_mode=motion_mode,
                        sync=sync_flag,
                        max_current_ma=max_current_ma,
                    ),
                )
            else:
                body = build_position_direct_body(
                    self.address,
                    PositionDirectParams(
                        direction=dir_val,
                        speed_raw=spd_raw,
                        position_raw=pos_raw,
                        motion_mode=motion_mode,
                        sync=sync_flag,
                    ),
                )
        elif mode == "trap":
            decel = acceleration if deceleration is None else deceleration
            if max_current_ma is not None:
                body = build_position_trap_limited_body(
                    self.address,
                    PositionTrapLimitedParams(
                        direction=dir_val,
                        accel=acceleration,
                        decel=decel,
                        max_speed_raw=spd_raw,
                        position_raw=pos_raw,
                        motion_mode=motion_mode,
                        sync=sync_flag,
                        max_current_ma=max_current_ma,
                    ),
                )
            else:
                body = build_position_trap_body(
                    self.address,
                    PositionTrapParams(
                        direction=dir_val,
                        accel=acceleration,
                        decel=decel,
                        max_speed_raw=spd_raw,
                        position_raw=pos_raw,
                        motion_mode=motion_mode,
                        sync=sync_flag,
                    ),
                )
        else:
            raise ValueError(f"不支持的位置模式: {mode!r}")
        return build_command_frame(body, self._params.checksum_mode)

    def build_torque_frame(
        self,
        current_ma: int,
        direction: Optional[Direction] = None,
        slope: int = 1000,
        max_speed_rpm: Optional[float] = None,
        sync: bool = False,
    ) -> bytes:
        """构建完整力矩控制子帧 (F5 / C5)，供 0xAA 多电机命令使用."""
        dir_val, mag = _split_signed_direction(float(current_ma), direction)
        cur_int = int(round(mag))
        if max_speed_rpm is not None:
            body = build_torque_limited_body(
                self.address,
                TorqueLimitedParams(
                    direction=dir_val,
                    slope=slope,
                    current_ma=cur_int,
                    sync=self._sync_flag(sync),
                    max_speed_raw=rpm_to_speed_raw(abs(max_speed_rpm)),
                ),
            )
        else:
            body = build_torque_body(
                self.address,
                TorqueParams(
                    direction=dir_val,
                    slope=slope,
                    current_ma=cur_int,
                    sync=self._sync_flag(sync),
                ),
            )
        return build_command_frame(body, self._params.checksum_mode)

    def build_enable_frame(self, enable: bool = True, sync: bool = False) -> bytes:
        body = build_enable_body(
            self.address,
            EnableFlag.ENABLE if enable else EnableFlag.DISABLE,
            self._sync_flag(sync),
        )
        return build_command_frame(body, self._params.checksum_mode)

    def build_stop_frame(self, sync: bool = False) -> bytes:
        body = build_estop_body(self.address, self._sync_flag(sync))
        return build_command_frame(body, self._params.checksum_mode)

    def build_fast_position_move_frame(self, angle_deg: float) -> bytes:
        body = build_fast_position_move_body(self.address, deg_to_raw(angle_deg))
        return build_command_frame(body, self._params.checksum_mode)

    # ------------------------------------------------------------------
    # 总线级静态方法 (广播同步 / 广播急停 / 0xAA 多机 / 广播查 ID)
    # ------------------------------------------------------------------

    @staticmethod
    def sync_move(
        connection: ConnectionLike,
        checksum_mode: ChecksumMode = ChecksumMode.FIXED,
        expect_ack: bool = True,
        settle_s: float = 0.008,
    ) -> bool:
        """5.2.13 广播触发多机同步运动 (00 FF 66 6B)."""
        dev = _resolve_device_params(connection, address=Address.BROADCAST, checksum_mode=checksum_mode)
        return SyncMove(dev, expect_ack=expect_ack, settle_s=settle_s).is_success

    @staticmethod
    def broadcast_stop(
        connection: ConnectionLike,
        checksum_mode: ChecksumMode = ChecksumMode.FIXED,
        expect_ack: bool = True,
    ) -> bool:
        """广播立即停止总线上全部电机 (00 FE 98 00 6B)."""
        dev = _resolve_device_params(connection, address=Address.BROADCAST, checksum_mode=checksum_mode)
        return ImmediateStop(dev, sync=SyncFlag.IMMEDIATE, expect_ack=expect_ack).is_success

    @staticmethod
    def multi_motor(
        connection: ConnectionLike,
        frames: List[bytes],
        checksum_mode: ChecksumMode = ChecksumMode.FIXED,
        expect_ack: bool = True,
        settle_s: float = 0.003,
    ) -> bool:
        """5.2.1 多电机命令 (00 AA <len> <frames...> <chk>)."""
        dev = _resolve_device_params(connection, address=Address.BROADCAST, checksum_mode=checksum_mode)
        return MultiMotor(dev, frames=frames, expect_ack=expect_ack, settle_s=settle_s).is_success

    @staticmethod
    def broadcast_get_id(
        connection: ConnectionLike,
        checksum_mode: ChecksumMode = ChecksumMode.FIXED,
    ) -> Optional[int]:
        """5.5.1 广播读取电机 ID (00 15 6B, 仅单机接线时使用)."""
        dev = _resolve_device_params(connection, address=Address.BROADCAST, checksum_mode=checksum_mode)
        return BroadcastGetId(dev).data
