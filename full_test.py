#!/usr/bin/env python3
"""ZDT M370 单机冒烟与全项功能测试脚本 (参考 x42s_stepper/full_test.py).

用法:
  python full_test.py COM49
  python full_test.py COM49 --baud 115200 --addr 1 --move
  python full_test.py COM49 --baud 115200 --addr 2 --move
"""

from __future__ import annotations

import argparse
import sys
import time
import traceback
from typing import List, Optional

from serial import Serial

from m370_motor import Direction, M370Device, MotionMode


def main(argv: Optional[List[str]] = None) -> int:
    p = argparse.ArgumentParser(description="ZDT M370 single-motor smoke & functional test")
    p.add_argument("port", nargs="?", default="COM49")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--addr", type=int, default=1)
    p.add_argument("--move", action="store_true", help="执行空载运动测试")
    args = p.parse_args(argv)

    print(f"=== ZDT M370 单机测试 | port={args.port} baud={args.baud} addr={args.addr} move={args.move} ===")
    ser = Serial(args.port, args.baud, timeout=0.15)
    time.sleep(0.05)
    fails = 0
    motor: Optional[M370Device] = None

    try:
        motor = M370Device(ser, address=args.addr)
        ver = motor.version
        assert ver is not None
        print(
            f"[1] 版本: FW={ver.firmware_version_str} (raw={ver.firmware_raw}), "
            f"HW={ver.hardware_series_str} {ver.hardware_version_str} (raw=0x{ver.hardware_raw:04X})"
        )

        ratio = motor.get_gear_ratio()
        pid = motor.get_pid()
        cfg = motor.get_config()
        st = motor.get_system_status()
        pwm = motor.get_pwm_params()
        hp = motor.get_home_params()
        col_ang = motor.get_collision_return_angle()

        assert ratio is not None, "读取减速比 0x47 失败"
        assert pid is not None, "读取 PID 0x21 失败"
        assert cfg is not None, "读取配置 0x42 失败"
        assert st is not None, "读取系统状态 0x43 失败"
        assert pwm is not None, "读取脉宽参数 0x4D 失败"
        assert hp is not None, "读取回零参数 0x22 失败"

        print(f"    减速比(0x47): {ratio:.2f}")
        print(
            f"    PID(0x21): pTkp={pid.trap_pos_kp}, pBkp={pid.direct_pos_kp}, "
            f"vkp={pid.vel_kp}, vki={pid.vel_ki}"
        )
        print(
            f"    配置(0x42): Ma={cfg.max_current_ma}mA, Vmax={cfg.max_speed_rpm}RPM, "
            f"CurBW={cfg.current_loop_bw}, Baud={cfg.uart_baud.value_hz}, "
            f"Clog={cfg.stall_protect.name}({cfg.stall_speed_rpm}RPM/{cfg.stall_current_ma}mA/{cfg.stall_time_ms}ms), "
            f"PosWin={cfg.position_window_deg:.1f}°"
        )
        print(
            f"    状态(0x43): Vbus={st.bus_voltage_mv/1000:.3f}V, Ibus={st.bus_current_ma}mA, "
            f"Iph={st.phase_current_ma}mA, Temp={st.temperature_c}°C, Pos={st.realtime_position_deg:.1f}°, "
            f"Spd={st.realtime_speed_rpm:.1f}RPM, EncRaw={st.encoder_raw}, "
            f"Cal={st.homing_status.calibrated}, En={st.motor_status.enabled}"
        )
        print(
            f"    脉宽(0x4D): mode={pwm.mode.name}, {pwm.min_pulse_us}..{pwm.max_pulse_us}us -> "
            f"{pwm.min_value}..{pwm.max_value}"
        )
        print(
            f"    回零(0x22/0x3F): mode={hp.mode.name}, dir={hp.direction.name}, "
            f"spd={hp.speed_rpm}RPM, col_ret={col_ang}°"
        )

        # 单项读取核对
        vbus = motor.get_bus_voltage()
        temp_39 = motor.get_temperature()
        enc_29 = motor.get_encoder_raw()
        io = motor.get_io_status()
        print(f"    单项读取: Vbus(24)={vbus}mV, Temp(39)={temp_39}°C, Enc(29)={enc_29}, IO(3D)=0x{io.raw:02X}")

        if args.move:
            if st.motor_status.stall_protected:
                print("    检测到堵转保护，先解除:", motor.clear_protection())
            assert motor.enable(), "使能失败"
            assert motor.zero_position(), "位置清零失败"
            time.sleep(0.05)

            print("[2] 速度模式 (F6) & 限流速度模式 (C6)")
            assert motor.jog(120.0, direction=Direction.CW, acceleration=1500), "F6 失败"
            time.sleep(0.45)
            spd_f6 = motor.get_realtime_speed()
            print(f"    F6 +120RPM -> 实测 {spd_f6:+.1f} RPM")

            assert motor.jog(-120.0, acceleration=1500, max_current_ma=1200), "C6 失败"
            time.sleep(0.45)
            spd_c6 = motor.get_realtime_speed()
            print(f"    C6 -120RPM(限流1200mA) -> 实测 {spd_c6:+.1f} RPM")
            assert motor.stop(), "FE 停止失败"
            time.sleep(0.25)

            print("[3] 直通位置 (FB/CB) & 梯形位置 (FD/CD)")
            assert motor.zero_position()
            assert motor.move_position(
                90.0, speed_rpm=180.0, mode="direct", motion_mode=MotionMode.ABSOLUTE
            ), "FB 失败"
            assert motor.wait_position_reached(timeout=5.0), "FB 等待到位超时"
            print(f"    FB -> 90.0° 实测: {motor.get_realtime_position():.1f}°")

            assert motor.move_position(
                180.0, speed_rpm=180.0, mode="direct", motion_mode=MotionMode.ABSOLUTE, max_current_ma=1200
            ), "CB 失败"
            assert motor.wait_position_reached(timeout=5.0), "CB 等待到位超时"
            print(f"    CB -> 180.0° 实测: {motor.get_realtime_position():.1f}°")

            assert motor.move_position(
                360.0, speed_rpm=200.0, mode="trap", acceleration=1500, motion_mode=MotionMode.ABSOLUTE
            ), "FD 失败"
            assert motor.wait_position_reached(timeout=5.0), "FD 等待到位超时"
            print(f"    FD -> 360.0° 实测: {motor.get_realtime_position():.1f}°")

            assert motor.move_position(
                0.0,
                speed_rpm=200.0,
                mode="trap",
                acceleration=1500,
                motion_mode=MotionMode.ABSOLUTE,
                max_current_ma=1200,
            ), "CD 失败"
            assert motor.wait_position_reached(timeout=5.0), "CD 等待到位超时"
            print(f"    CD -> 0.0° 实测: {motor.get_realtime_position():.1f}°")

            print("[4] 快速梯形位置模式 (F1 + FC)")
            assert motor.configure_fast_position(
                speed_rpm=200.0, acceleration=1500, motion_mode=MotionMode.ABSOLUTE, max_current_ma=1500
            ), "F1 失败"
            assert motor.move_fast_degrees(180.0), "FC +180 失败"
            assert motor.wait_position_reached(timeout=5.0), "FC +180 到位超时"
            print(f"    FC +180.0° 实测: {motor.get_realtime_position():.1f}°")
            assert motor.move_fast_degrees(0.0), "FC 0 失败"
            assert motor.wait_position_reached(timeout=5.0), "FC 0 到位超时"
            print(f"    FC 0.0° 实测: {motor.get_realtime_position():.1f}°")

            print("[5] 限速力矩模式 (C5)")
            assert motor.torque(400, direction=Direction.CW, slope=2000, max_speed_rpm=100.0), "C5 失败"
            time.sleep(0.4)
            st_c5 = motor.get_system_status()
            print(
                f"    C5 400mA(限速100RPM) -> 实测 {st_c5.realtime_speed_rpm:+.1f} RPM, "
                f"Iph={st_c5.phase_current_ma}mA"
            )
            assert motor.stop()
            time.sleep(0.25)

        print("RESULT: PASS")
    except Exception:
        traceback.print_exc()
        fails += 1
        print("RESULT: FAIL")
    finally:
        try:
            if motor is not None:
                motor.stop()
        except Exception:
            pass
        ser.close()

    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
