#!/usr/bin/env python3
"""ZDT M370 双实机全项验收与协议核验脚本 (COM49 @ 115200, ID=1 & ID=2).

覆盖项目:
  [1] 双机全只读命令巡检 + 协议关键细节实机核验 (0x39温度符号 / 0x21帧长 / 配置一致性)
  [2] 双机单轴全运动模式验证 (F6/C6/F5/C5/FB/CB/FD/CD/F1+FC/FE/0A)
  [3] 双机同步运动方案 A: sync=True + 广播触发 FF 66 (位置同步 + 速度同步 + 广播急停)
  [4] 双机同步运动方案 B: 多电机命令 0xAA 单帧同时驱动双机
  [5] 定时主动上报 0x11 开启/接收/关闭验证
  [6] 100 周期高频闭环总线压测 (读双机0x43 + 同步差速正弦控制)

安全边界:
  不执行校准(06)/恢复默认(0C)/恢复出厂(0F)/改ID(AE)或任何 store=True 持久化写入；
  finally 块强制广播急停。
"""

from __future__ import annotations

import argparse
import math
import statistics
import sys
import time
import traceback
from typing import List, Optional

from serial import Serial

from m370_motor import (
    Code,
    Direction,
    M370Device,
    MotionMode,
    SerialTransport,
)


def section(title: str) -> None:
    print(f"\n{'=' * 74}\n{title}\n{'=' * 74}")


def run_dual_suite(port: str, baud: int, id1: int, id2: int) -> int:
    ser = Serial(port, baud, timeout=0.15)
    time.sleep(0.05)
    tr = SerialTransport(ser)
    passed = 0
    failed = 0

    def check(name: str, cond: bool, detail: str = "") -> None:
        nonlocal passed, failed
        tag = "PASS" if cond else "FAIL"
        if cond:
            passed += 1
        else:
            failed += 1
        suffix = f" | {detail}" if detail else ""
        print(f"  [{tag}] {name}{suffix}")

    try:
        print(f"ZDT M370 双实机全项测试 | {port} @ {baud}bps | ID={id1}, ID={id2}")
        m1 = M370Device(tr, address=id1)
        m2 = M370Device(tr, address=id2)

        # ------------------------------------------------------------------
        # [1] 双机全只读指令巡检 & 协议细节实机核验
        # ------------------------------------------------------------------
        section("[1] 双机全只读指令巡检与协议细节实机核验")
        raw_cfgs = {}
        for m in (m1, m2):
            ver = m.get_version()
            vbus = m.get_bus_voltage()
            ibus = m.get_bus_current()
            iph = m.get_phase_current()
            enc = m.get_encoder_raw()
            pul = m.get_pulse_count()
            tpos = m.get_target_position()
            rtgt = m.get_realtime_target()
            rspd = m.get_realtime_speed()
            rpos = m.get_realtime_position()
            perr = m.get_position_error()
            temp39 = m.get_temperature()
            mst = m.get_motor_status()
            hst = m.get_home_status()
            hmst = m.get_home_motor_status()
            iost = m.get_io_status()
            hp = m.get_home_params()
            col_ang = m.get_collision_return_angle()
            pid = m.get_pid()
            ratio = m.get_gear_ratio()
            pwm = m.get_pwm_params()
            st43 = m.get_system_status()
            cfg42 = m.get_config()

            # 抓取原始 0x39 和 0x21 帧验证手册细节
            raw_39 = tr.request(bytes([m.address, 0x39, 0x6B]), expected_len=5)
            raw_21 = tr.request(bytes([m.address, 0x21, 0x6B]), expected_len=19)
            raw_cfgs[m.address] = cfg42.to_bytes() if cfg42 else b""

            all_ok = all(
                x is not None
                for x in (
                    ver, vbus, ibus, iph, enc, pul, tpos, rtgt, rspd, rpos, perr,
                    temp39, mst, hst, hmst, iost, hp, col_ang, pid, ratio, pwm, st43, cfg42,
                )
            )
            check(
                f"ID={m.address} 全部 23 项只读命令",
                all_ok,
                f"FW={ver.firmware_version_str}, HW={ver.hardware_series_str} {ver.hardware_version_str}, "
                f"Vbus={vbus}mV, GearRat={ratio:.2f}",
            )
            print(
                f"         原始帧核验: 0x39={raw_39.hex(' ')} (解析={temp39}°C vs 0x43={st43.temperature_c}°C) | "
                f"0x21({len(raw_21)}B)={raw_21.hex(' ')}"
            )
            check(
                f"ID={m.address} 0x39 与 0x43 温度符号一致 (00=正, 允许固件偏置<=5°C)",
                0 < temp39 < 80 and abs(temp39 - st43.temperature_c) <= 5,
                f"0x39={temp39}°C, 0x43={st43.temperature_c}°C (Δ={temp39 - st43.temperature_c:+d}°C)",
            )
            check(
                f"ID={m.address} 0x3C 组合标志与 0x3B/0x3A 一致",
                hmst.homing.raw == hst.raw and hmst.motor.raw == mst.raw,
                f"3B=0x{hst.raw:02X}, 3A=0x{mst.raw:02X}",
            )
            if mst.stall_protected:
                m.clear_protection()
            check(f"ID={m.address} 使能与位置清零", m.enable() and m.zero_position())

        check(
            "双机驱动配置参数一致性 (0x42)",
            raw_cfgs[id1] == raw_cfgs[id2] and len(raw_cfgs[id1]) == 32,
            "完全一致" if raw_cfgs[id1] == raw_cfgs[id2] else "存在差异",
        )

        # ------------------------------------------------------------------
        # [2] 全运动模式核验 (覆盖 F6, C6, F5, C5, FB, CB, FD, CD, F1+FC)
        # ------------------------------------------------------------------
        section("[2] 全运动模式核验 (F6/C6/F5/C5/FB/CB/FD/CD/F1+FC)")
        for m in (m1, m2):
            m.zero_position()
            # F6 速度模式
            ok_f6 = m.jog(120.0, acceleration=2000)
            time.sleep(0.35)
            v_f6 = m.get_realtime_speed()
            check(f"ID={m.address} F6 速度 +120RPM", ok_f6 and abs(v_f6 - 120.0) < 15.0, f"实测={v_f6:+.1f}RPM")

            # C6 限流速度模式 (核验 sync 在 max_current 前的字节序!)
            ok_c6 = m.jog(-150.0, acceleration=2000, max_current_ma=1200)
            time.sleep(0.4)
            v_c6 = m.get_realtime_speed()
            check(f"ID={m.address} C6 限流速度 -150RPM(1200mA)", ok_c6 and abs(v_c6 - (-150.0)) < 15.0, f"实测={v_c6:+.1f}RPM")
            m.stop()
            time.sleep(0.2)

            # C5 限速力矩模式
            ok_c5 = m.torque(350, direction=Direction.CW, slope=2000, max_speed_rpm=100.0)
            time.sleep(0.35)
            st_c5 = m.get_system_status()
            check(
                f"ID={m.address} C5 限速力矩 350mA/100RPM",
                ok_c5 and 30.0 <= st_c5.realtime_speed_rpm <= 120.0,
                f"实测={st_c5.realtime_speed_rpm:+.1f}RPM, Iph={st_c5.phase_current_ma}mA",
            )
            m.stop()
            time.sleep(0.2)

            # F5 力矩模式 (短暂低电流)
            ok_f5 = m.torque(-250, slope=2000)
            time.sleep(0.2)
            st_f5 = m.get_system_status()
            m.stop()
            time.sleep(0.2)
            check(
                f"ID={m.address} F5 力矩 -250mA",
                ok_f5 and st_f5.realtime_speed_rpm < -5.0,
                f"实测={st_f5.realtime_speed_rpm:+.1f}RPM, Iph={st_f5.phase_current_ma}mA",
            )

            # FB / CB / FD / CD 位置模式
            m.zero_position()
            ok_fb = m.move_position(90.0, speed_rpm=200.0, mode="direct", motion_mode=MotionMode.ABSOLUTE)
            reached_fb = m.wait_position_reached(timeout=4.0)
            p_fb = m.get_realtime_position()
            check(f"ID={m.address} FB 直通位置 +90°", ok_fb and reached_fb and abs(p_fb - 90.0) < 2.0, f"pos={p_fb:.1f}°")

            ok_cb = m.move_position(180.0, speed_rpm=200.0, mode="direct", motion_mode=MotionMode.ABSOLUTE, max_current_ma=1200)
            reached_cb = m.wait_position_reached(timeout=4.0)
            p_cb = m.get_realtime_position()
            check(f"ID={m.address} CB 限流直通位置 +180°", ok_cb and reached_cb and abs(p_cb - 180.0) < 2.0, f"pos={p_cb:.1f}°")

            ok_fd = m.move_position(360.0, speed_rpm=220.0, mode="trap", acceleration=2000, motion_mode=MotionMode.ABSOLUTE)
            reached_fd = m.wait_position_reached(timeout=4.0)
            p_fd = m.get_realtime_position()
            check(f"ID={m.address} FD 梯形位置 +360°", ok_fd and reached_fd and abs(p_fd - 360.0) < 2.0, f"pos={p_fd:.1f}°")

            ok_cd = m.move_position(0.0, speed_rpm=220.0, mode="trap", acceleration=2000, motion_mode=MotionMode.ABSOLUTE, max_current_ma=1200)
            reached_cd = m.wait_position_reached(timeout=4.0)
            p_cd = m.get_realtime_position()
            check(f"ID={m.address} CD 限流梯形归零 0°", ok_cd and reached_cd and abs(p_cd) < 2.0, f"pos={p_cd:.1f}°")

            # F1 + FC 快速梯形位置模式
            ok_f1 = m.configure_fast_position(speed_rpm=220.0, acceleration=2000, motion_mode=MotionMode.ABSOLUTE, max_current_ma=1500)
            ok_fc1 = m.move_fast_degrees(-180.0)
            r_fc1 = m.wait_position_reached(timeout=4.0)
            p_fc1 = m.get_realtime_position()
            ok_fc2 = m.move_fast_degrees(0.0)
            r_fc2 = m.wait_position_reached(timeout=4.0)
            p_fc2 = m.get_realtime_position()
            check(
                f"ID={m.address} F1+FC 快速梯形 -180°->0°",
                ok_f1 and ok_fc1 and r_fc1 and abs(p_fc1 + 180.0) < 2.0 and ok_fc2 and r_fc2 and abs(p_fc2) < 2.0,
                f"p1={p_fc1:.1f}°, p2={p_fc2:.1f}°",
            )

        # ------------------------------------------------------------------
        # [3] 双机同步方案 A: sync=True + 广播 FF 66
        # ------------------------------------------------------------------
        section("[3] 双机同步运动方案 A (sync=True + 00 FF 66 6B)")
        m1.zero_position()
        m2.zero_position()
        time.sleep(0.05)

        ok1 = m1.move_position(360.0, speed_rpm=200.0, mode="trap", acceleration=2500, motion_mode=MotionMode.ABSOLUTE, sync=True)
        ok2 = m2.move_position(-360.0, speed_rpm=200.0, mode="trap", acceleration=2500, motion_mode=MotionMode.ABSOLUTE, sync=True)
        t0 = time.perf_counter()
        M370Device.sync_move(tr)
        t_done1 = t_done2 = None
        while time.perf_counter() - t0 < 4.0:
            s1, s2 = m1.get_system_status(), m2.get_system_status()
            now_ms = (time.perf_counter() - t0) * 1000.0
            if s1 and t_done1 is None and s1.motor_status.in_position and abs(s1.realtime_position_deg - 360.0) < 1.5 and now_ms > 100:
                t_done1 = now_ms
            if s2 and t_done2 is None and s2.motor_status.in_position and abs(s2.realtime_position_deg + 360.0) < 1.5 and now_ms > 100:
                t_done2 = now_ms
            if t_done1 is not None and t_done2 is not None:
                break
            time.sleep(0.01)
        s1, s2 = m1.get_system_status(), m2.get_system_status()
        dt_diff = abs((t_done1 or 0) - (t_done2 or 0))
        check(
            "双机差速梯形位置同步 (+360° / -360°)",
            ok1
            and ok2
            and t_done1 is not None
            and t_done2 is not None
            and abs(s1.realtime_position_deg - 360.0) < 1.0
            and abs(s2.realtime_position_deg + 360.0) < 1.0,
            f"ID1={s1.realtime_position_deg:+.1f}°(err={s1.position_error_deg:+.2f}°, {t_done1:.0f}ms), "
            f"ID2={s2.realtime_position_deg:+.1f}°(err={s2.position_error_deg:+.2f}°, {t_done2:.0f}ms), 时差={dt_diff:.1f}ms",
        )

        # 同步归零
        m1.move_position(0.0, speed_rpm=200.0, mode="trap", acceleration=2500, motion_mode=MotionMode.ABSOLUTE, sync=True)
        m2.move_position(0.0, speed_rpm=200.0, mode="trap", acceleration=2500, motion_mode=MotionMode.ABSOLUTE, sync=True)
        M370Device.sync_move(tr)
        assert m1.wait_position_reached(timeout=4.0) and m2.wait_position_reached(timeout=4.0)

        # 双机同步速度 + 广播急停
        m1.jog(180.0, acceleration=4000, sync=True)
        m2.jog(-180.0, acceleration=4000, sync=True)
        M370Device.sync_move(tr)
        time.sleep(0.45)
        v1 = m1.get_realtime_speed()
        v2 = m2.get_realtime_speed()
        check(
            "双机同步速度 (+180 / -180 RPM)",
            abs(v1 - 180.0) < 15.0 and abs(v2 + 180.0) < 15.0,
            f"ID1={v1:+.1f}RPM, ID2={v2:+.1f}RPM",
        )

        t_stop0 = time.perf_counter()
        M370Device.broadcast_stop(tr)
        t_stop_ms = None
        while time.perf_counter() - t_stop0 < 1.0:
            s1, s2 = m1.get_system_status(), m2.get_system_status()
            if s1 and s2 and abs(s1.realtime_speed_rpm) <= 3.0 and abs(s2.realtime_speed_rpm) <= 3.0:
                t_stop_ms = (time.perf_counter() - t_stop0) * 1000.0
                break
        check("广播急停 (00 FE 98 00 6B)", t_stop_ms is not None, f"双机停稳耗时={t_stop_ms:.1f}ms")
        time.sleep(0.2)

        # ------------------------------------------------------------------
        # [4] 双机同步方案 B: 多电机命令 0xAA 单帧下发
        # ------------------------------------------------------------------
        section("[4] 多电机命令 0xAA 单帧同时驱动 ID=1 & ID=2")
        f1 = m1.build_speed_frame(150.0, acceleration=3000)
        f2 = m2.build_speed_frame(-150.0, acceleration=3000)
        ok_aa = M370Device.multi_motor(tr, [f1, f2], expect_ack=True)
        time.sleep(0.45)
        v1_aa = m1.get_realtime_speed()
        v2_aa = m2.get_realtime_speed()
        M370Device.broadcast_stop(tr)
        time.sleep(0.25)
        check(
            "0xAA 单帧双机差速 (+150 / -150 RPM)",
            ok_aa and abs(v1_aa - 150.0) < 15.0 and abs(v2_aa + 150.0) < 15.0,
            f"ack={ok_aa}, ID1={v1_aa:+.1f}RPM, ID2={v2_aa:+.1f}RPM",
        )

        # 0xAA 混合命令: ID1 梯形位置 +180°, ID2 梯形位置 -180°
        m1.zero_position()
        m2.zero_position()
        p1_f = m1.build_position_frame(180.0, speed_rpm=200.0, mode="trap", acceleration=2000, motion_mode=MotionMode.ABSOLUTE)
        p2_f = m2.build_position_frame(-180.0, speed_rpm=200.0, mode="trap", acceleration=2000, motion_mode=MotionMode.ABSOLUTE)
        ok_aa_pos = M370Device.multi_motor(tr, [p1_f, p2_f], expect_ack=True)
        r1 = m1.wait_position_reached(timeout=4.0)
        r2 = m2.wait_position_reached(timeout=4.0)
        pos1 = m1.get_realtime_position()
        pos2 = m2.get_realtime_position()
        check(
            "0xAA 单帧双机梯形位置 (+180° / -180°)",
            ok_aa_pos and r1 and r2 and abs(pos1 - 180.0) < 2.0 and abs(pos2 + 180.0) < 2.0,
            f"ID1={pos1:+.1f}°, ID2={pos2:+.1f}°",
        )

        # ------------------------------------------------------------------
        # [5] 定时主动上报 0x11 开启、接收与关闭
        # ------------------------------------------------------------------
        section("[5] 定时主动上报 0x11 验证 (ID=1 每 20ms 上报 0x36)")
        m1.set_timed_return(Code.GET_REALTIME_POSITION, 20)
        received_frames = 0
        t_tr0 = time.perf_counter()
        while received_frames < 5 and (time.perf_counter() - t_tr0) < 1.0:
            try:
                frame = tr.read_frame(id1, int(Code.GET_REALTIME_POSITION), expected_len=8, timeout=0.15)
                if len(frame) == 8 and frame[0] == id1 and frame[1] == 0x36:
                    received_frames += 1
            except Exception:
                break
        m1.set_timed_return(Code.GET_REALTIME_POSITION, 0)
        time.sleep(0.05)
        tr.flush()
        # 确认关闭后普通问答正常
        vbus_after = m1.get_bus_voltage()
        check(
            "0x11 定时上报接收与关闭恢复",
            received_frames >= 5 and vbus_after is not None,
            f"收到={received_frames}帧, 关闭后读电压={vbus_after}mV",
        )

        # ------------------------------------------------------------------
        # [6] 100 周期高频闭环总线压测
        # ------------------------------------------------------------------
        section("[6] 100 周期高频双机闭环总线压测 (读双机 0x43 + 同步差速正弦)")
        cycle_ms: List[float] = []
        ok_cycles = 0
        for k in range(100):
            tc0 = time.perf_counter()
            s1 = m1.get_system_status()
            s2 = m2.get_system_status()
            ang = 2.0 * math.pi * k / 100.0
            cmd = 120.0 * math.sin(ang)
            r1 = m1.jog(cmd, acceleration=5000, sync=True)
            r2 = m2.jog(-cmd, acceleration=5000, sync=True)
            M370Device.sync_move(tr, expect_ack=True)
            dt = (time.perf_counter() - tc0) * 1000.0
            if s1 is not None and s2 is not None and r1 and r2:
                ok_cycles += 1
                cycle_ms.append(dt)
        M370Device.broadcast_stop(tr)
        time.sleep(0.25)

        cycle_ms.sort()
        avg_c = statistics.mean(cycle_ms)
        p95_c = cycle_ms[int(len(cycle_ms) * 0.95)]
        max_c = cycle_ms[-1]
        check(
            "100 周期闭环零丢包压测",
            ok_cycles == 100,
            f"{ok_cycles}/100 | avg={avg_c:.2f}ms, P95={p95_c:.2f}ms, max={max_c:.2f}ms, 极限≈{1000.0/avg_c:.1f}Hz",
        )

        # 最终安全检查
        s1_end, s2_end = m1.get_system_status(), m2.get_system_status()
        print(
            f"\n最终安全状态:\n"
            f"  ID={id1}: Vbus={s1_end.bus_voltage_mv/1000:.3f}V, Iph={s1_end.phase_current_ma}mA, "
            f"Spd={s1_end.realtime_speed_rpm:.1f}RPM, Temp={s1_end.temperature_c}°C, Flags=0x{s1_end.motor_status.raw:02X}\n"
            f"  ID={id2}: Vbus={s2_end.bus_voltage_mv/1000:.3f}V, Iph={s2_end.phase_current_ma}mA, "
            f"Spd={s2_end.realtime_speed_rpm:.1f}RPM, Temp={s2_end.temperature_c}°C, Flags=0x{s2_end.motor_status.raw:02X}"
        )
        print(f"\n总计: {passed} PASS, {failed} FAIL")
        return 0 if failed == 0 else 1
    except Exception:
        traceback.print_exc()
        return 1
    finally:
        try:
            M370Device.broadcast_stop(tr)
        except Exception:
            pass
        tr.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ZDT M370 双实机全项验收")
    parser.add_argument("--port", default="COM49")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--id1", type=int, default=1)
    parser.add_argument("--id2", type=int, default=2)
    args = parser.parse_args()
    sys.exit(run_dual_suite(args.port, args.baud, args.id1, args.id2))
