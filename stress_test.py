#!/usr/bin/env python3
"""ZDT M370 高强度串口通讯稳定性与吞吐压测脚本 (默认 COM49 @ 921600, ID=1 & ID=2).

测试项目 (含电机动态旋转下的 EMI 电磁干扰工况 + 隐性重试计数):
  [1] 确认双机 0x42 配置波特率与初始健康状态
  [2] 动态运转下 1000 周期双机 0x43 (37B) 连续全量读取 (2,000 帧 / 74 KB)
  [3] 1000 周期双机闭环压测 A: 2×0x43 + 2×0xF6(sync) + 00 FF 66 6B (5,000 帧)
  [4] 1000 周期双机闭环压测 B: 2×0x43 + 单帧 0xAA(ID1+ID2 F6) (3,000 帧)
  [5] 2 ms (500 Hz) 高频 0x11 定时主动上报 200 帧连续接收 + 关停恢复校验
"""

from __future__ import annotations

import argparse
import logging
import math
import statistics
import sys
import time
from typing import List

from serial import Serial

from m370_motor import Code, M370Device, SerialTransport


class RetryCounterHandler(logging.Handler):
    """捕获驱动层所有 WARNING/ERROR 日志，精确统计隐性重试与异常帧."""

    def __init__(self) -> None:
        super().__init__(level=logging.WARNING)
        self.warnings: List[str] = []

    def emit(self, record: logging.LogRecord) -> None:
        self.warnings.append(record.getMessage())

    def snapshot_and_reset(self) -> List[str]:
        out = list(self.warnings)
        self.warnings.clear()
        return out


def pct(sorted_vals: List[float], p: float) -> float:
    if not sorted_vals:
        return -1.0
    idx = min(len(sorted_vals) - 1, int(len(sorted_vals) * p))
    return sorted_vals[idx]


def run_stress(port: str, baud: int, id1: int, id2: int, cycles: int) -> int:
    counter = RetryCounterHandler()
    logging.getLogger("m370_motor").addHandler(counter)
    logging.getLogger("m370_motor").setLevel(logging.WARNING)

    ser = Serial(port, baud, timeout=0.1)
    time.sleep(0.05)
    tr = SerialTransport(ser)

    try:
        print("=" * 78)
        print(f"ZDT M370 高强度通讯稳定性压测 | {port} @ {baud} bps | ID={id1}, ID={id2} | N={cycles}")
        print("=" * 78)

        m1 = M370Device(tr, address=id1)
        m2 = M370Device(tr, address=id2)

        # [1] 核验波特率配置
        c1, c2 = m1.get_config(), m2.get_config()
        s1_0, s2_0 = m1.get_system_status(), m2.get_system_status()
        print(
            f"[1] 初始核验: ID1 baud={c1.uart_baud.value_hz} (V={s1_0.bus_voltage_mv/1000:.3f}V, T={s1_0.temperature_c}°C) | "
            f"ID2 baud={c2.uart_baud.value_hz} (V={s2_0.bus_voltage_mv/1000:.3f}V, T={s2_0.temperature_c}°C)"
        )
        assert c1.uart_baud.value_hz == baud and c2.uart_baud.value_hz == baud
        m1.enable()
        m2.enable()
        counter.snapshot_and_reset()

        # [2] 动态旋转抗干扰下 1000 周期双机 0x43 读取 (2000 帧)
        print(f"\n[2] 带载运转 0x43 批量读压测 ({cycles} 周期 = {cycles*2} 帧 × 37B, 电机 ±180 RPM 旋转中)")
        m1.jog(180.0, acceleration=4000, sync=True)
        m2.jog(-180.0, acceleration=4000, sync=True)
        M370Device.sync_move(tr)
        time.sleep(0.2)
        counter.snapshot_and_reset()

        t_all0 = time.perf_counter()
        dt_read: List[float] = []
        ok_read = 0
        for _ in range(cycles):
            t0 = time.perf_counter()
            a = m1.get_system_status()
            b = m2.get_system_status()
            dt = (time.perf_counter() - t0) * 1000.0
            if a is not None and b is not None:
                ok_read += 1
                dt_read.append(dt)
        dur_read = time.perf_counter() - t_all0
        warns_read = counter.snapshot_and_reset()
        M370Device.broadcast_stop(tr)
        time.sleep(0.25)

        dt_read.sort()
        print(
            f"    结果: 成功 {ok_read}/{cycles} ({ok_read*2}/{cycles*2} 帧), 隐性重试/告警={len(warns_read)} | "
            f"总耗时={dur_read:.2f}s ({cycles/dur_read:.1f} 周期/s = {cycles*2/dur_read:.1f} 帧/s)\n"
            f"    单周期(读2台37B): avg={statistics.mean(dt_read):.2f}ms, P50={pct(dt_read,0.5):.2f}ms, "
            f"P95={pct(dt_read,0.95):.2f}ms, P99={pct(dt_read,0.99):.2f}ms, max={dt_read[-1]:.2f}ms"
        )
        if warns_read:
            print(f"    告警示例(前3): {warns_read[:3]}")

        # [3] 1000 周期闭环 A: sync + FF66 (5 帧/周期 = 5000 帧)
        print(f"\n[3] 闭环方案 A (2×0x43 + 2×0xF6 sync + FF66, {cycles} 周期 = {cycles*5} 帧, ±180 RPM 正弦变向)")
        counter.snapshot_and_reset()
        t_all0 = time.perf_counter()
        dt_sync: List[float] = []
        ok_sync = 0
        for k in range(cycles):
            t0 = time.perf_counter()
            s1 = m1.get_system_status()
            s2 = m2.get_system_status()
            cmd = 180.0 * math.sin(2.0 * math.pi * k / 150.0)
            r1 = m1.jog(cmd, acceleration=6000, sync=True)
            r2 = m2.jog(-cmd, acceleration=6000, sync=True)
            r3 = M370Device.sync_move(tr, expect_ack=True)
            dt = (time.perf_counter() - t0) * 1000.0
            if s1 is not None and s2 is not None and r1 and r2 and r3:
                ok_sync += 1
                dt_sync.append(dt)
        dur_sync = time.perf_counter() - t_all0
        warns_sync = counter.snapshot_and_reset()
        M370Device.broadcast_stop(tr)
        time.sleep(0.25)

        dt_sync.sort()
        print(
            f"    结果: 成功 {ok_sync}/{cycles} ({ok_sync*5}/{cycles*5} 帧), 隐性重试/告警={len(warns_sync)} | "
            f"总耗时={dur_sync:.2f}s, 实测闭环频率={cycles/dur_sync:.1f} Hz\n"
            f"    单周期(5帧): avg={statistics.mean(dt_sync):.2f}ms, P50={pct(dt_sync,0.5):.2f}ms, "
            f"P95={pct(dt_sync,0.95):.2f}ms, P99={pct(dt_sync,0.99):.2f}ms, max={dt_sync[-1]:.2f}ms"
        )
        if warns_sync:
            print(f"    告警示例(前3): {warns_sync[:3]}")

        # [4] 1000 周期闭环 B: 单帧 0xAA (3 帧/周期 = 3000 帧)
        print(f"\n[4] 闭环方案 B (2×0x43 + 单帧 0xAA 双机差速, {cycles} 周期 = {cycles*3} 帧, ±180 RPM 正弦变向)")
        counter.snapshot_and_reset()
        t_all0 = time.perf_counter()
        dt_aa: List[float] = []
        ok_aa = 0
        for k in range(cycles):
            t0 = time.perf_counter()
            s1 = m1.get_system_status()
            s2 = m2.get_system_status()
            cmd = 180.0 * math.sin(2.0 * math.pi * k / 150.0)
            f1 = m1.build_speed_frame(cmd, acceleration=6000)
            f2 = m2.build_speed_frame(-cmd, acceleration=6000)
            r_aa = M370Device.multi_motor(tr, [f1, f2], expect_ack=True)
            dt = (time.perf_counter() - t0) * 1000.0
            if s1 is not None and s2 is not None and r_aa:
                ok_aa += 1
                dt_aa.append(dt)
        dur_aa = time.perf_counter() - t_all0
        warns_aa = counter.snapshot_and_reset()
        M370Device.broadcast_stop(tr)
        time.sleep(0.25)

        dt_aa.sort()
        print(
            f"    结果: 成功 {ok_aa}/{cycles} ({ok_aa*3}/{cycles*3} 帧), 隐性重试/告警={len(warns_aa)} | "
            f"总耗时={dur_aa:.2f}s, 实测闭环频率={cycles/dur_aa:.1f} Hz\n"
            f"    单周期(3帧): avg={statistics.mean(dt_aa):.2f}ms, P50={pct(dt_aa,0.5):.2f}ms, "
            f"P95={pct(dt_aa,0.95):.2f}ms, P99={pct(dt_aa,0.99):.2f}ms, max={dt_aa[-1]:.2f}ms"
        )
        if warns_aa:
            print(f"    告警示例(前3): {warns_aa[:3]}")

        # [5] 2 ms (500 Hz) 高频定时主动上报 200 帧突发测试
        print("\n[5] 2 ms (500 Hz) 定时主动上报 0x11 连续 200 帧突发校验")
        counter.snapshot_and_reset()
        assert m1.set_timed_return(Code.GET_REALTIME_POSITION, 2), "开启 2ms 上报失败"
        t_b0 = time.perf_counter()
        rx_ok = 0
        rx_err = 0
        for _ in range(200):
            try:
                fr = tr.read_frame(id1, int(Code.GET_REALTIME_POSITION), expected_len=8, timeout=0.05)
                if len(fr) == 8 and fr[0] == id1 and fr[1] == 0x36:
                    rx_ok += 1
                else:
                    rx_err += 1
            except Exception:
                rx_err += 1
        dur_burst = time.perf_counter() - t_b0
        stop_ok = m1.set_timed_return(Code.GET_REALTIME_POSITION, 0)
        time.sleep(0.03)
        tr.flush()
        s1_chk = m1.get_system_status()
        s2_chk = m2.get_system_status()
        warns_burst = counter.snapshot_and_reset()
        print(
            f"    结果: 收到 {rx_ok}/200 帧 (异常={rx_err}), 耗时={dur_burst*1000:.1f}ms "
            f"(实测推送速率={rx_ok/dur_burst:.1f} Hz), 关停={stop_ok}, "
            f"恢复问答={'PASS' if (s1_chk and s2_chk) else 'FAIL'}, 告警={len(warns_burst)}"
        )

        # 终态安全汇报
        print(
            f"\n[终态] ID1: V={s1_chk.bus_voltage_mv/1000:.3f}V, T={s1_chk.temperature_c}°C, Spd={s1_chk.realtime_speed_rpm:.1f}RPM | "
            f"ID2: V={s2_chk.bus_voltage_mv/1000:.3f}V, T={s2_chk.temperature_c}°C, Spd={s2_chk.realtime_speed_rpm:.1f}RPM"
        )
        total_warns = len(warns_read) + len(warns_sync) + len(warns_aa) + len(warns_burst)
        all_pass = (
            ok_read == cycles
            and ok_sync == cycles
            and ok_aa == cycles
            and rx_ok == 200
            and stop_ok
            and s1_chk is not None
            and s2_chk is not None
            and total_warns == 0
        )
        print(f"总评: {'ALL PASS (零丢包 / 零重试 / 零校验错)' if all_pass else f'存在异常 (total_warns={total_warns})'}")
        return 0 if all_pass else 1
    finally:
        try:
            M370Device.broadcast_stop(tr)
        except Exception:
            pass
        tr.close()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description="ZDT M370 高强度通讯稳定性压测")
    p.add_argument("--port", default="COM49")
    p.add_argument("--baud", type=int, default=921600)
    p.add_argument("--id1", type=int, default=1)
    p.add_argument("--id2", type=int, default=2)
    p.add_argument("--cycles", type=int, default=1000)
    args = p.parse_args()
    sys.exit(run_stress(args.port, args.baud, args.id1, args.id2, args.cycles))
