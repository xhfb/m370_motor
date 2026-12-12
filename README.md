# m370_motor — ZDT M370 FOC 全闭环直流减速电机控制库

**版本 0.1.0** · 基于 **[ZDT_M370 用户手册 V1.0.0](docs/ZDT_M370_FOC全闭环直流减速电机用户手册_V1.0.0.md)**

参考 [xhfb/x42s_stepper](https://github.com/xhfb/x42s_stepper) 架构设计，面向 **ZDT_M370（及 M520 系列板卡）** FOC 全闭环直流减速电机，同一套 `M370Device` API 支持：

| 传输 | 用法 | 依赖 |
|------|------|------|
| **串口** TTL / RS485 | `M370Device(Serial(...), address=1)` 或多机共享 `SerialTransport(ser)` | `pyserial`（默认） |
| **SocketCAN** | `M370Device(CanTransport("can0"), address=1)` | `m370_motor[can]` → `python-can` |

## 特性

- 完整覆盖手册第 5 章全部指令（5.1–5.7）：触发动作、力矩/限速力矩、速度/限流速度、直通/限流直通位置、梯形/限流梯形位置、快速梯形位置 `F1/FC`、原点回零、全部系统参数读取、驱动配置读写、上电自动运行 `F7`
- 支持 M370 专属能力：**减速比读写 (`47`/`6A`)**、**脉宽控制参数 (`4D`/`69`)**、**恢复默认参数 (`0C`)**、**定时主动上报 (`11`)**、**引脚 IO 状态 (`3D`)**
- 支持 3 种校验方式：`0x6B` 固定校验 / `XOR` / `CRC-8`
- 线程安全 `SerialTransport` + 扩展帧 7B 自动拆拼包 `CanTransport`
- 支持两种多机同步方式：
  - 缓存 + 广播触发：`sync=True` + `M370Device.sync_move(bus)`（`00 FF 66 6B`）
  - 单帧多机指令：`M370Device.multi_motor(bus, [m1.build_...(), m2.build_...()])`（`00 AA ...`）

> ⚠️ **注意**：M370 出厂默认减速比为 `1.00`，拿到实机后请先通过上位机、小屏幕菜单 `GearRat` 或 `motor.set_gear_ratio(18.80, store=True)` 设置正确减速比。

## 架构

```text
M370Device
    └── DeviceParams.transport : Transport
            ├── SerialTransport  →  pyserial.Serial (RLock 线程安全 + 跳过杂字节 + 校验)
            └── CanTransport     →  python-can SocketCAN + 扩展帧 7B 分包/拼包
commands/*  ──►  transport.request / request_dynamic / send
```

## 安装

```bash
# 从 PyPI 安装（仅串口）
pip install m370_motor

# 从 PyPI 安装（串口 + CAN）
pip install 'm370_motor[can]'
```

PyPI：https://pypi.org/project/m370-motor/

源码 / 可编辑安装：

```bash
cd m370_motor
pip install -e .             # 仅串口
pip install -e ".[can,dev]"  # 串口 + CAN + 测试依赖
```

## 快速开始（串口双机共享总线）

```python
import time
from serial import Serial
from m370_motor import M370Device, SerialTransport, MotionMode

with Serial("COM49", 115200, timeout=0.15) as ser:
    bus = SerialTransport(ser)
    m1 = M370Device(bus, address=1)
    m2 = M370Device(bus, address=2)

    print("ID1:", m1.version.firmware_version_str, "GearRat:", m1.get_gear_ratio())
    print("ID2:", m2.version.firmware_version_str, "GearRat:", m2.get_gear_ratio())

    m1.enable()
    m2.enable()

    # 同步速度控制 (方案 A: sync + FF66)
    m1.jog(150.0, acceleration=3000, sync=True)
    m2.jog(-150.0, acceleration=3000, sync=True)
    M370Device.sync_move(bus)
    time.sleep(1.0)
    M370Device.broadcast_stop(bus)

    # 单帧多机控制 (方案 B: 0xAA)
    f1 = m1.build_position_frame(360.0, speed_rpm=200.0, mode="trap", motion_mode=MotionMode.ABSOLUTE)
    f2 = m2.build_position_frame(-360.0, speed_rpm=200.0, mode="trap", motion_mode=MotionMode.ABSOLUTE)
    M370Device.multi_motor(bus, [f1, f2])
    m1.wait_position_reached()
    m2.wait_position_reached()
```

## 测试

```bash
# 无硬件单元测试
pytest tests/ -v

# 单机实机测试
python full_test.py COM49 --baud 115200 --addr 1 --move
python full_test.py COM49 --baud 115200 --addr 2 --move

# 双实机全项验收 (ID=1 & ID=2)
python dual_test.py --port COM49 --baud 115200 --id1 1 --id2 2
```

### 实机验收记录（COM49 @ 115200 bps，ID=1 & ID=2，FW V1.0.0 / GearRat 18.80）

- 离线单元测试：`pytest tests/ -v` → **16/16 PASS**（0.07 s）
- 单机带运动测试：`full_test.py --addr 1/2 --move` → **双机 100% PASS**
- 双实机全项测试：`dual_test.py --port COM49 --baud 115200 --id1 1 --id2 2` → **34/34 PASS（0 FAIL、0 重试）**
  - 全 23 项只读命令 & 全 9 种运动模式（`F6/C6/F5/C5/FB/CB/FD/CD/F1+FC`）双机全过
  - 双机 `sync=True + FF66` 差速梯形位置同步（`+360.0° / -360.0°`，终位误差 `±0.04°`）、速度同步与广播急停（`77.0 ms` 停稳）全过
  - `0xAA` 单帧多电机差速与梯形位置控制全过
  - `0x11` 定时主动上报启停与总线恢复全过
  - 100 周期双机闭环压测（每周期读双机 `0x43` + 同步下发差速正弦）：**100/100 零丢包**，单周期 **`avg=18.32 ms / P95=18.76 ms / max=18.95 ms`**（稳定 **54.6 Hz**）
- **921600 bps 高强度稳定性压测**（`stress_test.py --port COM49 --baud 921600 --cycles 1000`，电机 ±180 RPM 带载旋转工况）：
  - `dual_test.py --baud 921600`：**34/34 PASS（0 FAIL）**
  - 累计 **10,200/10,200 帧 0 丢包 / 0 隐性重试 / 0 校验错**：
    - 双机 `0x43`（2,000 帧 × 37B）：`avg=4.01 ms / P99=4.22 ms / max=4.39 ms`（**249.2 Hz**）
    - 闭环 `sync+FF66`（5,000 帧）：`avg=9.06 ms / P99=9.44 ms / max=9.74 ms`（**110.3 Hz**）
    - 闭环单帧 `0xAA`（3,000 帧）：`avg=5.93 ms / P99=6.22 ms / max=6.40 ms`（**168.7 Hz**）
    - `0x11` 2 ms 突发（200 帧）：**200/200 PASS**（实测推送 `250.5 Hz`），关停与恢复问答正常

更多实机抓包勘误见 [docs/README.md](docs/README.md)。

## 许可证

MIT License
