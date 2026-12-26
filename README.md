<div align="center">

# AIRena ESP32 Autonomous Robot

**Line Follower & Ultrasonic Obstacle Detection Robot — Built on ESP32 & PlatformIO**

![Platform](https://img.shields.io/badge/MCU-ESP32%20DevKit-0ea5e9?style=for-the-badge&logo=espressif&logoColor=white)
![Framework](https://img.shields.io/badge/Framework-Arduino%20%2F%20PlatformIO-f59e0b?style=for-the-badge&logo=platformio&logoColor=white)
![Control](https://img.shields.io/badge/Control-PID%20%2B%20FSM%20%2B%20Sonar-10b981?style=for-the-badge)
![Tests](https://img.shields.io/badge/Host%20Tests-4%2F4%20Passing-22c55e?style=for-the-badge)

<br/>

<img src="docs/images/robot_hero.jpg" alt="AIRena ESP32 Line Follower and Obstacle Detection Robot" width="900"/>

*Standalone ESP32 competition robot featuring smooth PID line tracking, early junction latching, two-stage line-lost recovery, and servo-free ultrasonic obstacle avoidance.*

</div>

---

## Table of Contents

- [Overview](#overview)
- <details><summary><b>Demo &amp; How It Was Built</b></summary>
  <ul>
    <li><a href="#final-competition-demo">Final Competition Run (Video)</a></li>
    <li><a href="#stage-1--initial-bench-setup">Stage 1: Initial Bench Setup</a></li>
    <li><a href="#stage-2--competition-arena-map">Stage 2: Competition Arena Map</a></li>
    <li><a href="#stage-3--assembled-esp32-robot">Stage 3: Assembled ESP32 Robot</a></li>
    <li><a href="#development--testing-footage">Development &amp; Testing Footage (Video)</a></li>
  </ul>
  </details>
- [Hardware & Kit](#hardware--kit)
- [System Architecture](#system-architecture)
- [Wiring Schematic & Pinout](#wiring-schematic--pinout)
- [How It Works (Control Logic)](#how-it-works-control-logic)
- [Repository Structure](#repository-structure)
- [Quick Start: Build, Flash & Test](#quick-start-build-flash--test)
- [Firmware Modes](#firmware-modes)
- [What Was Improved for Reliability](#what-was-improved-for-reliability)
- [Calibration & Documentation](#calibration--documentation)
- [ROS2 / micro-ROS Roadmap](#ros2--micro-ros-roadmap)

---

## Overview

This repository turns four iterative single-file ESP32 Arduino prototypes into a **clean, modular, testable PlatformIO robotics codebase** — while preserving every original snapshot inside [`legacy/`](legacy/) for reference.

Whether you want pure **PID line following**, **ultrasonic-only obstacle avoidance (no servo)**, or **both combined on the exact same wiring**, you simply switch a PlatformIO environment flag (`-e line_follower`, `-e obstacle_avoider`, or `-e combined`) without touching a single jumper wire.

<p align="center">
  <img src="docs/images/track_obstacle_scene.jpg" alt="Robot following a black track and detecting an obstacle block using ultrasonic waves" width="840"/>
</p>

### Key Capabilities

| Feature | How It Works |
|---|---|
| **Smooth PID Line Following** | Anti-windup PID with low-pass filtered derivative, output clamping (`±0.22`), and stale-`dt` protection |
| **Adaptive Corner Speed** | Automatically slows down toward `55%` of `BASE_SPEED` as turn severity rises, preventing overshoot |
| **Gentle Edge-Detection Ramp** | Softens sudden single-outer-sensor readings (`±1.0`) so brief noise does not cause violent swerving |
| **Early Junction Commitment** | Latches **Left-hand priority** on T-junctions / crossroads (`011`, `111`, `101` → Left; `110` → Right) |
| **Two-Stage Line-Lost Recovery** | Stage 1: bounded `360°` rotation sweep (`2.5 s`) → Stage 2: forward creep (`3.0 s`) → Halt & auto-resume |
| **No-Servo Tank-Turn Obstacle Avoidance** | Whole chassis pivots in place to scan **Right → Center → Left** (or **Left → Center → Right**) + optional **270° Rear Check** |
| **Median-of-3 Ultrasonic Filtering** | Rejects spurious single-ping acoustic spikes and supports hysteresis (`20 cm` stop / `25 cm` clear) |

---

## Demo & How It Was Built

<details open>
<summary><b>Click to expand or collapse — Competition Video, Arena Map &amp; Step-by-Step Build Progression</b></summary>

<br/>

<a id="final-competition-demo"></a>
### Final Competition Demo

> **Primary Run — `2026-12-26 15-50-54`**
> Full end-to-end demonstration of the autonomous ESP32 robot executing on the competition arena.

| Video | Role | Link |
|---|---|---|
| **`2026-12-26 15-50-54`** | **Final Competition Run** — Complete system concept demonstrated live on the track | [**Watch Final Video on Google Drive →**](https://drive.google.com/file/d/1IQE-Egtqz1TbHYBeENFtEK33vgLxBHvX/view?usp=drivesdk) |

---

### Build Progression

<a id="stage-1--initial-bench-setup"></a>
#### Stage 1 — Initial Bench Setup
Starting from scratch: loose electronics laid out on the robotics lab workbench prior to assembly — L298N motor driver, IR line sensors, HC-SR04 ultrasonic module, 18650 cell and battery holder, mini breadboard, and bare chassis frame with DC gear motors.

<p align="center">
  <img src="docs/images/build/01_initial_components.jpg" alt="Stage 1: Early bench setup with bare chassis and unassembled components" width="840"/>
</p>

<a id="stage-2--competition-arena-map"></a>
#### Stage 2 — Competition Arena Map
The full AIRena competition arena (*Center for Intelligent Robotics, IIIT Allahabad*): a high-contrast black-tape line-following course combining sharp 90° turns, T-junctions, acute forks, and zigzags alongside a dedicated cardboard obstacle maze section.

<p align="center">
  <img src="docs/images/build/02_competition_arena.jpg" alt="Stage 2: Full AIRena competition arena with line-following track and obstacle maze" width="840"/>
</p>

<a id="stage-3--assembled-esp32-robot"></a>
#### Stage 3 — Assembled ESP32 Robot
Top-down view of the completed prototype: ESP32 DevKit, red L298N dual H-bridge driver, dual 18650 Li-ion power pack, yellow TT gear motors, breadboard distribution rails, and front-mounted HC-SR04 ultrasonic sensor wired to the exact GPIO map documented below.

<p align="center">
  <img src="docs/images/build/03_assembled_robot.jpg" alt="Stage 3: Assembled ESP32 robot with L298N driver, battery pack, and ultrasonic sensor" width="840"/>
</p>

<a id="development--testing-footage"></a>
#### Development & Testing Footage

| Video | Role | Link |
|---|---|---|
| **`2026-12-26 15-51-02`** | **Build & Test Run** — Additional footage documenting the working robot during testing | [**Watch Testing Video on Google Drive →**](https://drive.google.com/file/d/10bquQi-_pIOmrVeeO-uvOIK0aLUI-fc9/view?usp=drivesdk) |

</details>

---

## Hardware & Kit

<p align="center">
  <img src="docs/images/robot_kit_flatlay.jpg" alt="ESP32 robot kit hardware flat-lay" width="840"/>
</p>

| Component | Quantity | Role |
|---|---:|---|
| **ESP32 DevKit (`esp32dev`)** | 1 | Main 3.3 V dual-core microcontroller (240 MHz) |
| **L298N Dual H-Bridge Driver** | 1 | Controls speed (PWM) & direction of both DC motors |
| **TT DC Gear Motors + Wheels** | 2 | Differential drive + in-place tank turns |
| **IR Line Sensor Modules** | 3 | Left / Center / Right line detection (`HIGH` = black line) |
| **HC-SR04 Ultrasonic Sensor** | 1 | Front obstacle distance measurement (fixed forward, no servo needed) |
| **1 kΩ & 2 kΩ Resistors** | 1 each | **Required** voltage divider to step HC-SR04 `5 V` ECHO down to `3.3 V` |
| **2× 3.7 V 18650 Li-ion Cells + Holder** | 1 set | `7.4 V` nominal (`8.4 V` full) motor & regulator power supply |
| **SG90 Micro Servo** *(optional)* | 1 | Kept parked at `90°` if mounted (reserved for future sweeping/maze mode) |

---

## System Architecture

The firmware is layered cleanly so **hardware pins live in one header**, **control math has zero Arduino dependencies** (making it unit-testable on any laptop with `g++` or `pio test -e native`), and **operating modes share the same drivers**.

<p align="center">
  <img src="docs/images/system_architecture.svg" alt="Layered ESP32 software and hardware architecture" width="960"/>
</p>

---

## Wiring Schematic & Pinout

<p align="center">
  <img src="docs/images/wiring_schematic.svg" alt="Pin-accurate ESP32 robot wiring schematic" width="960"/>
</p>

| Subsystem | Signal | ESP32 GPIO | Direction / Notes |
|---|---|---:|---|
| **IR Line Array** | Left (`OUT_L`) | **GPIO 35** (`D35`) | Input-only · active `HIGH` = line |
| **IR Line Array** | Center (`OUT_C`) | **GPIO 34** (`D34`) | Input-only · active `HIGH` = line |
| **IR Line Array** | Right (`OUT_R`) | **GPIO 36** (`VP`) | Input-only · active `HIGH` = line |
| **L298N Left Motor** | `ENA` (PWM speed) | **GPIO 13** | Remove jumper on L298N `ENA` |
| **L298N Left Motor** | `IN1` | **GPIO 12** | **Boot strapping pin (MTDI)** — keep `LOW` at reset |
| **L298N Left Motor** | `IN2` | **GPIO 14** | Output |
| **L298N Right Motor** | `ENB` (PWM speed) | **GPIO 27** | Remove jumper on L298N `ENB` |
| **L298N Right Motor** | `IN3` | **GPIO 26** | Output |
| **L298N Right Motor** | `IN4` | **GPIO 25** | Output |
| **HC-SR04 Ultrasonic** | `TRIG` | **GPIO 33** | Output (`10 µs` pulse) |
| **HC-SR04 Ultrasonic** | `ECHO` | **GPIO 32** | Input via **1 kΩ / 2 kΩ divider** (`5 V → 3.3 V`) |
| **SG90 Servo** *(optional)* | Signal | **GPIO 2** | Only active when `-D ENABLE_SERVO_PARKING=1` |

> **Full power & safety checklist** (common ground, L298N 5 V regulator jumper, strapping pins): see [`docs/wiring-and-pinout.md`](docs/wiring-and-pinout.md).

---

## How It Works (Control Logic)

<p align="center">
  <img src="docs/images/state_machines.svg" alt="Line follower FSM and ultrasonic tank-turn scan sequence" width="960"/>
</p>

### 1. Line Error & Early Junction Latching (`ir_array`)
The 3 digital IR sensors form a 3-bit pattern (`bit0 = Left`, `bit1 = Center`, `bit2 = Right`):

| Pattern (`R C L`) | Meaning | Action (`v4_finalir` / `LINE_FOLLOWER`) |
|---|---|---|
| `010` | Centered on line | Error `0.0` — drive straight at full `BASE_SPEED` |
| `001` / `100` | Line at outer edge | Error `-1.0` / `+1.0` — edge-ramped PID + corner slowdown |
| `011` · `101` · `111` | Left / T / 4-way junction | **Latch `LEFT` (`RS_JUNCTION_TURN`)** until `010` re-centers |
| `110` | Right branch only | **Latch `RIGHT` (`RS_JUNCTION_TURN`)** until `010` re-centers |
| `000` | Line lost / dead end | Stage 1: 360° sweep (`2.5 s`) → Stage 2: forward creep (`3.0 s`) → Halt |

*(In [`legacy/og_line_follower_3am.ino`](legacy/og_line_follower_3am.ino), `011` and `110` were instead treated as gentle `-0.5` / `+0.5` PID drift errors — `IrDecoder::computeLineError()` still supports them if you disable junction latching.)*

### 2. Why Tank-Turn Ultrasonic Scanning Works Without a Servo
Instead of mounting a servo pan head, the HC-SR04 is bolted solidly facing forward. When an obstacle is detected within `20 cm` (`OBSTACLE_DISTANCE_CM`), the robot stops, settles (`250 ms`), and pivots **in place** (left wheel opposite right wheel) around its own axis:

1. **RIGHT (+90°)** → clear (`> 25 cm`)? Drive forward!
2. **CENTER (0°)** → clear? Drive forward!
3. **LEFT (−90°)** → clear? Drive forward!
4. **REAR (270° right from −90° → 180°)** *(optional, enabled by default)* → clear? Drive forward facing away from the dead end!
5. Otherwise return `180°` to face the original direction and **stop safely**.

### 3. Combined Mode (Default)
In `combined` mode, the robot follows the line using `LineFollowerMode` while polling the HC-SR04 **once every `60 ms`** into a **rolling 3-sample median buffer**. That keeps PID timing fast while confirming real obstacles across `2` consecutive checks before immediately braking (`emergencyStop()`). You can toggle `COMBINED_AVOID_ON_BLOCK` in [`firmware/include/config.h`](firmware/include/config.h) between **stop-and-wait** (`false`, default for track competitions) and **tank-turn avoidance** (`true`).

---

## Repository Structure

```text
airena-ros2-robot/
├── README.md                              # This guide
├── docs/
│   ├── images/
│   │   ├── robot_hero.jpg                 # Hero studio render
│   │   ├── robot_kit_flatlay.jpg          # Hardware kit flat-lay
│   │   ├── track_obstacle_scene.jpg       # Track + obstacle detection visual
│   │   ├── system_architecture.svg        # Layered software/hardware architecture
│   │   ├── wiring_schematic.svg           # Pin-accurate wiring & power schematic
│   │   └── state_machines.svg             # Line FSM + ultrasonic scan flowchart
│   ├── wiring-and-pinout.md               # Voltage divider, power rails & pin safety notes
│   ├── firmware-evolution.md              # Evolution from 3am prototype to modular v4
│   └── calibration-and-tuning.md          # PID, TURN_90_TIME_MS & sensor calibration guide
├── firmware/
│   ├── platformio.ini                     # Multi-env build (combined / line / obstacle / native)
│   ├── include/
│   │   └── config.h                       # Single source of truth for pins & tuning
│   ├── lib/
│   │   ├── motor_driver/                  # L298N driver with per-channel ramping & instant brake
│   │   ├── ir_array/                      # 3-IR reader, error mapper & junction classifier
│   │   ├── pid_controller/                # Anti-windup PID, LPF derivative & edge ramp
│   │   └── ultrasonic_sensor/             # HC-SR04 driver with median-of-3 spike rejection
│   ├── src/
│   │   ├── main.cpp                       # Mode dispatcher via build flags
│   │   ├── line_follower_mode.{h,cpp}     # v4_finalir state machine
│   │   ├── obstacle_avoider_mode.{h,cpp}  # v4_finaluv (+ v3_uv flag) tank-turn scanner
│   │   └── combined_mode.{h,cpp}          # Non-blocking rolling-median line + sonar mode
│   └── test/
│       └── test_control_logic.cpp         # Host-side unit tests (4/4 passing)
└── legacy/                                # Exact preserved original sketches
    ├── README.md
    ├── og_line_follower_3am.ino
    ├── v3_uv.ino
    ├── v4_finalir.ino
    └── v4_finaluv.ino
```

---

## Quick Start: Build, Flash & Test

### Prerequisites
- [VS Code](https://code.visualstudio.com/) + [PlatformIO IDE extension](https://platformio.org/install/ide?install=vscode) (or PlatformIO CLI `pio`).
- USB data cable connected to your ESP32 DevKit.

### 1. Build & Upload a Mode

```bash
cd firmware

# Default: Line Follower + Ultrasonic Safety Guard
pio run -e combined -t upload

# Pure Line Follower (v4_finalir logic)
pio run -e line_follower -t upload

# Pure Ultrasonic Obstacle Avoider (v4_finaluv logic, no servo)
pio run -e obstacle_avoider -t upload
```

### 2. Open Serial Monitor (`115200` baud)

```bash
pio device monitor -b 115200
```

You will see clean, throttled diagnostics every `100 ms`:
```text
[MODE] COMBINED (PID Line Follower + Ultrasonic Safety Guard)
[LINE] state=LINE_FOLLOW L:0 C:1 R:0 sev=0.04
[JUNCTION] Latching LEFT (bits=0x3)
[SAFETY] Obstacle confirmed at 17.8 cm
[SAFETY] Path clear — resuming PID line follower
```

### 3. Run Host-Side Unit Tests (No ESP32 Needed)

```bash
# Option A: PlatformIO native environment
pio test -e native

# Option B: Direct g++ (verified in CI / Linux)
g++ -std=c++17 -Wall -Wextra -Werror \
  -Ifirmware/include -Ifirmware/lib/ir_array -Ifirmware/lib/motor_driver \
  -Ifirmware/lib/pid_controller -Ifirmware/lib/ultrasonic_sensor \
  firmware/test/test_control_logic.cpp \
  firmware/lib/ir_array/ir_array.cpp \
  firmware/lib/motor_driver/motor_driver.cpp \
  firmware/lib/pid_controller/pid_controller.cpp \
  firmware/lib/ultrasonic_sensor/ultrasonic_sensor.cpp \
  -o /tmp/test_control_logic && /tmp/test_control_logic
```

---

## Firmware Modes

| PlatformIO Env | Build Flag | Based On | Best For |
|---|---|---|---|
| `combined` *(default)* | `MODE_COMBINED` | `v4_finalir` + rolling-median sonar | Track runs where obstacles may appear on the line |
| `line_follower` | `MODE_LINE_FOLLOWER` | [`legacy/v4_finalir.ino`](legacy/v4_finalir.ino) | Fast, pure PID line following with junctions |
| `obstacle_avoider` | `MODE_OBSTACLE_AVOIDER` | [`legacy/v4_finaluv.ino`](legacy/v4_finaluv.ino) | Free-roam obstacle avoidance without a servo |
| `esp32dev` | `MODE_COMBINED` | Compatibility alias | Backwards compatibility with original project init |

> Want the original **v3_uv** priority (`Left → Center → Right`) or `30 cm` trigger distance? Edit `SCAN_LEFT_FIRST` and `OBSTACLE_DISTANCE_CM` in [`firmware/include/config.h`](firmware/include/config.h).

---

## What Was Improved for Reliability

| Area | Before (Legacy Sketches) | After (Restructured Firmware) |
|---|---|---|
| **Code Organization** | 4 separate monolithic `.ino` / `.txt` files | Single shared config + 4 modular HAL/control libs + 3 selectable modes |
| **Motor Ramping State** | `static float` variables inside `drive_side()` keyed by `en == L_EN` | Explicit `MotorChannel` structs inside `MotorDriver` class |
| **Emergency Braking** | `stopRobot()` ramped slowly over several loop cycles | Instant `emergencyStop()` on obstacle detection & boot |
| **Ultrasonic Noise** | 2-sample average (a single `5 cm` glitch triggers false stops) | **Median-of-3** filter + consecutive hit counter + hysteresis (`20/25 cm`) |
| **PID Timer Safety** | Large `dt` spike possible after pauses/recovery | Clamped `dt` (`0.0005 s .. 0.25 s`) + clean reset on every state exit |
| **Serial Overhead** | Printed every single loop iteration (slowed PID loop) | Throttled telemetry (`100 ms`) while keeping state transitions instant |
| **Verification** | No automated tests | Host-compilable unit tests covering IR, PID, ultrasonic math & motor ramping |

---

## Calibration & Documentation

- **[Wiring & Pinout Guide](docs/wiring-and-pinout.md)** — Detailed connections, HC-SR04 `5 V → 3.3 V` resistor divider math, power rails & ESP32 strapping pin cautions.
- **[Firmware Evolution](docs/firmware-evolution.md)** — Side-by-side breakdown of `og_line_follower_3am` → `v4_finalir` and `v3_uv` → `v4_finaluv` → unified architecture.
- **[Calibration & Tuning](docs/calibration-and-tuning.md)** — Step-by-step tuning for `TURN_90_TIME_MS`, IR sensitivity, PID gains, corner slowdown, and troubleshooting.

---

## ROS2 / micro-ROS Roadmap

The standalone firmware intentionally runs **without Wi-Fi, ROS, or micro-ROS** so competition loops stay deterministic and ultra-reliable. Next milestones to evolve toward the full ROS2 Humble stack:

1. Add a `firmware/src/microros_bridge/` environment publishing `/line_array` (`std_msgs/UInt8`) and `/range` (`sensor_msgs/Range`) while subscribing to `/cmd_vel` (`geometry_msgs/Twist`).
2. Add a `ros2_ws/` package with URDF robot description, Gazebo simulation world, and RViz2 config.
3. Add wheel encoders (odometry) for closed-loop 90° turns instead of timed `TURN_90_TIME_MS`.

---

<div align="center">
  Built for <b>AIRena 2026</b> · Maintained in <a href="https://github.com/himanshudubey159/airena-ros2-robot">himanshudubey159/airena-ros2-robot</a>
</div>
