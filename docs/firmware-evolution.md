# Firmware Evolution

This document explains how the four original prototypes preserved in [`legacy/`](../legacy/) evolved into the modular PlatformIO codebase in [`firmware/`](../firmware/).

## Lineage Overview

```text
IR Line-Follower Track:
  legacy/og_line_follower_3am.ino  ──►  legacy/v4_finalir.ino  ──►  firmware/ (MODE_LINE_FOLLOWER)
                                                                             │
Ultrasonic Obstacle-Avoid Track:                                             ├──► firmware/ (MODE_COMBINED)
  legacy/v3_uv.ino                 ──►  legacy/v4_finaluv.ino  ──►  firmware/ (MODE_OBSTACLE_AVOIDER)
```

## 1. Line Follower Evolution (`og_line_follower_3am` → `v4_finalir`)

| Aspect | `og_line_follower_3am.ino` | `v4_finalir.ino` | Restructured `LineFollowerMode` |
|---|---|---|---|
| **PID Control** | `KP=0.35`, `KI=0.0`, `KD=0.05`, clamped `±0.22`, D-term LPF | Same core PID | Extracted to pure C++ `LinePidController` + stale-`dt` guard |
| **Corner Speed** | Dynamic slowdown down to `55%` of `BASE_SPEED` | Same | Same math, host unit-tested |
| **Edge Shaping** | Ramps `±1.0` from `0.30` by `+0.15`/frame | Same | Same math, host unit-tested |
| **Junction Handling** | None (drove straight through `111`) | **Early Junction Commitment** (`011`/`111`/`101` → Left, `110` → Right) | Encapsulated in `IrDecoder::classifyJunction()` |
| **Line-Lost Recovery** | Single-stage `3 s` timed search | **Two-stage**: `2.5 s` 360° sweep → `3.0 s` forward creep → Halt | Clean FSM with PID/timer reset on every transition |
| **Dead-End Bias** | Used previous line error sign | Forces `-1.0` (left sweep) when `edgeHoldCount == 0` | Preserved |
| **Serial Logging** | Printed every loop iteration | Printed every loop iteration | Throttled (`100 ms`) so UART never slows PID |

## 2. Ultrasonic Obstacle Avoider Evolution (`v3_uv` → `v4_finaluv`)

| Aspect | `v3_uv.ino` | `v4_finaluv.ino` | Restructured `ObstacleAvoiderMode` |
|---|---|---|---|
| **Servo Required?** | No (whole-chassis tank turn) | No (whole-chassis tank turn) | No (servo optional via build flag) |
| **Trigger Distance** | `30.0 cm` | **`20.0 cm`** | `20.0 cm` stop + **`25.0 cm` clear hysteresis** |
| **Scan Priority** | **Left → Center → Right** | **Right → Center → Left** | Configurable via `Config::SCAN_LEFT_FIRST` |
| **Rear Check** | None (stopped at dead end) | **Optional 270° Rear Recovery Check** | Enabled by default, symmetric for both priorities |
| **Echo Filtering** | 2-sample average | 2-sample average | **Median-of-3** filter (rejects single spikes) |
| **Dead-End Resume** | Stayed stopped forever | Stayed stopped forever | Auto-resumes if obstacle is removed (`> 25 cm`) |

## 3. New: `MODE_COMBINED` (Default Build)

Because both the line-follower and obstacle-avoider prototypes share the **exact same L298N pinout**, `CombinedMode` brings them together without extra hardware:

- Runs `LineFollowerMode` at full loop speed.
- Polls HC-SR04 every `60 ms` into a **rolling 3-sample median buffer** (no multi-ping blocking stall during clear runs).
- Triggers instant `emergencyStop()` after `2` consecutive detections `≤ 20 cm`.
- Either **stops and waits** until distance `> 25 cm` (`COMBINED_AVOID_ON_BLOCK = false`, default) or launches the **tank-turn avoidance maneuver** (`COMBINED_AVOID_ON_BLOCK = true`).
