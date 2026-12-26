# Calibration, Tuning & Troubleshooting

Every tunable constant lives in one file: [`firmware/include/config.h`](../firmware/include/config.h). Follow this sequence on your actual competition floor with **freshly charged 18650 batteries**.

## 1. Calibrate IR Line Sensors (Hardware First)

1. Flash `line_follower` or `combined` mode and open Serial Monitor at `115200` baud.
2. Hold the robot so sensors sit **3–5 mm** above the floor.
3. Adjust each IR module's blue potentiometer screw:
   - Over the **white floor**: LED should be **OFF** (`0` in Serial log).
   - Over the **black tape**: LED should be **ON** (`1` in Serial log).
4. If your IR modules output `LOW` on black tape instead of `HIGH`, change `LINE_ACTIVE_STATE` in `config.h` from `1` to `0`.

## 2. Calibrate `TURN_90_TIME_MS` (Ultrasonic Mode)

Because there are no wheel encoders yet, 90° turns are timed open-loop:

1. Flash `obstacle_avoider` mode and place a box `15 cm` in front of the robot.
2. Watch the first tank turn (`RIGHT` in `v4_finaluv`):
   - **Turns less than 90°** (e.g. ~70°): increase `TURN_90_TIME_MS` (try `+50` to `+100 ms`).
   - **Turns more than 90°** (e.g. ~115°): decrease `TURN_90_TIME_MS` (try `−40` to `−80 ms`).
3. `TURN_180_TIME_MS` and `TURN_270_TIME_MS` scale automatically from `TURN_90_TIME_MS`.
4. Note: **battery voltage and floor friction** change turn angles significantly — always re-check before a competition run.

## 3. Tune PID & Corner Speed (`LINE_FOLLOWER` / `COMBINED`)

| Symptom | Likely Cause | Adjustment in `config.h` |
|---|---|---|
| Robot weaves/oscillates on straight lines | `PID_KP` too high or `PID_KD` too low | Lower `PID_KP` by `0.05`, or raise `PID_KD` by `0.02` |
| Robot drifts off sharp 90° corners | `BASE_SPEED` too high or `PID_OUTPUT_CLAMP` too small | Lower `BASE_SPEED` (`0.30`), lower `CORNER_MIN_SPEED_FACTOR` (`0.45`), or raise `PID_OUTPUT_CLAMP` (`0.28`) |
| Robot reacts too slowly to sudden bends | Edge ramp too gentle | Raise `EDGE_CORRECTION_RAMP_START` (`0.45`) |
| Motors buzz at low speed without turning | Below L298N + TT motor static friction | Raise `BASE_SPEED` (`0.40+`) or `RECOVERY_SPEED` |
| Motors stall when reversing during tank turn | Low battery or high `TURN_SPEED_PWM` sag | Charge 18650 cells; test `TURN_SPEED_PWM` between `120–160` |

## 4. Common Issues & Fixes

- **ESP32 fails to upload ("Failed to connect"):** Hold the `BOOT` button on the ESP32 DevKit when PlatformIO prints `Connecting...`, release once upload starts.
- **Ultrasonic always reads `200.0 cm`:** Check `TRIG` → `GPIO 33`, `ECHO` → divider → `GPIO 32`, verify HC-SR04 has **5 V** on `VCC` (many HC-SR04 units fail on `3.3 V`).
- **Ultrasonic stuck at `0.0 cm` or random false stops:** Make sure `ECHO` is not shorted to `GND`, wait for `SETTLE_DELAY_MS`, and keep soft/angled fabric objects out of test runs.
- **Robot pulls slightly left or right while driving straight:** TT DC motors rarely match identically. You can add a tiny left/right trim multiplier inside `MotorDriver::setNormalized()` if needed.
- **Robot fails to boot when wired to L298N:** Check `GPIO 12` (`L_IN1`) is not pulled `HIGH` at reset. Disconnect `L_IN1` temporarily to confirm — if it boots cleanly, reassign `L_IN1_PIN` in `config.h` to a non-strapping pin (e.g. `GPIO 19`).
