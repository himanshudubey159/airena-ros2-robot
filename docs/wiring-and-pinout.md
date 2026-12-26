# Wiring, Power & Pinout Guide

This document details the exact electrical wiring used across every firmware mode (`combined`, `line_follower`, and `obstacle_avoider`) so you never need to rewire when switching builds.

<p align="center">
  <img src="images/wiring_schematic.svg" alt="ESP32 Robot Wiring Schematic" width="940"/>
</p>

## 1. Complete Pin Mapping Table

| Module | Module Pin | ESP32 Pin | Notes |
|---|---|---|---|
| **Left IR Sensor** | `OUT` | `GPIO 35` (`D35`) | Input-only ADC1 pin (no internal pull-up/down) |
| **Center IR Sensor** | `OUT` | `GPIO 34` (`D34`) | Input-only ADC1 pin (no internal pull-up/down) |
| **Right IR Sensor** | `OUT` | `GPIO 36` (`VP`) | Input-only ADC1 pin (no internal pull-up/down) |
| **L298N Motor Driver** | `ENA` | `GPIO 13` | PWM speed for Left motor — **remove ENA jumper cap** |
| **L298N Motor Driver** | `IN1` | `GPIO 12` | Left direction A — **strapping pin (MTDI)**, see caution below |
| **L298N Motor Driver** | `IN2` | `GPIO 14` | Left direction B |
| **L298N Motor Driver** | `ENB` | `GPIO 27` | PWM speed for Right motor — **remove ENB jumper cap** |
| **L298N Motor Driver** | `IN3` | `GPIO 26` | Right direction A |
| **L298N Motor Driver** | `IN4` | `GPIO 25` | Right direction B |
| **HC-SR04 Ultrasonic** | `TRIG` | `GPIO 33` | Direct connection OK (`3.3 V` triggers HC-SR04 reliably) |
| **HC-SR04 Ultrasonic** | `ECHO` | `GPIO 32` | **Use 1 kΩ / 2 kΩ voltage divider!** (`5 V` → `3.33 V`) |
| **SG90 Servo** *(optional)* | Signal (Orange/Yellow) | `GPIO 2` | Only enabled with `-D ENABLE_SERVO_PARKING=1` |

## 2. HC-SR04 Voltage Divider (Mandatory for ESP32 Longevity)

Most standard HC-SR04 modules run on `5 V` and output a `5 V` logic pulse on `ECHO`. ESP32 GPIOs are **NOT 5 V tolerant**. Protect `GPIO 32` with two cheap resistors:

```text
HC-SR04 ECHO (5V) ──[ 1 kΩ ]──┬──► ESP32 GPIO 32 (≈ 3.33 V)
                              │
                           [ 2 kΩ ]
                              │
                             GND
```

$$V_{\text{out}} = 5\text{ V} \times \frac{2\text{ k}\Omega}{1\text{ k}\Omega + 2\text{ k}\Omega} \approx 3.33\text{ V}$$

*(Alternatively, buy an **HC-SR04P** module, which operates natively at `3.3 V`.)*

## 3. Power Architecture

- **Battery pack:** 2× `3.7 V` 18650 Li-ion cells in series = `7.4 V` nominal (`8.4 V` fully charged).
- **Motor power:** Connect battery `+` (through a power switch) to L298N `+12V / VMS` screw terminal.
- **Logic power:** With the L298N `5V Enable` jumper installed (safe up to `12 V`), L298N's onboard `5 V` output can feed the ESP32 `VIN` pin and HC-SR04 `VCC`.
  - **Best practice for heavy loads / servo:** Use a dedicated `5 V` buck converter (`LM2596` or `MP1584`) for the ESP32 and servo to eliminate brownout resets when motors stall!
- **Common ground:** Battery `−`, L298N `GND`, ESP32 `GND`, IR module `GND`, HC-SR04 `GND`, and servo `GND` **must all connect together**.

## 4. ESP32 Hardware Gotchas & Pre-Power Checklist

- **GPIO 12 (`L_IN1`) boot strapping pin:** If pulled `HIGH` during reset/boot, the ESP32 switches flash voltage to `1.8 V` and refuses to boot. The L298N inputs are high-impedance / weak pull-down so this usually works cleanly, but **never wire an external pull-up** to GPIO 12. (If you ever hit boot loops, move `L_IN1_PIN` in `firmware/include/config.h` to e.g. GPIO 19.)
- **GPIOs 34, 35, 36 are input-only:** Perfect for IR sensor digital outputs, but they have **no internal pull-up or pull-down resistors**. Standard LM393 IR modules drive their output actively, so this works as wired.
- **Brownout resets on USB unplug:** If the ESP32 resets the moment both motors start spinning, your battery cells are sagging under load — recharge both 18650 cells or add a `470–1000 µF` electrolytic capacitor across the L298N `VMS/GND` terminals.
- **Direction check:** Lift the wheels off the table on first boot. If a motor spins backward when commanded forward, simply swap its two wire leads on the L298N `OUT1/OUT2` (or `OUT3/OUT4`) terminal block.
