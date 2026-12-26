#pragma once

// ============================================================================
// AIRena ESP32 Robot — Single Source of Truth Configuration
//
// Pinout matches all original competition builds (og_line_follower_3am,
// v4_finalir, v3_uv, v4_finaluv) so you can flash any mode without rewiring.
// ============================================================================

namespace Config {

// ---- IR Line Sensor Array (3-channel digital, active HIGH = black line) ----
// NOTE: GPIOs 34, 35, 36 are input-only ADC1 pins with NO internal pull-ups.
constexpr int IR_LEFT_PIN   = 35;  // D35
constexpr int IR_CENTER_PIN = 34;  // D34
constexpr int IR_RIGHT_PIN  = 36;  // VP
constexpr int LINE_ACTIVE_STATE = 1;  // HIGH when sensor is over the black line

// ---- L298N Dual H-Bridge Motor Driver Pins ---------------------------------
// Left Motor (Channel A) — NOTE: GPIO 12 (MTDI) is a boot strapping pin; keep LOW at reset.
constexpr int L_EN_PIN  = 13;  // ENA (PWM speed)
constexpr int L_IN1_PIN = 12;  // IN1
constexpr int L_IN2_PIN = 14;  // IN2

// Right Motor (Channel B)
constexpr int R_EN_PIN  = 27;  // ENB (PWM speed)
constexpr int R_IN1_PIN = 26;  // IN3
constexpr int R_IN2_PIN = 25;  // IN4

// ---- HC-SR04 Ultrasonic Distance Sensor Pins -------------------------------
// WARNING: ECHO is 5V output on standard HC-SR04! Use a 1kΩ / 2kΩ voltage divider to GPIO 32.
constexpr int TRIG_PIN = 33;
constexpr int ECHO_PIN = 32;

// ---- Optional SG90 Servo (kept fixed at center if attached) ----------------
constexpr int SERVO_PIN = 2;
constexpr int SERVO_CENTER_DEG = 90;
#ifndef ENABLE_SERVO_PARKING
#define ENABLE_SERVO_PARKING 0
#endif

// ---- Line-Follower PID & Motion Tuning (from v4_finalir) -------------------
constexpr float PID_KP                 = 0.35f;
constexpr float PID_KI                 = 0.0f;
constexpr float PID_KD                 = 0.05f;
constexpr float BASE_SPEED             = 0.35f;

constexpr float PID_OUTPUT_CLAMP       = 0.22f;  // Max steering correction (±)
constexpr float PID_INTEGRAL_CLAMP     = 0.50f;  // Anti-windup clamp
constexpr float DERIV_FILTER_ALPHA     = 0.20f;  // Low-pass filter for D term (0..1)
constexpr float MOTOR_RAMP_STEP        = 0.06f;  // Max normalized duty change per update

// ---- Cornering Speed Adaptation (momentum compensation) --------------------
constexpr float CORNER_MIN_SPEED_FACTOR = 0.55f;  // Fraction of BASE_SPEED at max turn severity
constexpr float SEVERITY_FILTER_ALPHA   = 0.25f;

// ---- Gentle Edge-Detection Ramp --------------------------------------------
constexpr float EDGE_CORRECTION_RAMP_START = 0.30f;
constexpr float EDGE_CORRECTION_RAMP_STEP  = 0.15f;

// ---- Early Junction Commitment (v4_finalir) --------------------------------
constexpr float JUNCTION_SPEED_FACTOR = 0.60f;
constexpr float JUNCTION_STEER_FACTOR = 1.50f;  // Multiplier on PID_OUTPUT_CLAMP

// ---- Two-Stage Line-Lost Recovery (v4_finalir) -----------------------------
constexpr unsigned long ROTATE_360_TIMEOUT_MS     = 2500UL;
constexpr unsigned long FORWARD_SEARCH_TIMEOUT_MS = 3000UL;
constexpr int           LINE_REACQUIRE_THRESHOLD  = 3;
constexpr float         RECOVERY_SPEED            = BASE_SPEED * 0.60f;

// ---- Ultrasonic Obstacle Avoider Tuning (from v4_finaluv) ------------------
constexpr int           MAX_SPEED_PWM               = 150;     // 0..255 cruising PWM
constexpr int           TURN_SPEED_PWM              = 130;     // 0..255 in-place turn PWM
constexpr float         OBSTACLE_DISTANCE_CM        = 20.0f;   // v4_finaluv (v3_uv used 30.0f)
constexpr float         OBSTACLE_CLEAR_DISTANCE_CM  = 25.0f;   // Hysteresis clear threshold
constexpr unsigned long ULTRASONIC_TIMEOUT_US       = 30000UL; // ~5 m acoustic timeout
constexpr float         ULTRASONIC_MAX_RANGE_CM     = 200.0f;  // Returned on timeout (clear)
constexpr unsigned long ULTRASONIC_SAMPLE_GAP_MS    = 25UL;    // Inter-ping anti-echo delay

// Calibrate TURN_90_TIME_MS on your robot's actual floor, battery level, and wheels!
constexpr unsigned long TURN_90_TIME_MS  = 450UL;
constexpr unsigned long TURN_180_TIME_MS = TURN_90_TIME_MS * 2UL;
constexpr unsigned long TURN_270_TIME_MS = TURN_90_TIME_MS * 3UL;
constexpr unsigned long SETTLE_DELAY_MS  = 250UL;

// Set true for v3_uv priority (Left->Center->Right), false for v4_finaluv (Right->Center->Left)
constexpr bool SCAN_LEFT_FIRST           = false;
// Check directly behind (270° turn) when Right, Center, and Left are all blocked
constexpr bool ENABLE_270_RECOVERY_CHECK = true;

// ---- Combined Mode Settings ------------------------------------------------
// Poll interval keeps ultrasonic echo waits from stalling PID control on clear tracks.
constexpr unsigned long COMBINED_SONAR_POLL_MS   = 60UL;
constexpr int           COMBINED_OBSTACLE_HITS   = 2;     // Consecutive detections required
constexpr bool          COMBINED_AVOID_ON_BLOCK  = false; // false=stop & wait, true=tank-turn avoid

// ---- Diagnostics & Telemetry -----------------------------------------------
constexpr unsigned long SERIAL_BAUD            = 115200UL;
constexpr unsigned long TELEMETRY_INTERVAL_MS  = 100UL;   // Prevents Serial spam from slowing PID
constexpr unsigned long AVOID_LOOP_DELAY_MS    = 50UL;

}  // namespace Config
