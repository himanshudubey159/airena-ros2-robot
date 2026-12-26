#include <Arduino.h>

#include "config.h"
#include "ir_array.h"
#include "motor_driver.h"
#include "pid_controller.h"
#include "ultrasonic_sensor.h"

#include "combined_mode.h"
#include "line_follower_mode.h"
#include "obstacle_avoider_mode.h"

#if ENABLE_SERVO_PARKING
#include <ESP32Servo.h>
static Servo gServo;
#endif

// Default to combined mode if no build flag is explicitly provided.
#if !defined(MODE_COMBINED) && !defined(MODE_LINE_FOLLOWER) && !defined(MODE_OBSTACLE_AVOIDER)
#define MODE_COMBINED
#endif

// ---- Hardware Singletons ---------------------------------------------------
static MotorDriver gMotors(
    Config::L_EN_PIN, Config::L_IN1_PIN, Config::L_IN2_PIN,
    Config::R_EN_PIN, Config::R_IN1_PIN, Config::R_IN2_PIN,
    Config::MOTOR_RAMP_STEP);

static IrArray gIr(
    Config::IR_LEFT_PIN,
    Config::IR_CENTER_PIN,
    Config::IR_RIGHT_PIN,
    Config::LINE_ACTIVE_STATE);

static UltrasonicSensor gSonar(
    Config::TRIG_PIN,
    Config::ECHO_PIN,
    Config::ULTRASONIC_TIMEOUT_US,
    Config::ULTRASONIC_MAX_RANGE_CM,
    Config::ULTRASONIC_SAMPLE_GAP_MS);

static const PidParams kPidParams = {
    Config::PID_KP,
    Config::PID_KI,
    Config::PID_KD,
    Config::PID_OUTPUT_CLAMP,
    Config::PID_INTEGRAL_CLAMP,
    Config::DERIV_FILTER_ALPHA,
    Config::CORNER_MIN_SPEED_FACTOR,
    Config::SEVERITY_FILTER_ALPHA,
    Config::EDGE_CORRECTION_RAMP_START,
    Config::EDGE_CORRECTION_RAMP_STEP
};

static LinePidController   gPid(kPidParams);
static LineFollowerMode    gLineMode(gMotors, gIr, gPid);
static ObstacleAvoiderMode gAvoidMode(gMotors, gSonar);
static CombinedMode        gCombinedMode(gMotors, gLineMode, gAvoidMode, gSonar);

void setup() {
  Serial.begin(Config::SERIAL_BAUD);
  delay(300);
  Serial.println();
  Serial.println("====================================================");
  Serial.println(" AIRena ESP32 Robot Firmware");
  Serial.println("====================================================");

  gMotors.begin();
  gIr.begin();
  gSonar.begin();

#if ENABLE_SERVO_PARKING
  gServo.setPeriodHertz(50);
  gServo.attach(Config::SERVO_PIN, 500, 2400);
  gServo.write(Config::SERVO_CENTER_DEG);
  Serial.printf("[BOOT] Servo parked at %d deg (GPIO %d)\n",
                Config::SERVO_CENTER_DEG, Config::SERVO_PIN);
#endif

#if defined(MODE_LINE_FOLLOWER)
  Serial.println("[MODE] LINE_FOLLOWER (PID + Early Junction Latching + 2-Stage Recovery)");
  gLineMode.begin();
#elif defined(MODE_OBSTACLE_AVOIDER)
  Serial.println("[MODE] OBSTACLE_AVOIDER (Ultrasonic Tank-Turn, No Servo)");
  gAvoidMode.begin();
#else
  Serial.println("[MODE] COMBINED (PID Line Follower + Ultrasonic Safety Guard)");
  gCombinedMode.begin();
#endif
}

void loop() {
#if defined(MODE_LINE_FOLLOWER)
  gLineMode.step();
#elif defined(MODE_OBSTACLE_AVOIDER)
  gAvoidMode.step();
#else
  gCombinedMode.step();
#endif
}
