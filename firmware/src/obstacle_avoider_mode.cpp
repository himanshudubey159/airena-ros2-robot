#include "obstacle_avoider_mode.h"

#include <Arduino.h>
#include "config.h"

ObstacleAvoiderMode::ObstacleAvoiderMode(MotorDriver& motors,
                                         UltrasonicSensor& sonar)
    : motors_(motors), sonar_(sonar) {}

void ObstacleAvoiderMode::begin() {
  haltedAtDeadEnd_ = false;
  Serial.printf("[BOOT] Obstacle Avoider ready (threshold=%.1f cm, priority=%s, rear270=%s)\n",
                Config::OBSTACLE_DISTANCE_CM,
                Config::SCAN_LEFT_FIRST ? "L->C->R" : "R->C->L",
                Config::ENABLE_270_RECOVERY_CHECK ? "ON" : "OFF");
  sonar_.warmup(3);
}

void ObstacleAvoiderMode::turnFirstSide(unsigned long durationMs) {
  if (Config::SCAN_LEFT_FIRST) {
    motors_.rotateLeftPwmFor(Config::TURN_SPEED_PWM, durationMs);
  } else {
    motors_.rotateRightPwmFor(Config::TURN_SPEED_PWM, durationMs);
  }
}

void ObstacleAvoiderMode::turnOppositeSide(unsigned long durationMs) {
  if (Config::SCAN_LEFT_FIRST) {
    motors_.rotateRightPwmFor(Config::TURN_SPEED_PWM, durationMs);
  } else {
    motors_.rotateLeftPwmFor(Config::TURN_SPEED_PWM, durationMs);
  }
}

bool ObstacleAvoiderMode::scanAndAvoid() {
  const char* firstLabel = Config::SCAN_LEFT_FIRST ? "LEFT" : "RIGHT";
  const char* thirdLabel = Config::SCAN_LEFT_FIRST ? "RIGHT" : "LEFT";

  motors_.emergencyStop();
  delay(Config::SETTLE_DELAY_MS);

  // 1) Check primary side (RIGHT in v4_finaluv, LEFT in v3_uv)
  turnFirstSide(Config::TURN_90_TIME_MS);
  delay(Config::SETTLE_DELAY_MS);
  const float dFirst = sonar_.readMedianCm();
  Serial.printf("[SCAN] %s: %.1f cm\n", firstLabel, dFirst);
  if (dFirst > Config::OBSTACLE_CLEAR_DISTANCE_CM) {
    motors_.driveForwardPwm(Config::MAX_SPEED_PWM);
    return true;
  }

  // 2) Undo primary turn -> back to CENTER
  turnOppositeSide(Config::TURN_90_TIME_MS);
  delay(Config::SETTLE_DELAY_MS);
  const float dCenter = sonar_.readMedianCm();
  Serial.printf("[SCAN] CENTER: %.1f cm\n", dCenter);
  if (dCenter > Config::OBSTACLE_CLEAR_DISTANCE_CM) {
    motors_.driveForwardPwm(Config::MAX_SPEED_PWM);
    return true;
  }

  // 3) Check opposite side (LEFT in v4_finaluv, RIGHT in v3_uv)
  turnOppositeSide(Config::TURN_90_TIME_MS);
  delay(Config::SETTLE_DELAY_MS);
  const float dThird = sonar_.readMedianCm();
  Serial.printf("[SCAN] %s: %.1f cm\n", thirdLabel, dThird);
  if (dThird > Config::OBSTACLE_CLEAR_DISTANCE_CM) {
    motors_.driveForwardPwm(Config::MAX_SPEED_PWM);
    return true;
  }

  // 4) Optional 270° rear recovery check
  // From third side (±90°), turning 270° back toward the primary side lands at 180° (REAR).
  if (Config::ENABLE_270_RECOVERY_CHECK) {
    turnFirstSide(Config::TURN_270_TIME_MS);
    delay(Config::SETTLE_DELAY_MS);
    const float dRear = sonar_.readMedianCm();
    Serial.printf("[SCAN] REAR (270° recovery): %.1f cm\n", dRear);
    if (dRear > Config::OBSTACLE_CLEAR_DISTANCE_CM) {
      motors_.driveForwardPwm(Config::MAX_SPEED_PWM);
      return true;
    }

    // All 4 directions blocked -> return 180° to original front and halt.
    turnOppositeSide(Config::TURN_180_TIME_MS);
    motors_.emergencyStop();
    Serial.println("[SCAN] Dead end (all 4 directions blocked) — stopped facing origin");
    return false;
  }

  // Recovery disabled -> return 90° to original front and halt.
  turnFirstSide(Config::TURN_90_TIME_MS);
  motors_.emergencyStop();
  Serial.println("[SCAN] Dead end (3 directions blocked) — stopped facing origin");
  return false;
}

void ObstacleAvoiderMode::step() {
  const float distance = sonar_.readMedianCm();
  Serial.printf("[SONAR] Front: %.1f cm\n", distance);

  if (haltedAtDeadEnd_) {
    if (distance > Config::OBSTACLE_CLEAR_DISTANCE_CM) {
      Serial.println("[SONAR] Path cleared — resuming forward motion");
      haltedAtDeadEnd_ = false;
      motors_.driveForwardPwm(Config::MAX_SPEED_PWM);
    }
    delay(Config::AVOID_LOOP_DELAY_MS);
    return;
  }

  if (distance <= Config::OBSTACLE_DISTANCE_CM) {
    const bool foundPath = scanAndAvoid();
    if (!foundPath) {
      haltedAtDeadEnd_ = true;
    }
  } else {
    motors_.driveForwardPwm(Config::MAX_SPEED_PWM);
  }

  delay(Config::AVOID_LOOP_DELAY_MS);
}
