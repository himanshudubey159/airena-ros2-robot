#include "motor_driver.h"

#ifdef ARDUINO
#include <Arduino.h>
#include <math.h>
#endif

namespace {
float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

int clampInt(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
}  // namespace

MotorDriver::MotorDriver(int lEn, int lIn1, int lIn2,
                         int rEn, int rIn1, int rIn2,
                         float rampStep)
    : left_{lEn, lIn1, lIn2, 0.0f},
      right_{rEn, rIn1, rIn2, 0.0f},
      rampStep_(rampStep) {}

void MotorDriver::begin() {
#ifdef ARDUINO
  pinMode(left_.enPin, OUTPUT);
  pinMode(left_.in1Pin, OUTPUT);
  pinMode(left_.in2Pin, OUTPUT);
  pinMode(right_.enPin, OUTPUT);
  pinMode(right_.in1Pin, OUTPUT);
  pinMode(right_.in2Pin, OUTPUT);
#endif
  emergencyStop();
}

void MotorDriver::writeHardware(const Channel& ch, float out) {
#ifdef ARDUINO
  const float magnitude = fabsf(out);
  if (magnitude < 0.001f) {
    digitalWrite(ch.in1Pin, LOW);
    digitalWrite(ch.in2Pin, LOW);
    analogWrite(ch.enPin, 0);
    return;
  }
  digitalWrite(ch.in1Pin, out > 0.0f ? HIGH : LOW);
  digitalWrite(ch.in2Pin, out < 0.0f ? HIGH : LOW);
  analogWrite(ch.enPin, clampInt(static_cast<int>(magnitude * 255.0f), 0, 255));
#else
  (void)ch;
  (void)out;
#endif
}

void MotorDriver::applyChannelRamped(Channel& ch, float targetCmd) {
  const float clamped = clampFloat(targetCmd, -1.0f, 1.0f);
  float delta = clamped - ch.lastCmd;
  if (delta > rampStep_) {
    delta = rampStep_;
  } else if (delta < -rampStep_) {
    delta = -rampStep_;
  }
  ch.lastCmd += delta;
  writeHardware(ch, ch.lastCmd);
}

void MotorDriver::applyChannelImmediate(Channel& ch, float cmd) {
  ch.lastCmd = clampFloat(cmd, -1.0f, 1.0f);
  writeHardware(ch, ch.lastCmd);
}

void MotorDriver::setNormalized(float leftCmd, float rightCmd) {
  applyChannelRamped(left_, leftCmd);
  applyChannelRamped(right_, rightCmd);
}

void MotorDriver::moveForward(float speed) {
  setNormalized(speed, speed);
}

void MotorDriver::turnLeftInPlace(float speed) {
  setNormalized(-speed, speed);
}

void MotorDriver::turnRightInPlace(float speed) {
  setNormalized(speed, -speed);
}

void MotorDriver::stopSmooth() {
  setNormalized(0.0f, 0.0f);
}

void MotorDriver::emergencyStop() {
  applyChannelImmediate(left_, 0.0f);
  applyChannelImmediate(right_, 0.0f);
}

void MotorDriver::driveForwardPwm(int pwm) {
  const float norm = clampInt(pwm, 0, 255) / 255.0f;
  applyChannelImmediate(left_, norm);
  applyChannelImmediate(right_, norm);
}

void MotorDriver::driveBackwardPwm(int pwm) {
  const float norm = clampInt(pwm, 0, 255) / 255.0f;
  applyChannelImmediate(left_, -norm);
  applyChannelImmediate(right_, -norm);
}

void MotorDriver::rotateLeftPwmFor(int pwm, unsigned long durationMs) {
  const float norm = clampInt(pwm, 0, 255) / 255.0f;
  applyChannelImmediate(left_, -norm);
  applyChannelImmediate(right_, norm);
#ifdef ARDUINO
  delay(durationMs);
#else
  (void)durationMs;
#endif
  emergencyStop();
}

void MotorDriver::rotateRightPwmFor(int pwm, unsigned long durationMs) {
  const float norm = clampInt(pwm, 0, 255) / 255.0f;
  applyChannelImmediate(left_, norm);
  applyChannelImmediate(right_, -norm);
#ifdef ARDUINO
  delay(durationMs);
#else
  (void)durationMs;
#endif
  emergencyStop();
}
