#pragma once

#include <stdint.h>

// ============================================================================
// L298N Dual H-Bridge Motor Driver
//
// Improvements over legacy drive_side():
//   - Per-channel state stored inside MotorChannel structs (no fragile static
//     variables keyed on comparing en == L_EN).
//   - Explicit emergencyStop() for instant zero-coast braking on obstacles.
//   - Shared interface for both normalized PID control (-1.0..+1.0) and raw
//     PWM tank turns (0..255).
// ============================================================================

class MotorDriver {
 public:
  struct Channel {
    int   enPin;
    int   in1Pin;
    int   in2Pin;
    float lastCmd;
  };

  MotorDriver(int lEn, int lIn1, int lIn2,
              int rEn, int rIn1, int rIn2,
              float rampStep = 0.06f);

  void begin();

  // Normalized differential drive commands in [-1.0, +1.0], slew-rate limited.
  void setNormalized(float leftCmd, float rightCmd);
  void moveForward(float speed);
  void turnLeftInPlace(float speed);
  void turnRightInPlace(float speed);
  void stopSmooth();

  // Immediate stop (bypasses ramp step) — safe for obstacle detection & boot.
  void emergencyStop();

  // Timed tank turns using raw PWM (used by the ultrasonic obstacle avoider).
  void driveForwardPwm(int pwm);
  void driveBackwardPwm(int pwm);
  void rotateLeftPwmFor(int pwm, unsigned long durationMs);
  void rotateRightPwmFor(int pwm, unsigned long durationMs);

  float lastLeftCmd() const { return left_.lastCmd; }
  float lastRightCmd() const { return right_.lastCmd; }

 private:
  void applyChannelRamped(Channel& ch, float targetCmd);
  void applyChannelImmediate(Channel& ch, float cmd);
  void writeHardware(const Channel& ch, float out);

  Channel left_;
  Channel right_;
  float   rampStep_;
};
