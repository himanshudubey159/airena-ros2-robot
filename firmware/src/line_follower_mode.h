#pragma once

#include "ir_array.h"
#include "motor_driver.h"
#include "pid_controller.h"

// ============================================================================
// Line Follower Mode (restructured from v4_finalir)
//
// Features:
//   - Smooth anti-windup PID with derivative low-pass filter
//   - Cornering speed adaptation (slows down smoothly before/during turns)
//   - Edge-correction ramping for single-outer-sensor readings
//   - Early Junction Commitment latching with left-hand priority
//   - Two-stage line-lost recovery (360° sweep -> forward creep -> halt)
// ============================================================================

enum class RobotState {
  LineFollow,
  JunctionTurn,
  RecoverRotate,
  RecoverForward,
  Halt
};

class LineFollowerMode {
 public:
  LineFollowerMode(MotorDriver& motors, IrArray& ir, LinePidController& pid);

  void begin();
  void step();

  // Resets controller timers/state after an external pause (e.g. obstacle wait).
  void resumeFromPause();

  RobotState state() const { return state_; }

 private:
  void changeState(RobotState next);
  void beginRecovery();
  const char* stateName(RobotState s) const;

  MotorDriver&       motors_;
  IrArray&           ir_;
  LinePidController& pid_;

  RobotState    state_               = RobotState::LineFollow;
  JunctionDir   activeJunction_      = JunctionDir::None;
  unsigned long recoveryStartMs_     = 0;
  unsigned long lastPidTimeMs_       = 0;
  unsigned long lastTelemetryMs_     = 0;
  int           lineReacquireCount_  = 0;
  float         lastLineDirection_   = 0.0f;  // -1 left, +1 right, 0 unknown
};
