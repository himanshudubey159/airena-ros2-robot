#include "line_follower_mode.h"

#include <Arduino.h>
#include "config.h"

LineFollowerMode::LineFollowerMode(MotorDriver& motors,
                                   IrArray& ir,
                                   LinePidController& pid)
    : motors_(motors), ir_(ir), pid_(pid) {}

void LineFollowerMode::begin() {
  pid_.reset();
  lastPidTimeMs_      = 0;
  lastTelemetryMs_    = 0;
  lineReacquireCount_ = 0;
  lastLineDirection_  = 0.0f;
  activeJunction_     = JunctionDir::None;
  changeState(RobotState::LineFollow);
}

void LineFollowerMode::resumeFromPause() {
  pid_.reset();
  lastPidTimeMs_      = 0;
  lineReacquireCount_ = 0;
  activeJunction_     = JunctionDir::None;
  changeState(RobotState::LineFollow);
}

const char* LineFollowerMode::stateName(RobotState s) const {
  switch (s) {
    case RobotState::LineFollow:     return "LINE_FOLLOW";
    case RobotState::JunctionTurn:   return "JUNCTION_TURN";
    case RobotState::RecoverRotate:  return "RECOVER_ROTATE";
    case RobotState::RecoverForward: return "RECOVER_FORWARD";
    case RobotState::Halt:           return "HALT";
  }
  return "UNKNOWN";
}

void LineFollowerMode::changeState(RobotState next) {
  if (state_ == next) return;
  state_ = next;
  Serial.printf("[STATE] %s\n", stateName(next));
}

void LineFollowerMode::beginRecovery() {
  recoveryStartMs_ = millis();
  pid_.reset();
  lastPidTimeMs_ = 0;
  changeState(RobotState::RecoverRotate);
}

void LineFollowerMode::step() {
  const unsigned long now  = millis();
  const uint8_t       bits = ir_.readBits();

  if (now - lastTelemetryMs_ >= Config::TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs_ = now;
    Serial.printf("[LINE] state=%s L:%d C:%d R:%d sev=%.2f\n",
                  stateName(state_),
                  (bits & 0b001) != 0,
                  (bits & 0b010) != 0,
                  (bits & 0b100) != 0,
                  pid_.turnSeverity());
  }

  switch (state_) {
    case RobotState::LineFollow: {
      if (IrDecoder::isLineLost(bits)) {
        // Dead-end priority: if we did not drift off via a single outer edge,
        // force leftward sweep (Left -> Straight -> Right).
        if (pid_.edgeHoldCount() == 0) {
          lastLineDirection_ = -1.0f;
        }
        beginRecovery();
        break;
      }

      const JunctionDir jdir = IrDecoder::classifyJunction(bits);
      if (jdir != JunctionDir::None) {
        activeJunction_ = jdir;
        Serial.printf("[JUNCTION] Latching %s (bits=0x%X)\n",
                      jdir == JunctionDir::Left ? "LEFT" : "RIGHT", bits);
        changeState(RobotState::JunctionTurn);
        break;
      }

      const float rawError = IrDecoder::computeLineError(bits);
      if (rawError != 0.0f) {
        lastLineDirection_ = rawError;
      }

      const float dynamicBase =
          pid_.computeAdaptiveBaseSpeed(Config::BASE_SPEED, rawError);
      const float shapedError = pid_.shapeEdgeCorrection(rawError);

      const float dt = (lastPidTimeMs_ == 0)
                           ? 0.02f
                           : (now - lastPidTimeMs_) / 1000.0f;
      lastPidTimeMs_ = now;

      const float corr = pid_.update(shapedError, dt);
      motors_.setNormalized(dynamicBase + corr, dynamicBase - corr);
      break;
    }

    case RobotState::JunctionTurn: {
      if (IrDecoder::isLineLost(bits)) {
        Serial.println("[JUNCTION] Branch lost mid-turn; initiating left-priority sweep");
        lastLineDirection_ = -1.0f;
        beginRecovery();
        break;
      }

      if (IrDecoder::isCenteredOnly(bits)) {
        Serial.println("[JUNCTION] Re-centered on target branch; resuming PID");
        activeJunction_ = JunctionDir::None;
        pid_.reset();
        lastPidTimeMs_ = 0;
        changeState(RobotState::LineFollow);
        break;
      }

      const float juncBase  = Config::BASE_SPEED * Config::JUNCTION_SPEED_FACTOR;
      const float juncSteer = Config::PID_OUTPUT_CLAMP * Config::JUNCTION_STEER_FACTOR;
      if (activeJunction_ == JunctionDir::Left) {
        motors_.setNormalized(juncBase - juncSteer, juncBase + juncSteer);
      } else {
        motors_.setNormalized(juncBase + juncSteer, juncBase - juncSteer);
      }
      break;
    }

    case RobotState::RecoverRotate: {
      if (!IrDecoder::isLineLost(bits)) {
        Serial.println("[RECOVER] Line reacquired during sweep; resuming PID");
        pid_.reset();
        lastPidTimeMs_ = 0;
        changeState(RobotState::LineFollow);
        break;
      }

      if (now - recoveryStartMs_ >= Config::ROTATE_360_TIMEOUT_MS) {
        Serial.println("[RECOVER] 360 sweep timeout; entering forward creep");
        recoveryStartMs_ = now;
        changeState(RobotState::RecoverForward);
        break;
      }

      if (lastLineDirection_ < 0.0f) {
        motors_.turnLeftInPlace(Config::RECOVERY_SPEED);
      } else {
        motors_.turnRightInPlace(Config::RECOVERY_SPEED);
      }
      break;
    }

    case RobotState::RecoverForward: {
      if (!IrDecoder::isLineLost(bits)) {
        Serial.println("[RECOVER] Line reacquired during forward creep; resuming PID");
        pid_.reset();
        lastPidTimeMs_ = 0;
        changeState(RobotState::LineFollow);
        break;
      }

      if (now - recoveryStartMs_ >= Config::FORWARD_SEARCH_TIMEOUT_MS) {
        motors_.emergencyStop();
        Serial.println("[RECOVER] Search exhausted; halting");
        changeState(RobotState::Halt);
        break;
      }

      motors_.moveForward(Config::RECOVERY_SPEED);
      break;
    }

    case RobotState::Halt: {
      motors_.emergencyStop();
      if (!IrDecoder::isLineLost(bits)) {
        lineReacquireCount_++;
        if (lineReacquireCount_ >= Config::LINE_REACQUIRE_THRESHOLD) {
          lineReacquireCount_ = 0;
          Serial.println("[LINE] Line confirmed while halted; resuming");
          pid_.reset();
          lastPidTimeMs_ = 0;
          changeState(RobotState::LineFollow);
        }
      } else {
        lineReacquireCount_ = 0;
      }
      break;
    }
  }
}
