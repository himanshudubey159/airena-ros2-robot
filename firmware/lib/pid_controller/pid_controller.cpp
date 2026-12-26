#include "pid_controller.h"

#include <cmath>

namespace {
float clampVal(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
}  // namespace

LinePidController::LinePidController(const PidParams& params) : params_(params) {}

void LinePidController::reset() {
  integral_           = 0.0f;
  lastError_          = 0.0f;
  filteredDerivative_ = 0.0f;
  turnSeverity_       = 0.0f;
  edgeHoldCount_      = 0;
  hasLastError_       = false;
}

float LinePidController::update(float error, float dtSeconds) {
  // Guard against division by zero or huge dt spikes after recovery/obstacle stops.
  float dt = dtSeconds;
  if (dt <= 0.0005f || dt > 0.25f) {
    dt = 0.02f;
  }

  integral_ += error * dt;
  integral_ = clampVal(integral_, -params_.integralClamp, params_.integralClamp);

  const float rawDeriv = hasLastError_ ? (error - lastError_) / dt : 0.0f;
  filteredDerivative_ =
      params_.derivFilterAlpha * rawDeriv +
      (1.0f - params_.derivFilterAlpha) * filteredDerivative_;

  const float output =
      params_.kp * error +
      params_.ki * integral_ +
      params_.kd * filteredDerivative_;

  lastError_    = error;
  hasLastError_ = true;

  return clampVal(output, -params_.outputClamp, params_.outputClamp);
}

float LinePidController::updateTurnSeverity(float rawError) {
  const float instant = clampVal(std::fabs(rawError), 0.0f, 1.0f);
  turnSeverity_ =
      params_.severityFilterAlpha * instant +
      (1.0f - params_.severityFilterAlpha) * turnSeverity_;
  return turnSeverity_;
}

float LinePidController::computeAdaptiveBaseSpeed(float baseSpeed, float rawError) {
  const float sev = updateTurnSeverity(rawError);
  const float factor = 1.0f - (1.0f - params_.cornerMinSpeedFactor) * sev;
  return baseSpeed * factor;
}

float LinePidController::shapeEdgeCorrection(float rawError) {
  const bool edgeOnly = (std::fabs(rawError) >= 0.99f);
  if (!edgeOnly) {
    edgeHoldCount_ = 0;
    return rawError;
  }

  edgeHoldCount_++;
  float magnitude =
      params_.edgeRampStart + params_.edgeRampStep * static_cast<float>(edgeHoldCount_ - 1);
  magnitude = clampVal(magnitude, params_.edgeRampStart, 1.0f);
  return (rawError > 0.0f) ? magnitude : -magnitude;
}
