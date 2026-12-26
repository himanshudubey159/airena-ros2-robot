#pragma once

// ============================================================================
// Anti-Windup PID Controller + Corner Speed Adaptation + Edge-Correction Ramp
//
// Pure C++ (zero Arduino dependency) — fully testable on the host.
// ============================================================================

struct PidParams {
  float kp;
  float ki;
  float kd;
  float outputClamp;
  float integralClamp;
  float derivFilterAlpha;
  float cornerMinSpeedFactor;
  float severityFilterAlpha;
  float edgeRampStart;
  float edgeRampStep;
};

class LinePidController {
 public:
  explicit LinePidController(const PidParams& params);

  void reset();

  // Computes filtered, clamped PID steering correction for a given error and dt (seconds).
  // Guards against zero, negative, or huge stale dt values (e.g., after a pause/halt).
  float update(float error, float dtSeconds);

  // Smooths |rawError| into a 0..1 turn severity signal used for cornering slowdown.
  float updateTurnSeverity(float rawError);

  // Scales baseSpeed down proportionally during sharp turns.
  float computeAdaptiveBaseSpeed(float baseSpeed, float rawError);

  // Ramps a full ±1.0 outer-sensor-only reading smoothly over consecutive frames
  // so brief edge noise doesn't cause aggressive swerving.
  float shapeEdgeCorrection(float rawError);

  int   edgeHoldCount() const { return edgeHoldCount_; }
  float turnSeverity() const  { return turnSeverity_; }

 private:
  PidParams params_;
  float     integral_           = 0.0f;
  float     lastError_          = 0.0f;
  float     filteredDerivative_ = 0.0f;
  float     turnSeverity_       = 0.0f;
  int       edgeHoldCount_      = 0;
  bool      hasLastError_       = false;
};
