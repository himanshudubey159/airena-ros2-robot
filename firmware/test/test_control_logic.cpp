#include <cassert>
#include <cmath>
#include <cstdio>

#include "config.h"
#include "ir_array.h"
#include "motor_driver.h"
#include "pid_controller.h"
#include "ultrasonic_sensor.h"

namespace {
bool approxEqual(float a, float b, float eps = 1e-4f) {
  return std::fabs(a - b) <= eps;
}

void testIrDecoder() {
  // Error mapping
  assert(approxEqual(IrDecoder::computeLineError(0b001), -1.0f));
  assert(approxEqual(IrDecoder::computeLineError(0b011), -0.5f));
  assert(approxEqual(IrDecoder::computeLineError(0b010),  0.0f));
  assert(approxEqual(IrDecoder::computeLineError(0b110),  0.5f));
  assert(approxEqual(IrDecoder::computeLineError(0b100),  1.0f));
  assert(approxEqual(IrDecoder::computeLineError(0b111),  0.0f));
  assert(approxEqual(IrDecoder::computeLineError(0b101),  0.0f));
  assert(approxEqual(IrDecoder::computeLineError(0b000),  0.0f));

  // Junction classification (left-hand priority from v4_finalir)
  assert(IrDecoder::classifyJunction(0b011) == JunctionDir::Left);
  assert(IrDecoder::classifyJunction(0b111) == JunctionDir::Left);
  assert(IrDecoder::classifyJunction(0b101) == JunctionDir::Left);
  assert(IrDecoder::classifyJunction(0b110) == JunctionDir::Right);
  assert(IrDecoder::classifyJunction(0b010) == JunctionDir::None);
  assert(IrDecoder::classifyJunction(0b001) == JunctionDir::None);
  assert(IrDecoder::classifyJunction(0b100) == JunctionDir::None);
  assert(IrDecoder::classifyJunction(0b000) == JunctionDir::None);

  assert(IrDecoder::isCenteredOnly(0b010));
  assert(!IrDecoder::isCenteredOnly(0b011));
  assert(IrDecoder::isLineLost(0b000));
  assert(!IrDecoder::isLineLost(0b001));

  std::puts("[PASS] IR decoder (line errors, junction priority, lost/center flags)");
}

void testPidController() {
  const PidParams params = {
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
  LinePidController pid(params);

  // Zero error gives zero output
  assert(approxEqual(pid.update(0.0f, 0.02f), 0.0f));

  // Output clamp prevents excessive swerve even on huge error
  assert(approxEqual(pid.update(5.0f, 0.02f), Config::PID_OUTPUT_CLAMP));
  assert(approxEqual(pid.update(-5.0f, 0.02f), -Config::PID_OUTPUT_CLAMP));

  // Stale/zero dt does not explode or produce NaN
  pid.reset();
  const float staleOut = pid.update(0.5f, 10.0f);
  assert(!std::isnan(staleOut) && std::isfinite(staleOut));
  assert(approxEqual(staleOut, Config::PID_KP * 0.5f));

  const float zeroDtOut = pid.update(0.5f, 0.0f);
  assert(!std::isnan(zeroDtOut) && std::isfinite(zeroDtOut));

  // First derivative frame has no kick after reset()
  pid.reset();
  const float firstOut = pid.update(0.5f, 0.02f);
  assert(approxEqual(firstOut, Config::PID_KP * 0.5f));

  // Edge-correction ramp grows smoothly across consecutive ±1.0 frames
  pid.reset();
  assert(approxEqual(pid.shapeEdgeCorrection(1.0f), 0.30f));
  assert(approxEqual(pid.shapeEdgeCorrection(1.0f), 0.45f));
  assert(approxEqual(pid.shapeEdgeCorrection(1.0f), 0.60f));
  // Resets on non-edge reading
  assert(approxEqual(pid.shapeEdgeCorrection(0.5f), 0.50f));
  assert(pid.edgeHoldCount() == 0);
  // Symmetric negative ramp
  assert(approxEqual(pid.shapeEdgeCorrection(-1.0f), -0.30f));
  assert(approxEqual(pid.shapeEdgeCorrection(-1.0f), -0.45f));

  // Cornering speed adaptation reduces speed progressively on sharp turns
  pid.reset();
  const float s0 = pid.computeAdaptiveBaseSpeed(Config::BASE_SPEED, 0.0f);
  const float s1 = pid.computeAdaptiveBaseSpeed(Config::BASE_SPEED, 1.0f);
  const float s2 = pid.computeAdaptiveBaseSpeed(Config::BASE_SPEED, 1.0f);
  assert(approxEqual(s0, Config::BASE_SPEED));
  assert(s1 < s0 && s2 < s1);
  assert(s2 >= Config::BASE_SPEED * Config::CORNER_MIN_SPEED_FACTOR - 1e-4f);

  std::puts("[PASS] PID controller (clamping, stale-dt guard, edge ramp, corner slowdown)");
}

void testUltrasonicMath() {
  // Timeout (0 us) returns max range (treat as clear path)
  assert(approxEqual(UltrasonicMath::durationToCm(0UL, 200.0f), 200.0f));
  // ~1166 us round-trip is ~20 cm
  assert(approxEqual(UltrasonicMath::durationToCm(1166UL, 200.0f), 20.0f, 0.1f));
  // Exceeding max range caps cleanly
  assert(approxEqual(UltrasonicMath::durationToCm(25000UL, 200.0f), 200.0f));

  // Median-of-3 rejects single low/high spike outliers
  assert(approxEqual(UltrasonicMath::medianOf3(5.0f, 42.0f, 44.0f), 42.0f));
  assert(approxEqual(UltrasonicMath::medianOf3(200.0f, 18.0f, 19.0f), 19.0f));
  assert(approxEqual(UltrasonicMath::medianOf3(30.0f, 10.0f, 20.0f), 20.0f));
  assert(approxEqual(UltrasonicMath::medianOf3(15.0f, 15.0f, 15.0f), 15.0f));

  std::puts("[PASS] Ultrasonic math (timeout cap, cm conversion, median-of-3 spike rejection)");
}

void testMotorDriverRamping() {
  MotorDriver motors(13, 12, 14, 27, 26, 25, 0.06f);
  motors.begin();
  assert(approxEqual(motors.lastLeftCmd(), 0.0f));
  assert(approxEqual(motors.lastRightCmd(), 0.0f));

  // Slew-rate ramping limits single-step delta to 0.06
  motors.setNormalized(0.50f, -0.50f);
  assert(approxEqual(motors.lastLeftCmd(), 0.06f));
  assert(approxEqual(motors.lastRightCmd(), -0.06f));

  motors.setNormalized(0.50f, -0.50f);
  assert(approxEqual(motors.lastLeftCmd(), 0.12f));
  assert(approxEqual(motors.lastRightCmd(), -0.12f));

  // Emergency stop bypasses ramping immediately
  motors.emergencyStop();
  assert(approxEqual(motors.lastLeftCmd(), 0.0f));
  assert(approxEqual(motors.lastRightCmd(), 0.0f));

  std::puts("[PASS] Motor driver (per-channel slew-rate ramp & instant emergencyStop)");
}
}  // namespace

int main() {
  testIrDecoder();
  testPidController();
  testUltrasonicMath();
  testMotorDriverRamping();
  std::puts("ALL 4 CONTROL-LOGIC TEST SUITES PASSED.");
  return 0;
}
