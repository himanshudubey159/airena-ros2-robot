#pragma once

#include "motor_driver.h"
#include "ultrasonic_sensor.h"

// ============================================================================
// Ultrasonic-Only Obstacle Avoider Mode (restructured from v4_finaluv)
//
// No servo required: the entire chassis pivots in place (tank turn) to scan:
//   - Default (v4_finaluv): RIGHT -> CENTER -> LEFT -> optional 270° REAR
//   - Legacy  (v3_uv):      LEFT  -> CENTER -> RIGHT -> optional 270° REAR
// Uses median-of-3 ultrasonic filtering to reject spurious echo spikes.
// ============================================================================

class ObstacleAvoiderMode {
 public:
  ObstacleAvoiderMode(MotorDriver& motors, UltrasonicSensor& sonar);

  void begin();
  void step();

  // Runs the blocking in-place scan & turn sequence.
  // Returns true if a clear escape direction was found, false at a dead end.
  bool scanAndAvoid();

 private:
  void turnFirstSide(unsigned long durationMs);
  void turnOppositeSide(unsigned long durationMs);

  MotorDriver&      motors_;
  UltrasonicSensor& sonar_;
  bool              haltedAtDeadEnd_ = false;
};
