#pragma once

#include <stdint.h>

// ============================================================================
// HC-SR04 Ultrasonic Distance Sensor Driver
//
// Reliability upgrade over legacy readPingAveraged() (2-sample mean):
//   - Uses median-of-3 filtering so a single wild acoustic spike or timeout
//     does NOT trigger false obstacle stops or missed walls.
//   - Pure conversion/filter functions are host-testable.
// ============================================================================

namespace UltrasonicMath {

// Converts pulse echo duration (microseconds) to cm. Returns maxRangeCm on timeout (0).
inline float durationToCm(unsigned long durationUs, float maxRangeCm = 200.0f) {
  if (durationUs == 0UL) {
    return maxRangeCm;
  }
  const float cm = (static_cast<float>(durationUs) * 0.0343f) * 0.5f;
  return (cm > maxRangeCm) ? maxRangeCm : cm;
}

// Branchless-style median of 3 values — rejects single outlier spikes cleanly.
inline float medianOf3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

}  // namespace UltrasonicMath

class UltrasonicSensor {
 public:
  UltrasonicSensor(int trigPin,
                   int echoPin,
                   unsigned long timeoutUs = 30000UL,
                   float maxRangeCm = 200.0f,
                   unsigned long sampleGapMs = 25UL);

  void begin();
  void warmup(int pings = 3);

  float readOnceCm() const;
  float readMedianCm() const;

 private:
  int           trigPin_;
  int           echoPin_;
  unsigned long timeoutUs_;
  float         maxRangeCm_;
  unsigned long sampleGapMs_;
};
