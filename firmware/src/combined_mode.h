#pragma once

#include "line_follower_mode.h"
#include "motor_driver.h"
#include "obstacle_avoider_mode.h"
#include "ultrasonic_sensor.h"

// ============================================================================
// Combined Mode — PID Line Following + Non-Blocking Ultrasonic Safety Guard
//
// Polls the HC-SR04 on a periodic timer using a rolling 3-sample median buffer
// so normal line following stays fast and responsive.
//   - If an obstacle persists for COMBINED_OBSTACLE_HITS polls within
//     OBSTACLE_DISTANCE_CM:
//       * COMBINED_AVOID_ON_BLOCK = false -> immediate stop & wait until clear
//       * COMBINED_AVOID_ON_BLOCK = true  -> trigger in-place tank-turn avoid
// ============================================================================

class CombinedMode {
 public:
  CombinedMode(MotorDriver& motors,
               LineFollowerMode& lineFollower,
               ObstacleAvoiderMode& avoider,
               UltrasonicSensor& sonar);

  void begin();
  void step();

 private:
  float updateSonarMedian();

  MotorDriver&         motors_;
  LineFollowerMode&    lineFollower_;
  ObstacleAvoiderMode& avoider_;
  UltrasonicSensor&    sonar_;

  unsigned long lastSonarPollMs_ = 0;
  float         sonarWindow_[3]  = {200.0f, 200.0f, 200.0f};
  int           windowIdx_       = 0;
  int           obstacleHits_    = 0;
  bool          obstaclePaused_  = false;
};
