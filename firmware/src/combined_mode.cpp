#include "combined_mode.h"

#include <Arduino.h>
#include "config.h"

CombinedMode::CombinedMode(MotorDriver& motors,
                           LineFollowerMode& lineFollower,
                           ObstacleAvoiderMode& avoider,
                           UltrasonicSensor& sonar)
    : motors_(motors),
      lineFollower_(lineFollower),
      avoider_(avoider),
      sonar_(sonar) {}

void CombinedMode::begin() {
  sonar_.warmup(3);
  for (int i = 0; i < 3; ++i) {
    sonarWindow_[i] = Config::ULTRASONIC_MAX_RANGE_CM;
  }
  windowIdx_       = 0;
  obstacleHits_    = 0;
  obstaclePaused_  = false;
  lastSonarPollMs_ = millis();

  Serial.printf("[BOOT] Combined mode ready (poll=%lums, stop<=%.1fcm, clear>%.1fcm, avoid=%s)\n",
                Config::COMBINED_SONAR_POLL_MS,
                Config::OBSTACLE_DISTANCE_CM,
                Config::OBSTACLE_CLEAR_DISTANCE_CM,
                Config::COMBINED_AVOID_ON_BLOCK ? "TANK_TURN" : "STOP_AND_WAIT");
  lineFollower_.begin();
}

float CombinedMode::updateSonarMedian() {
  sonarWindow_[windowIdx_] = sonar_.readOnceCm();
  windowIdx_ = (windowIdx_ + 1) % 3;
  return UltrasonicMath::medianOf3(sonarWindow_[0], sonarWindow_[1], sonarWindow_[2]);
}

void CombinedMode::step() {
  const unsigned long now = millis();

  if (now - lastSonarPollMs_ >= Config::COMBINED_SONAR_POLL_MS) {
    lastSonarPollMs_ = now;
    const float dist = updateSonarMedian();

    if (!obstaclePaused_) {
      if (dist <= Config::OBSTACLE_DISTANCE_CM) {
        obstacleHits_++;
        if (obstacleHits_ >= Config::COMBINED_OBSTACLE_HITS) {
          obstacleHits_ = 0;
          motors_.emergencyStop();
          Serial.printf("[SAFETY] Obstacle confirmed at %.1f cm\n", dist);

          if (Config::COMBINED_AVOID_ON_BLOCK) {
            const bool escaped = avoider_.scanAndAvoid();
            if (escaped) {
              lineFollower_.resumeFromPause();
            } else {
              obstaclePaused_ = true;
            }
          } else {
            obstaclePaused_ = true;
          }
        }
      } else {
        obstacleHits_ = 0;
      }
    } else {
      motors_.emergencyStop();
      Serial.printf("[SAFETY] Waiting for obstacle to clear: %.1f cm\n", dist);
      if (dist > Config::OBSTACLE_CLEAR_DISTANCE_CM) {
        Serial.println("[SAFETY] Path clear — resuming PID line follower");
        obstaclePaused_ = false;
        lineFollower_.resumeFromPause();
      }
    }
  }

  if (!obstaclePaused_) {
    lineFollower_.step();
  }
}
