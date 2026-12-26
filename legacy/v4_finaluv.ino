// ========================================================================
// ESP32 OBSTACLE-AVOIDING CAR — ULTRASONIC ONLY, NO SERVO
//
// Behavior requested:
//   1. Robot drives forward while path ahead is clear.
//   2. When an obstacle is detected in front, the robot ROTATES IN PLACE
//      (tank turn — one wheel forward, other backward) so it scans
//      without driving in an arc/circle. Priority: RIGHT -> CENTER -> LEFT.
//         a) Rotate RIGHT 90° -> check distance.
//            - If clear -> drive forward (now facing "right").
//         b) Else rotate back to CENTER (left 90°) -> check distance.
//            - If clear -> drive forward (facing original direction).
//         c) Else rotate LEFT 90° from center -> check distance.
//            - If clear -> drive forward (facing "left").
//         d) OPTIONAL (ENABLE_270_RECOVERY_CHECK): if right, center AND
//            left are all blocked, rotate 270° the OTHER way (back through
//            right) to point directly BEHIND the robot -> check distance.
//            - If clear -> drive forward (facing "behind").
//            - Else -> rotate back to original center orientation and stop.
//
// No Servo/NewPing library needed — the ultrasonic sensor is bolted
// on facing forward, and the whole chassis turns instead of a servo head.
//
// Motor driver + ultrasonic pins are reused as-is from the ESP32
// line-follower firmware (L298N wiring), just without the servo pin.
// ========================================================================

#include <Arduino.h>

// ---- L298N H-Bridge Driver Pins (reused from ESP32 line-follower code) ----
// Left motor
static const int L_EN  = 13;   // ENA (PWM speed)
static const int L_IN1 = 12;
static const int L_IN2 = 14;

// Right motor
static const int R_EN  = 27;   // ENB (PWM speed)
static const int R_IN1 = 26;
static const int R_IN2 = 25;

// ---- Ultrasonic Sensor Pins (reused from ESP32 line-follower code) ----
static const int TRIG_PIN = 33;
static const int ECHO_PIN = 32;

// ---- Speed / Timing Tuning ----
static const int   MAX_SPEED_PWM       = 150;   // 0-255 PWM value for cruising
static const int   TURN_SPEED_PWM      = 130;   // 0-255 PWM value for in-place turns
static const float OBSTACLE_DISTANCE_CM = 20.0f; // Reduced from 30 cm — robot reacts closer to the obstacle

// How long to spin in place for a 90° turn.
// *** THIS MUST BE CALIBRATED ON YOUR ROBOT *** (depends on wheel base, speed, floor friction).
static const unsigned long TURN_90_TIME_MS  = 450;
static const unsigned long TURN_180_TIME_MS = TURN_90_TIME_MS * 2; // Used to return from the "behind" check
static const unsigned long TURN_270_TIME_MS = TURN_90_TIME_MS * 3; // Used for the optional 270° recovery check

// OPTIONAL: if right, center AND left are all blocked, spin 270° the other
// way (back through right) to point directly behind the robot and check
// that direction before giving up. Set to false to disable and just stop
// at the dead end after the 3 normal checks.
static const bool ENABLE_270_RECOVERY_CHECK = true;

// Small settle delay after stopping, before taking a fresh reading.
static const unsigned long SETTLE_DELAY_MS = 250;

// ---- Actuation helpers -------------------------------------------------

void setMotorSpeed(int enPin, int pwmValue) {
  analogWrite(enPin, constrain(pwmValue, 0, 255));
}

void moveStop() {
  digitalWrite(L_IN1, LOW);
  digitalWrite(L_IN2, LOW);
  digitalWrite(R_IN1, LOW);
  digitalWrite(R_IN2, LOW);
}

void moveForward() {
  setMotorSpeed(L_EN, MAX_SPEED_PWM);
  setMotorSpeed(R_EN, MAX_SPEED_PWM);
  digitalWrite(L_IN1, HIGH);
  digitalWrite(L_IN2, LOW);
  digitalWrite(R_IN1, HIGH);
  digitalWrite(R_IN2, LOW);
}

void moveBackward() {
  setMotorSpeed(L_EN, MAX_SPEED_PWM);
  setMotorSpeed(R_EN, MAX_SPEED_PWM);
  digitalWrite(L_IN1, LOW);
  digitalWrite(L_IN2, HIGH);
  digitalWrite(R_IN1, LOW);
  digitalWrite(R_IN2, HIGH);
}

// Rotate the whole chassis LEFT in place: left wheel backward, right wheel forward.
// This keeps the car turning on its own axis instead of arcing forward (no circle).
void rotateLeftInPlace(unsigned long durationMs) {
  setMotorSpeed(L_EN, TURN_SPEED_PWM);
  setMotorSpeed(R_EN, TURN_SPEED_PWM);
  digitalWrite(L_IN1, LOW);
  digitalWrite(L_IN2, HIGH);
  digitalWrite(R_IN1, HIGH);
  digitalWrite(R_IN2, LOW);
  delay(durationMs);
  moveStop();
}

// Rotate the whole chassis RIGHT in place: right wheel backward, left wheel forward.
void rotateRightInPlace(unsigned long durationMs) {
  setMotorSpeed(L_EN, TURN_SPEED_PWM);
  setMotorSpeed(R_EN, TURN_SPEED_PWM);
  digitalWrite(L_IN1, HIGH);
  digitalWrite(L_IN2, LOW);
  digitalWrite(R_IN1, LOW);
  digitalWrite(R_IN2, HIGH);
  delay(durationMs);
  moveStop();
}

// ---- Ultrasonic sensor --------------------------------------------------

// Returns distance in cm. Returns a large value (200) if no echo (clear path).
float readPing() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 30000UL); // 30ms timeout (~5m range)
  if (duration == 0) return 200.0f;                  // No echo = treat as clear
  float cm = (duration * 0.0343f) / 2.0f;
  return cm;
}

// Take a couple of readings and average, for a bit of noise rejection.
float readPingAveraged() {
  float a = readPing();
  delay(30);
  float b = readPing();
  return (a + b) / 2.0f;
}

// ---- Main scan-and-decide routine ---------------------------------------
// Runs once an obstacle is detected in front. Scans Right -> Center -> Left
// by physically rotating in place, and drives forward as soon as a clear
// direction is found. All turns are made from a stationary position so the
// robot pivots on the spot rather than sweeping through a circle.
void scanAndAvoid() {
  moveStop();
  delay(SETTLE_DELAY_MS);

  // ---- 1) Check RIGHT ----
  rotateRightInPlace(TURN_90_TIME_MS);
  delay(SETTLE_DELAY_MS);
  float distRight = readPingAveraged();

  if (distRight > OBSTACLE_DISTANCE_CM) {
    moveForward();
    return; // Now driving forward in the "right" direction
  }

  // ---- 2) Right blocked -> rotate back to CENTER ----
  rotateLeftInPlace(TURN_90_TIME_MS); // undo the right turn
  delay(SETTLE_DELAY_MS);
  float distCenter = readPingAveraged();

  if (distCenter > OBSTACLE_DISTANCE_CM) {
    moveForward();
    return; // Driving forward in the original (center) direction
  }

  // ---- 3) Center blocked -> rotate LEFT 90° from center ----
  rotateLeftInPlace(TURN_90_TIME_MS);
  delay(SETTLE_DELAY_MS);
  float distLeft = readPingAveraged();

  if (distLeft > OBSTACLE_DISTANCE_CM) {
    moveForward();
    return; // Driving forward in the "left" direction
  }

  // ---- 4) OPTIONAL: right, center AND left all blocked ----
  // We are currently facing "left" (+90° from the original front). Rotating
  // the OPPOSITE way (right) by 270° swings all the way around through
  // front/right and ends up pointing directly BEHIND the robot
  // (+90 - 270 = -180, i.e. the rear direction) — a genuine last-resort check.
  if (ENABLE_270_RECOVERY_CHECK) {
    rotateRightInPlace(TURN_270_TIME_MS);
    delay(SETTLE_DELAY_MS);
    float distBehind = readPingAveraged();

    if (distBehind > OBSTACLE_DISTANCE_CM) {
      moveForward();
      return; // Driving forward in the "behind" direction
    }

    // Still blocked -> rotate back to original center orientation and stop.
    // Current position is "behind" (180° from center), so a 180° turn
    // either way brings us back to facing the original front.
    rotateLeftInPlace(TURN_180_TIME_MS);
    moveStop();
    return;
  }

  // ---- 5) Dead end (recovery check disabled): return to center and stop.
  rotateRightInPlace(TURN_90_TIME_MS);
  moveStop();
}

// ---- Arduino entry points -----------------------------------------------

void setup() {
  pinMode(L_EN, OUTPUT);
  pinMode(L_IN1, OUTPUT);
  pinMode(L_IN2, OUTPUT);
  pinMode(R_EN, OUTPUT);
  pinMode(R_IN1, OUTPUT);
  pinMode(R_IN2, OUTPUT);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  moveStop();

  Serial.begin(115200);
  delay(500);
  Serial.println("[BOOT] ESP32 Ultrasonic-Only Obstacle Avoider (in-place scan) starting...");

  // Take a few warm-up readings, same idea as the original code.
  readPing(); delay(100);
  readPing(); delay(100);
  readPing(); delay(100);
}

void loop() {
  float distance = readPingAveraged();

  Serial.printf("[SONAR] Front distance: %.1f cm\n", distance);

  if (distance <= OBSTACLE_DISTANCE_CM) {
    scanAndAvoid();
  } else {
    moveForward();
  }

  delay(50); // Small loop delay, mirrors original code's pacing
}
