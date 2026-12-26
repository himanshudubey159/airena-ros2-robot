#include <Arduino.h>

// ESP32Servo required (classic Arduino Servo lib is not ESP32-PWM compatible)
#include <ESP32Servo.h>

// ========================================================================
// AIRena 2026 — LINE-FOLLOWER-ONLY build.
// Maze solving, obstacle detection, scanning, and backtracking are removed.
// This is a pure PID line-following robot: standalone, no ROS / micro-ROS / Wi-Fi.
// ========================================================================

// ---- IR Line Sensor Array ----
static const int IR_LEFT   = 35;   // D35
static const int IR_CENTER = 34;   // D34
static const int IR_RIGHT  = 36;   // VP
#define LINE_ACTIVE_STATE HIGH

// ---- L298N H-Bridge Driver Pins ----
// Left motor
static const int L_EN  = 13;   // ENA
static const int L_IN1 = 12;
static const int L_IN2 = 14;

// Right motor
static const int R_EN  = 27;   // ENB
static const int R_IN1 = 26;
static const int R_IN2 = 25;

// ---- Servo ----
// Kept fixed at center - no scanning in this build, but hardware is still initialized
// so the same wiring works if maze mode is re-enabled later.
static const int SERVO_PIN = 2;

// PID for line following (configurable) — UNCHANGED
float KP = 0.35f;
float KI = 0.0f;
float KD = 0.05f;
static const float BASE_SPEED = 0.35f;

// ---- Motion control tuning (smoothing / precision) — UNCHANGED ----
// Clamp on the PID steering correction so a single bad reading can't throw a hard swerve.
static const float PID_OUTPUT_CLAMP    = 0.22f;
// Clamp on the accumulated integral term to prevent windup-driven overshoot.
static const float PID_INTEGRAL_CLAMP  = 0.5f;
// Low-pass filter coefficient on the derivative term (0..1, lower = smoother/less reactive).
static const float DERIV_FILTER_ALPHA  = 0.2f;
// Max change in motor command per drive_side() call - gives smooth accel/decel instead of instant PWM jumps.
static const float MOTOR_RAMP_STEP     = 0.06f;

// ---- Cornering speed adaptation (momentum compensation) — UNCHANGED ----
// The sharper the line error (i.e. the closer to a hard turn), the more the base speed
// is pulled down - so straight sections stay at full BASE_SPEED but corners get slower
// dynamically. This does not touch the PID gains or the error/correction math at all.
// This is what makes the robot "anticipate" turns and slow down before/during large
// steering corrections, so momentum doesn't carry it past the line.
// Fraction of BASE_SPEED used at maximum turn severity (a sharp 90-degree-style corner).
static const float CORNER_MIN_SPEED_FACTOR = 0.55f;
// Smooths the severity signal so speed ramps down/up gradually instead of snapping,
// which avoids introducing new jerk or oscillation around corners, and gives a smooth
// return to full speed once the robot is centered again.
static const float SEVERITY_FILTER_ALPHA   = 0.25f;

// ---- Gentle edge-detection ramp — UNCHANGED ----
// When only ONE outer sensor sees the line (a full ±1.0 error from computeLineError -
// i.e. the line has moved all the way to one edge, often the first sign of a corner),
// don't feed that full magnitude to the PID right away. Start with a small correction and
// let it grow only if the same edge-only reading keeps happening across consecutive loops -
// i.e. let the turn "develop" before committing to a bigger correction. Center+edge (±0.5)
// and center-only (0) readings are already gentle by construction and are left untouched.
static const float EDGE_CORRECTION_RAMP_START = 0.30f; // first-frame correction magnitude (of 1.0 max)
static const float EDGE_CORRECTION_RAMP_STEP  = 0.15f; // growth per consecutive edge-only reading

// ---- Line-lost recovery ----
// How long (in milliseconds) to keep searching for the line before giving up and halting.
// Time-based rather than a loop-iteration count, so recovery duration stays consistent
// regardless of how fast loop() happens to be running. Tune within ~500-1000ms.
static const unsigned long LINE_LOST_TIMEOUT_MS = 3000;
// Once the line is seen again, require this many consecutive good readings before fully
// trusting it again (kept from the original line-reacquire behavior).
static const int LINE_REACQUIRE_THRESHOLD = 3;
// Gentle creep/steer speed used only while searching for a lost line (never reverses).
static const float RECOVERY_SPEED = BASE_SPEED * 0.6f;
// ========================================================================

Servo scan_servo;

// ---- Line-follower-only state machine ----
enum RobotState { RS_LINE_FOLLOW, RS_HALT };
RobotState currentState = RS_LINE_FOLLOW;

// Line-lost tracking is now time-based: lineIsLost flags whether we're mid-search, and
// lineLostStartMs records when the search began so we can measure elapsed time against
// LINE_LOST_TIMEOUT_MS.
bool lineIsLost = false;
unsigned long lineLostStartMs = 0;
int lineReacquireCount = 0;

// Sign of the last known line error (-1 = line was left, +1 = line was right, 0 = unknown/center).
// Used only to bias the search direction while the line is lost.
float lastLineDirection = 0;

float pidIntegral = 0, pidLastError = 0;
unsigned long pidLastTimeMs = 0;
float pidFilteredDerivative = 0;

// Smoothed 0..1 measure of how sharp the current turn is (0 = straight, 1 = hardest turn).
// Independent of the PID controller - only used to scale the commanded base speed.
float turnSeverity = 0;

// Consecutive loop iterations the line has been seen on only ONE outer sensor.
// Drives the edge-correction ramp; resets whenever the pattern changes.
int edgeHoldCount = 0;

// ---- Forward declarations ----
void stopRobot();
void moveForward(float speed);
void turnLeftMotors(float speed);
void turnRightMotors(float speed);
uint8_t readIR();
float computeLineError(uint8_t bits);
void resetPID();
float pidUpdate(float error);
float updateTurnSeverity(float error);
float shapeEdgeCorrection(float rawError);
void applyLineFollowDrive(float corr, float baseSpeed);
void changeState(RobotState s);
void runLineFollower();

// ---- Actuation Mixers — UNCHANGED ----
// Ramps toward the requested command instead of jumping straight to it, so every caller
// (forward, turns, stops) gets smooth acceleration/deceleration for free. This is also
// what makes recovery search speed-up/slow-down and the halt-to-resume transition smooth,
// with no separate ramping logic needed anywhere else.
void drive_side(int en, int in1, int in2, float cmd) {
  cmd = constrain(cmd, -1.0f, 1.0f);

  static float lastLeftCmd = 0.0f, lastRightCmd = 0.0f;
  float *lastCmd = (en == L_EN) ? &lastLeftCmd : &lastRightCmd;

  float delta = cmd - *lastCmd;
  if (delta > MOTOR_RAMP_STEP) delta = MOTOR_RAMP_STEP;
  else if (delta < -MOTOR_RAMP_STEP) delta = -MOTOR_RAMP_STEP;

  float out = *lastCmd + delta;
  *lastCmd = out;

  digitalWrite(in1, out >= 0);
  digitalWrite(in2, out < 0);
  analogWrite(en, (int)(fabs(out) * 255));
}

void stopRobot() {
  drive_side(L_EN, L_IN1, L_IN2, 0);
  drive_side(R_EN, R_IN1, R_IN2, 0);
}
void moveForward(float speed) {
  drive_side(L_EN, L_IN1, L_IN2, speed);
  drive_side(R_EN, R_IN1, R_IN2, speed);
}
// Positive/clockwise pivot: left wheel forward, right wheel backward
void turnRightMotors(float speed) {
  drive_side(L_EN, L_IN1, L_IN2, speed);
  drive_side(R_EN, R_IN1, R_IN2, -speed);
}
void turnLeftMotors(float speed) {
  drive_side(L_EN, L_IN1, L_IN2, -speed);
  drive_side(R_EN, R_IN1, R_IN2, speed);
}

// ---- IR Line Sensor Array: bit0=left, bit1=center, bit2=right — UNCHANGED ----
uint8_t readIR() {
  uint8_t bits = 0;
  if (digitalRead(IR_LEFT)   == LINE_ACTIVE_STATE) bits |= 0b001;
  if (digitalRead(IR_CENTER) == LINE_ACTIVE_STATE) bits |= 0b010;
  if (digitalRead(IR_RIGHT)  == LINE_ACTIVE_STATE) bits |= 0b100;
  return bits;
}

float computeLineError(uint8_t bits) {
  bool l = bits & 0b001, c = bits & 0b010, r = bits & 0b100;
  if (l && c && !r)  return -0.5f; // drifted right, correct left
  if (l && !c && !r) return -1.0f;
  if (!l && c && r)  return  0.5f; // drifted left, correct right
  if (!l && !c && r) return  1.0f;
  if (!l && c && !r) return  0.0f;
  return 0.0f; // ambiguous (e.g. l&&r&&!c gap, or all three at a junction) -> hold straight
}

void resetPID() { pidIntegral = 0; pidLastError = 0; pidLastTimeMs = 0; pidFilteredDerivative = 0; turnSeverity = 0; edgeHoldCount = 0; }

// ---- PID controller — UNCHANGED ----
float pidUpdate(float error) {
  unsigned long now = millis();
  float dt = (pidLastTimeMs == 0) ? 0.02f : (now - pidLastTimeMs) / 1000.0f;
  if (dt <= 0) dt = 0.001f;

  pidIntegral += error * dt;
  pidIntegral = constrain(pidIntegral, -PID_INTEGRAL_CLAMP, PID_INTEGRAL_CLAMP);

  float derivative = (error - pidLastError) / dt;
  // Low-pass filter the derivative so a single noisy/edge reading can't produce a sharp kick.
  pidFilteredDerivative = DERIV_FILTER_ALPHA * derivative + (1.0f - DERIV_FILTER_ALPHA) * pidFilteredDerivative;

  float output = KP * error + KI * pidIntegral + KD * pidFilteredDerivative;
  // Cap the correction so steering stays "locked" onto the line instead of swerving hard.
  output = constrain(output, -PID_OUTPUT_CLAMP, PID_OUTPUT_CLAMP);

  pidLastError = error;
  pidLastTimeMs = now;
  return output;
}

// Tracks how sharp the current turn is, purely from the magnitude of the line error.
// Filtered so the resulting speed change is a smooth ramp, not a step - this is what
// makes the robot slow down "before and during" a corner and ease back afterward,
// without adding any new logic to the PID controller itself.
float updateTurnSeverity(float error) {
  float instant = fabs(error); // 0 (centered) .. 1 (line only on one edge sensor)
  turnSeverity = SEVERITY_FILTER_ALPHA * instant + (1.0f - SEVERITY_FILTER_ALPHA) * turnSeverity;
  return turnSeverity;
}

// Softens a full ±1.0 edge-only reading into a small correction that only grows toward
// the full magnitude if the same edge-only reading keeps recurring - giving the line time
// to "develop" before the robot commits to a sharp correction. Any other error value
// (±0.5 center+edge, 0 center-only/ambiguous) is returned unchanged.
float shapeEdgeCorrection(float rawError) {
  bool edgeOnly = (fabs(rawError) >= 0.99f);

  if (!edgeOnly) {
    edgeHoldCount = 0;
    return rawError;
  }

  edgeHoldCount++;
  float magnitude = EDGE_CORRECTION_RAMP_START + EDGE_CORRECTION_RAMP_STEP * (edgeHoldCount - 1);
  magnitude = constrain(magnitude, EDGE_CORRECTION_RAMP_START, 1.0f);
  return (rawError > 0) ? magnitude : -magnitude;
}

void applyLineFollowDrive(float corr, float baseSpeed) {
  float l = baseSpeed + corr;
  float r = baseSpeed - corr;
  drive_side(L_EN, L_IN1, L_IN2, l);
  drive_side(R_EN, R_IN1, R_IN2, r);
}

void changeState(RobotState s) {
  currentState = s;
  switch (s) {
    case RS_LINE_FOLLOW: Serial.println("[STATE] LINE_FOLLOW"); break;
    case RS_HALT:         Serial.println("[STATE] HALT (line lost timeout)"); break;
  }
}

// ---- Line-follower-only top-level loop ----
void runLineFollower() {
  switch (currentState) {

    case RS_LINE_FOLLOW: {
      uint8_t bits = readIR();
      Serial.printf("[LINE] L:%d C:%d R:%d\n", (bits & 0b001) != 0, (bits & 0b010) != 0, (bits & 0b100) != 0);

      if (bits == 0) {
        // Line lost - run the recovery search rather than jump straight to a stop or
        // ever reversing. Timing starts the moment the line disappears.
        if (!lineIsLost) {
          lineIsLost = true;
          lineLostStartMs = millis();
        }
        lineReacquireCount = 0;
        edgeHoldCount = 0;

        if (millis() - lineLostStartMs >= LINE_LOST_TIMEOUT_MS) {
          lineIsLost = false;
          stopRobot();
          Serial.println("[LINE] Line lost timeout reached, halting");
          changeState(RS_HALT);
          break;
        }

        // Gentle search: steer slowly toward the side the line was last seen on, or creep
        // forward slowly if we don't have a known direction yet. drive_side's ramping
        // keeps this transition (and the eventual return to line-follow speed) smooth.
        if (lastLineDirection > 0)      turnRightMotors(RECOVERY_SPEED);
        else if (lastLineDirection < 0) turnLeftMotors(RECOVERY_SPEED);
        else                             moveForward(RECOVERY_SPEED);
        break;
      }

      // Line is visible again - clear the lost-search state immediately so PID line
      // following resumes on this same loop iteration.
      lineIsLost = false;

      // Junctions (all three sensors active) and every other pattern are handled by the
      // same PID correction - no special-casing, the robot just drives straight through.
      float error = computeLineError(bits);
      if (error != 0.0f) lastLineDirection = error;

      // Corner speed adaptation uses the true raw error, so the robot still slows down
      // as soon as the line genuinely reaches an edge sensor (momentum compensation),
      // and ramps smoothly back to BASE_SPEED once centered again (unchanged from before).
      float severity = updateTurnSeverity(error);
      float speedFactor = 1.0f - (1.0f - CORNER_MIN_SPEED_FACTOR) * severity;
      float dynamicBaseSpeed = BASE_SPEED * speedFactor;

      // Steering, however, uses the ramped/gentled version: a single-outer-sensor reading
      // starts as a small correction and only grows into a full one if it keeps recurring.
      float shapedError = shapeEdgeCorrection(error);
      float corr = pidUpdate(shapedError);

      applyLineFollowDrive(corr, dynamicBaseSpeed);
      break;
    }

    case RS_HALT: {
      stopRobot();
      uint8_t bits = readIR();
      if (bits != 0) {
        lineReacquireCount++;
        if (lineReacquireCount >= LINE_REACQUIRE_THRESHOLD) {
          lineReacquireCount = 0;
          Serial.println("[LINE] Line detected while halted, resuming line following");
          resetPID();
          lineIsLost = false;
          changeState(RS_LINE_FOLLOW);
        }
      } else {
        lineReacquireCount = 0;
      }
      break;
    }
  }
}

void setup() {
  // HW Pins Configuration
  for (int p : {L_EN, L_IN1, L_IN2, R_EN, R_IN1, R_IN2}) pinMode(p, OUTPUT);

  // IR line sensors
  pinMode(IR_LEFT, INPUT);
  pinMode(IR_CENTER, INPUT);
  pinMode(IR_RIGHT, INPUT);

  drive_side(L_EN, L_IN1, L_IN2, 0);
  drive_side(R_EN, R_IN1, R_IN2, 0);

  // Servo kept fixed at center - no scanning in this build.
  scan_servo.setPeriodHertz(50);
  scan_servo.attach(SERVO_PIN, 500, 2400);
  scan_servo.write(90);

  Serial.begin(115200);
  delay(1000);

  Serial.println("[BOOT] AIRena line-follower-only firmware starting (no ROS, no maze)...");

  resetPID();
  changeState(RS_LINE_FOLLOW);
}

void loop() {
  runLineFollower();
}
