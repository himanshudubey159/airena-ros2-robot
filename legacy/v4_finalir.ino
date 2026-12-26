#include <Arduino.h>

// ESP32Servo required (classic Arduino Servo lib is not ESP32-PWM compatible)
#include <ESP32Servo.h>

// ========================================================================
// AIRena 2026 — LINE-FOLLOWER-ONLY build (merged with Junction Logic).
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
static const int SERVO_PIN = 2;

// ---- PID gains ----
float KP = 0.35f;
float KI = 0.0f;
float KD = 0.05f;
static const float BASE_SPEED = 0.35f;

// ---- Motion control tuning (smoothing / precision) ----
static const float PID_OUTPUT_CLAMP    = 0.22f;
static const float PID_INTEGRAL_CLAMP  = 0.5f;
static const float DERIV_FILTER_ALPHA  = 0.2f;
static const float MOTOR_RAMP_STEP     = 0.06f;

// ---- Cornering speed adaptation (momentum compensation) ----
static const float CORNER_MIN_SPEED_FACTOR = 0.55f;
static const float SEVERITY_FILTER_ALPHA   = 0.25f;

// ---- Gentle edge-detection ramp ----
static const float EDGE_CORRECTION_RAMP_START = 0.30f; 
static const float EDGE_CORRECTION_RAMP_STEP  = 0.15f; 

// ---- Line-lost recovery (two-stage) ----
static const unsigned long ROTATE_360_TIMEOUT_MS = 2500;
static const unsigned long FORWARD_SEARCH_TIMEOUT_MS = 3000;
static const int LINE_REACQUIRE_THRESHOLD = 3;
static const float RECOVERY_SPEED = BASE_SPEED * 0.6f;

Servo scan_servo;

// --- ADDED: Early Junction Commitment Variables ---
enum JunctionDirection { JDIR_NONE, JDIR_LEFT, JDIR_RIGHT };
JunctionDirection activeJunction = JDIR_NONE;

// ---- State machine ----
enum RobotState {
  RS_LINE_FOLLOW,
  RS_JUNCTION_TURN,    // <-- ADDED: Dedicated state for early junction commitment
  RS_RECOVER_ROTATE,   // Stage 1: single bounded 360-degree sweep
  RS_RECOVER_FORWARD,  // Stage 2: slow forward creep
  RS_HALT
};
RobotState currentState = RS_LINE_FOLLOW;

unsigned long recoveryStageStartMs = 0;
int lineReacquireCount = 0;

// Sign of the last known line error (-1 = line was left, +1 = line was right, 0 = unknown/center).
float lastLineDirection = 0;

float pidIntegral = 0, pidLastError = 0;
unsigned long pidLastTimeMs = 0;
float pidFilteredDerivative = 0;
float turnSeverity = 0;

// Consecutive loop iterations the line has been seen on only ONE outer sensor.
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
void beginRecovery();

// ---- Actuation Mixers — UNCHANGED ----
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
  if (l && !c && !r) return -1.0f;
  if (l && c && !r)  return -0.5f;
  if (!l && c && !r) return  0.0f;
  if (!l && c && r)  return  0.5f;
  if (!l && !c && r) return  1.0f;
  return 0.0f; 
}

void resetPID() { pidIntegral = 0; pidLastError = 0; pidLastTimeMs = 0; pidFilteredDerivative = 0; turnSeverity = 0; edgeHoldCount = 0; }

float pidUpdate(float error) {
  unsigned long now = millis();
  float dt = (pidLastTimeMs == 0) ? 0.02f : (now - pidLastTimeMs) / 1000.0f;
  if (dt <= 0) dt = 0.001f;

  float P = error;

  pidIntegral += error * dt;
  pidIntegral = constrain(pidIntegral, -PID_INTEGRAL_CLAMP, PID_INTEGRAL_CLAMP);
  float I = pidIntegral;

  float rawDerivative = (error - pidLastError) / dt;
  pidFilteredDerivative = DERIV_FILTER_ALPHA * rawDerivative + (1.0f - DERIV_FILTER_ALPHA) * pidFilteredDerivative;
  float D = pidFilteredDerivative;

  float output = P * KP + I * KI + D * KD;
  output = constrain(output, -PID_OUTPUT_CLAMP, PID_OUTPUT_CLAMP);

  pidLastError = error;
  pidLastTimeMs = now;
  return output;
}

float updateTurnSeverity(float error) {
  float instant = fabs(error); 
  turnSeverity = SEVERITY_FILTER_ALPHA * instant + (1.0f - SEVERITY_FILTER_ALPHA) * turnSeverity;
  return turnSeverity;
}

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
    case RS_LINE_FOLLOW:      Serial.println("[STATE] LINE_FOLLOW"); break;
    case RS_JUNCTION_TURN:    Serial.println("[STATE] JUNCTION_TURN (Early Commitment)"); break;
    case RS_RECOVER_ROTATE:   Serial.println("[STATE] RECOVER_ROTATE (stage 1: 360 sweep)"); break;
    case RS_RECOVER_FORWARD:  Serial.println("[STATE] RECOVER_FORWARD (stage 2: forward creep)"); break;
    case RS_HALT:             Serial.println("[STATE] HALT (recovery exhausted)"); break;
  }
}

void beginRecovery() {
  recoveryStageStartMs = millis();
  edgeHoldCount = 0;
  changeState(RS_RECOVER_ROTATE);
}

// ---- Top-level loop ----
void runLineFollower() {
  switch (currentState) {

    case RS_LINE_FOLLOW: {
      uint8_t bits = readIR();
      Serial.printf("[LINE] L:%d C:%d R:%d\n", (bits & 0b001) != 0, (bits & 0b010) != 0, (bits & 0b100) != 0);

      if (bits == 0) {
        // --- MODIFIED: Dead-End Handling Priority ---
        // If edgeHoldCount is 0, we didn't smoothly drift off the line; the line abruptly ended.
        // Forcing lastLineDirection to -1.0f ensures the robot's timed rotation sweep goes leftward, 
        // cleanly scanning Left -> Straight -> Right to fulfill your priority checklist.
        if (edgeHoldCount == 0) {
          lastLineDirection = -1.0f;
        }
        beginRecovery();
        break;
      }

      // --- ADDED: Early Junction Commitment Latching ---
      // Left + Center (0b011), Left + Right (0b101), or All Three (0b111) -> Instantly Latch Left
      if (bits == 0b011 || bits == 0b111 || bits == 0b101) {
        activeJunction = JDIR_LEFT;
        changeState(RS_JUNCTION_TURN);
        break;
      }
      // Center + Right (0b110) -> Latch Right (Only handled if no left paths are active)
      else if (bits == 0b110) {
        activeJunction = JDIR_RIGHT;
        changeState(RS_JUNCTION_TURN);
        break;
      }
      // --------------------------------------------------

      float error = computeLineError(bits);
      if (error != 0.0f) lastLineDirection = error;

      float severity = updateTurnSeverity(error);
      float speedFactor = 1.0f - (1.0f - CORNER_MIN_SPEED_FACTOR) * severity;
      float dynamicBaseSpeed = BASE_SPEED * speedFactor;

      float shapedError = shapeEdgeCorrection(error);
      float corr = pidUpdate(shapedError);

      applyLineFollowDrive(corr, dynamicBaseSpeed);
      break;
    }

    // --- ADDED: Early Junction Commitment Execution ---
    case RS_JUNCTION_TURN: {
      uint8_t bits = readIR();
      
      if (bits == 0) {
        // Lost the branch entirely during traversal. Enforce dead-end left priority.
        Serial.println("[JUNCTION] Branch lost mid-turn, initiating priority recovery sweep.");
        lastLineDirection = -1.0f; 
        beginRecovery();
        break;
      }
      
      if (bits == 0b010) {
        // Center sensor only: the robot is perfectly re-centered on the target branch path.
        Serial.println("[JUNCTION] Aligned with new line, returning to smooth PID.");
        resetPID();
        changeState(RS_LINE_FOLLOW);
        activeJunction = JDIR_NONE;
        break;
      }

      // Reduce speed while driving through the junction
      float juncBaseSpeed = BASE_SPEED * 0.6f;
      
      // Scale steering aggressively to pull the robot directly into the branch
      float juncSteer = PID_OUTPUT_CLAMP * 1.5f; 

      if (activeJunction == JDIR_LEFT) {
        applyLineFollowDrive(-juncSteer, juncBaseSpeed);
      } else {
        applyLineFollowDrive(juncSteer, juncBaseSpeed);
      }
      break;
    }
    // --------------------------------------------------

    case RS_RECOVER_ROTATE: {
      uint8_t bits = readIR();
      if (bits != 0) {
        Serial.println("[RECOVER] Line reacquired during rotation sweep, resuming PID immediately");
        resetPID();
        changeState(RS_LINE_FOLLOW);
        break;
      }

      if (millis() - recoveryStageStartMs >= ROTATE_360_TIMEOUT_MS) {
        Serial.println("[RECOVER] 360 sweep complete, line not found, entering forward search");
        recoveryStageStartMs = millis();
        changeState(RS_RECOVER_FORWARD);
        break;
      }

      if (lastLineDirection < 0) turnLeftMotors(RECOVERY_SPEED);
      else                        turnRightMotors(RECOVERY_SPEED);
      break;
    }

    case RS_RECOVER_FORWARD: {
      uint8_t bits = readIR();
      if (bits != 0) {
        Serial.println("[RECOVER] Line reacquired during forward search, resuming PID immediately");
        resetPID();
        changeState(RS_LINE_FOLLOW);
        break;
      }

      if (millis() - recoveryStageStartMs >= FORWARD_SEARCH_TIMEOUT_MS) {
        stopRobot();
        Serial.println("[RECOVER] Forward search timeout reached, halting");
        changeState(RS_HALT);
        break;
      }

      moveForward(RECOVERY_SPEED);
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

  // Servo kept fixed at center
  scan_servo.setPeriodHertz(50);
  scan_servo.attach(SERVO_PIN, 500, 2400);
  scan_servo.write(90);

  Serial.begin(115200);
  delay(1000);

  Serial.println("[BOOT] AIRena line-follower firmware (Early Junction Latching & Priority Dead-End layer active)...");

  resetPID();
  changeState(RS_LINE_FOLLOW);
}

void loop() {
  runLineFollower();
}