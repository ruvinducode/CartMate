/*
 * ============================================================================
 * CartMate Autonomous & Manual Motor Controller + Sensor Telemetry Hub
 * Board: Arduino Uno / Nano / Mega
 * Motor Driver: 2 x BTS7960
 * Serial Baud Rate: 115200
 *
 * HARDWARE PIN MAPPING
 * ----------------------------------------------------------------------------
 * 1. Motor Drivers (BTS7960):
 *   - Left Driver:  L_PWM -> Pin 5,  R_PWM -> Pin 6
 *   - Right Driver: L_PWM -> Pin 3,  R_PWM -> Pin 11
 *   - Logic Supply: VCC, L_EN, R_EN -> 5V, GND -> Arduino GND
 *
 * 2. Ultrasonic Sensors (4x HC-SR04 via 5V Buck Converter, Common GND):
 *   - Front Sensor: TRIG -> Pin 2,   ECHO -> Pin 4
 *   - Rear Sensor:  TRIG -> Pin 7,   ECHO -> Pin 8
 *   - Left Sensor:  TRIG -> Pin 9,   ECHO -> Pin 10
 *   - Right Sensor: TRIG -> Pin A0,  ECHO -> Pin A1
 *
 * 3. GY-521 IMU (MPU6050):
 *   - SDA -> Pin A4, SCL -> Pin A5
 *   - VCC -> 5V (or 3.3V), GND -> Arduino GND
 *   - Auto-detects I2C Address (0x68 or 0x69)
 *
 * HARDWARE I2C / WIRE LIMITATION NOTICE:
 * Standard AVR Wire.h (Two-Wire Interface / TWI) operates synchronously and
 * does not implement hardware bus timeouts by default. If the physical I2C bus
 * experiences an electrical short (SDA/SCL shorted to GND or a slave holding
 * SCL LOW indefinitely via clock stretching), hardware TWI calls can block at
 * the hardware register level. The firmware mitigates this by running pin-level
 * pre-checks and I2C clock toggling (recoverI2CBus) prior to Wire.begin(), and
 * bounds address probing. True immunity against hardware short-circuits on AVR
 * requires hardware watchdog reset or Wire.setTimeout() (in modern AVR cores).
 * ============================================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <string.h>

// ============================================================================
// 1. PIN DEFINITIONS
// ============================================================================

// Motor PWM Pins
const uint8_t LEFT_L_PWM  = 5;
const uint8_t LEFT_R_PWM  = 6;
const uint8_t RIGHT_L_PWM = 3;
const uint8_t RIGHT_R_PWM = 11;

// Ultrasonic Sensor Pins (Left <-> Right swapped + F/B aligned with physical bumper):
//   F (distFront) = physical LEFT FRONT  (Pins 9, 10)
//   B (distRear)  = physical LEFT CORNER (Pins A0, A1)
//   L (distLeft)  = physical RIGHT FRONT (Pins 7, 8)
//   R (distRight) = physical RIGHT CORNER (Pins 2, 4)
const uint8_t FRONT_TRIG = 9;
const uint8_t FRONT_ECHO = 10;

const uint8_t REAR_TRIG  = A0; // Digital Pin 14
const uint8_t REAR_ECHO  = A1; // Digital Pin 15

const uint8_t LEFT_TRIG  = 7;
const uint8_t LEFT_ECHO  = 8;

const uint8_t RIGHT_TRIG = 2;
const uint8_t RIGHT_ECHO = 4;

// GY-521 (MPU-6050) Dynamic Address (Default 0x68, Alternative 0x69)
uint8_t mpuAddress = 0x68;

// ============================================================================
// 2. MOTOR POLARITY & SPEEDS
// ============================================================================

const bool INVERT_LEFT_MOTOR  = false;
const bool INVERT_RIGHT_MOTOR = true;

const int BASE_SPEED      = 180;
const int REVERSE_SPEED   = 160;
const int TURN_FAST_SPEED = 190;
const int TURN_SLOW_SPEED = 90;

// Proximity Stop Threshold (Direction-Dependent Reflexive Safety)
const float PROXIMITY_STOP_THRESHOLD_CM = 7.0f;

// ─────────────────────────────────────────────────────────────────────────────
// CONFIRMED PHYSICAL ULTRASONIC SENSOR MAPPING (ALL 4 MOUNTED AT FRONT):
//
//   Telemetry Key │ Arduino Variable │ Physical Mounting Position
//   ──────────────┼──────────────────┼────────────────────────────
//   F             │ distFront        │ Left Front corner
//   B             │ distRear         │ Left Corner (front)
//   L             │ distLeft         │ Right Front corner
//   R             │ distRight        │ Right Corner (front)
//
// Crucial Safety Notes:
// 1. There are NO rear-facing ultrasonic sensors installed on this cart.
// 2. The variable distRear / telemetry 'B' is physically the Left Corner FRONT sensor.
//    It does NOT provide rear obstacle protection.
// 3. All 4 sensors contribute to forward & turning obstacle safety.
// 4. An obstacle detected by ANY of the 4 front sensors within PROXIMITY_STOP_THRESHOLD_CM
//    halts forward and turning motion immediately.
// 5. 250.0 cm represents "No Echo / Horizon Exceeded (> 120 cm)". It is NOT proof
//    of infinite clearance.
// ─────────────────────────────────────────────────────────────────────────────

// Safety & Direction
const unsigned long SAFETY_TIMEOUT_MS = 1500;
const unsigned long DIRECTION_SWITCH_DELAY_MS = 2; // Minimized 2ms deadtime protects BTS7960 MOSFETs without blocking serial

unsigned long lastCommandTime = 0;
char currentDirection = 'S';

// Diagnostic Test State (Non-blocking timed pulses)
bool diagnosticTestActive = false;
unsigned long diagnosticTestStartTime = 0;
const unsigned long DIAGNOSTIC_TEST_DURATION_MS = 1500;
uint8_t diagnosticTestType = 0; // 1=Left Fwd, 2=Right Fwd, 3=Left Rev, 4=Right Rev

// Telemetry Timing & Measured Rate (Explicit rate tracking)
const unsigned long TELEMETRY_INTERVAL_MS = 100; // Target telemetry interval
unsigned long lastTelemetrySendTime = 0;
unsigned long lastTelemetryFrameTime = 0;
float actualTelemetryHz = 0.0f;
unsigned long telemetryFrameCount = 0;

// Serial Buffer
char serialBuffer[32];
uint8_t bufferIdx = 0;
bool bufferOverflow = false;

// Forward declarations
void processSerial();
void processCommand(const char* cmd);
void stopMotors();
bool safeDirectionSwitch(char newDirection);
bool allSensorsMeasured();
bool isFrontObstacleDetected();
void checkProximityStop();
bool initMPU6050(bool fullScan);

// ============================================================================
// 3. SENSOR TELEMETRY STATE & SAFETY LATCH
// ============================================================================

// Emergency Stop Safety Latch (Highest Priority)
bool emergencyStopActive = false;

// Ultrasonic Measurement Horizon & Out-of-Range Convention:
// - Timeout 7000 us corresponds to ~120 cm maximum detectable range.
// - Bounding the timeout prevents serial latency on lost echoes (<= 7 ms max wait).
// - OUT-OF-RANGE / NO-ECHO CONVENTION:
//   When pulseIn() returns 0 (no echo received within 7000 us timeout), or if the
//   calculated distance exceeds the measurable window, distance is reported as
//   NO_ECHO_DISTANCE_CM (250.0 cm).
//   IMPORTANT: In the Pi-facing telemetry protocol, 250.0 cm represents "No Echo /
//   Out of Range (> 120 cm)". It indicates that no obstacle was detected within the
//   active 120 cm sensor horizon; it must NOT be assumed to be a verified clear path
//   across arbitrary infinite distances.
const unsigned long ULTRASONIC_TIMEOUT_US = 7000;
const float NO_ECHO_DISTANCE_CM = 250.0f;

// Sensor validity states:
// 0 = SENSOR_UNMEASURED : Initial state before the first measurement cycle completes
// 1 = SENSOR_VALID      : Valid obstacle echo detected (>= 2.0 cm and <= 120.0 cm, or < 2.0 cm critical close)
// 2 = SENSOR_NO_ECHO    : Ultrasonic pulse timed out or out-of-range (> 120.0 cm)
enum SensorState : uint8_t {
  SENSOR_UNMEASURED = 0,
  SENSOR_VALID      = 1,
  SENSOR_NO_ECHO    = 2
};

SensorState stateFront = SENSOR_UNMEASURED;
SensorState stateRear  = SENSOR_UNMEASURED;
SensorState stateLeft  = SENSOR_UNMEASURED;
SensorState stateRight = SENSOR_UNMEASURED;

// Consistent initial values using NO_ECHO_DISTANCE_CM (250.0f)
float distFront = NO_ECHO_DISTANCE_CM;
float distRear  = NO_ECHO_DISTANCE_CM;
float distLeft  = NO_ECHO_DISTANCE_CM;
float distRight = NO_ECHO_DISTANCE_CM;

// Firmware safety gate: Cart must never move based on unmeasured sensors
bool allSensorsMeasured() {
  return (stateFront != SENSOR_UNMEASURED &&
          stateRear  != SENSOR_UNMEASURED &&
          stateLeft  != SENSOR_UNMEASURED &&
          stateRight != SENSOR_UNMEASURED);
}

// ─────────────────────────────────────────────────────────────────────────────
// Front Obstacle Detection across ALL 4 Front-Mounted Ultrasonic Sensors:
//
// Confirmed Physical Mounting:
//   distFront (F) = Left Front corner
//   distRear  (B) = Left Corner (front)
//   distLeft  (L) = Right Front corner
//   distRight (R) = Right Corner (front)
//
// An obstacle detected by ANY of the four sensors within the proximity stop
// threshold (<= 20 cm) triggers a front obstacle detection.
// ─────────────────────────────────────────────────────────────────────────────
bool isFrontObstacleDetected() {
  return (
    (stateFront == SENSOR_VALID && distFront <= PROXIMITY_STOP_THRESHOLD_CM) ||
    (stateRear  == SENSOR_VALID && distRear  <= PROXIMITY_STOP_THRESHOLD_CM) ||
    (stateLeft  == SENSOR_VALID && distLeft  <= PROXIMITY_STOP_THRESHOLD_CM) ||
    (stateRight == SENSOR_VALID && distRight <= PROXIMITY_STOP_THRESHOLD_CM)
  );
}

// IMU State
bool imuConnected = false;
bool wireBegun = false;            // Wire.begin() should only be called ONCE
uint8_t imuErrorCount = 0;         // Consecutive error counter (don't disconnect on first error)
const uint8_t IMU_MAX_ERRORS = 5;  // Allow 5 consecutive errors before disconnecting
const unsigned long IMU_RETRY_INTERVAL_MS = 3000; // Retry every 3s if disconnected (non-blocking)
float yawAngle = 0.0f;
float pitchAngle = 0.0f;
float rollAngle = 0.0f;
float gyroZOffset = 0.0f;
unsigned long lastImuTime = 0;
unsigned long lastImuRetryTime = 0;

// Sensor Polling Scheduler:
// Sensor steps (0..3) are triggered at nominal 25ms intervals. Because ultrasonic
// echo timing (up to 7ms per sensor), I2C transfers, and serial processing take
// variable time, the sensor loop frequency is not guaranteed to be exactly 10 Hz.
// The actual telemetry transmission frequency is measured dynamically in real-time
// via actualTelemetryHz and can be queried using GET_HZ / RATE.
unsigned long lastSensorStepTime = 0;
uint8_t sensorStep = 0; // 0=Front, 1=Rear, 2=Left, 3=Right & Output
bool enableTelemetryStream = true;

// ============================================================================
// 4. LOW-LEVEL MOTOR DRIVER FUNCTIONS (WITH HARD EMERGENCY & INITIALIZATION INTERLOCK)
// ============================================================================

void driveLeftMotor(int speed) {
  // Hard interlock: refuse any non-zero PWM output while emergency stop is latched OR sensors not ready
  if ((emergencyStopActive || !allSensorsMeasured()) && speed != 0) {
    analogWrite(LEFT_L_PWM, 0);
    analogWrite(LEFT_R_PWM, 0);
    return;
  }

  speed = constrain(speed, -255, 255);
  if (INVERT_LEFT_MOTOR) speed = -speed;

  if (speed > 0) {
    analogWrite(LEFT_R_PWM, 0);
    analogWrite(LEFT_L_PWM, speed);
  } else if (speed < 0) {
    analogWrite(LEFT_L_PWM, 0);
    analogWrite(LEFT_R_PWM, -speed);
  } else {
    analogWrite(LEFT_L_PWM, 0);
    analogWrite(LEFT_R_PWM, 0);
  }
}

void driveRightMotor(int speed) {
  // Hard interlock: refuse any non-zero PWM output while emergency stop is latched OR sensors not ready
  if ((emergencyStopActive || !allSensorsMeasured()) && speed != 0) {
    analogWrite(RIGHT_L_PWM, 0);
    analogWrite(RIGHT_R_PWM, 0);
    return;
  }

  speed = constrain(speed, -255, 255);
  if (INVERT_RIGHT_MOTOR) speed = -speed;

  if (speed > 0) {
    analogWrite(RIGHT_R_PWM, 0);
    analogWrite(RIGHT_L_PWM, speed);
  } else if (speed < 0) {
    analogWrite(RIGHT_L_PWM, 0);
    analogWrite(RIGHT_R_PWM, -speed);
  } else {
    analogWrite(RIGHT_L_PWM, 0);
    analogWrite(RIGHT_R_PWM, 0);
  }
}

void stopMotors() {
  driveLeftMotor(0);
  driveRightMotor(0);
  currentDirection = 'S';
  diagnosticTestActive = false;
  diagnosticTestType = 0;
}

// Direction switch deadtime protector with emergency-stop and initialization safety gate
bool safeDirectionSwitch(char newDirection) {
  if (emergencyStopActive || !allSensorsMeasured()) {
    stopMotors();
    return false;
  }

  if (currentDirection != newDirection && currentDirection != 'S') {
    stopMotors();
    processSerial(); // Check incoming serial before delay
    if (emergencyStopActive || !allSensorsMeasured()) {
      stopMotors();
      return false; // Abort if emergency stop was latched or sensors unready
    }

    delay(DIRECTION_SWITCH_DELAY_MS);

    processSerial(); // Check incoming serial after delay
    if (emergencyStopActive || !allSensorsMeasured()) {
      stopMotors();
      return false; // Abort if emergency stop was latched or sensors unready
    }
  }

  if (emergencyStopActive || !allSensorsMeasured()) {
    stopMotors();
    return false;
  }

  currentDirection = newDirection;
  return true;
}

// ============================================================================
// 5. DIRECTION-DEPENDENT PROXIMITY STOP (REFLEXIVE SAFETY INTERLOCK)
// ============================================================================

void checkProximityStop() {
  // Emergency stop has highest priority and already stops all motors
  if (emergencyStopActive) return;

  // Forward & turning motion proximity check across ALL 4 front-mounted sensors:
  // Both turnLeft() and turnRight() drive BOTH wheels forward, so 'L' and 'R'
  // directions also advance the front of the cart toward any obstacle ahead.
  //
  // Physical sensor mapping:
  //   distFront (F) = Left Front corner
  //   distRear  (B) = Left Corner (front)
  //   distLeft  (L) = Right Front corner
  //   distRight (R) = Right Corner (front)
  bool isForwardMoving = (currentDirection == 'F' ||
                         currentDirection == 'L' ||
                         currentDirection == 'R' ||
                         (diagnosticTestActive && (diagnosticTestType == 1 || diagnosticTestType == 2)));

  if (isForwardMoving && isFrontObstacleDetected()) {
    stopMotors(); // Sets currentDirection = 'S'; motors will NOT auto-restart when path clears
    Serial.println(F("SAFETY: PROXIMITY_STOP_FRONT"));
    return;
  }

  // Note: No rear-facing ultrasonic sensors are installed on this cart.
  // distRear is physically the Left Corner front sensor and does not monitor the rear.
}

// ============================================================================
// 6. HIGH-LEVEL MOTION FUNCTIONS
// ============================================================================

void moveForward() {
  if (isFrontObstacleDetected()) {
    stopMotors();
    Serial.println(F("ERROR:FRONT_OBSTACLE_TOO_CLOSE"));
    return;
  }
  if (!safeDirectionSwitch('F')) return;
  if (emergencyStopActive || !allSensorsMeasured()) { stopMotors(); return; }
  if (isFrontObstacleDetected()) { stopMotors(); return; }
  driveLeftMotor(BASE_SPEED);
  driveRightMotor(BASE_SPEED);
}

void moveBackward() {
  // Note: No rear-facing ultrasonic sensors exist.
  // Reverse motion cannot be verified safe by on-board ultrasonic sensors.
  // We execute manual teleop reverse when commanded, but do not claim rear protection.
  if (!safeDirectionSwitch('B')) return;
  if (emergencyStopActive || !allSensorsMeasured()) { stopMotors(); return; }
  driveLeftMotor(-REVERSE_SPEED);
  driveRightMotor(-REVERSE_SPEED);
}

void turnLeft() {
  // Turning advances the front of the chassis; enforce front proximity guard
  if (isFrontObstacleDetected()) {
    stopMotors();
    Serial.println(F("ERROR:FRONT_OBSTACLE_TOO_CLOSE"));
    return;
  }
  if (!safeDirectionSwitch('L')) return;
  if (emergencyStopActive || !allSensorsMeasured()) { stopMotors(); return; }
  if (isFrontObstacleDetected()) { stopMotors(); return; }
  driveLeftMotor(TURN_SLOW_SPEED);
  driveRightMotor(TURN_FAST_SPEED);
}

void turnRight() {
  // Turning advances the front of the chassis; enforce front proximity guard
  if (isFrontObstacleDetected()) {
    stopMotors();
    Serial.println(F("ERROR:FRONT_OBSTACLE_TOO_CLOSE"));
    return;
  }
  if (!safeDirectionSwitch('R')) return;
  if (emergencyStopActive || !allSensorsMeasured()) { stopMotors(); return; }
  if (isFrontObstacleDetected()) { stopMotors(); return; }
  driveLeftMotor(TURN_FAST_SPEED);
  driveRightMotor(TURN_SLOW_SPEED);
}

// Non-blocking Diagnostic Motor Tests (Emergency stop can interrupt immediately)
void testLeftForward() {
  stopMotors();
  if (emergencyStopActive) {
    Serial.println(F("ERROR:EMERGENCY_STOP_ACTIVE"));
    return;
  }
  if (!allSensorsMeasured()) {
    Serial.println(F("ERROR:SENSORS_NOT_READY"));
    return;
  }
  if (isFrontObstacleDetected()) {
    Serial.println(F("ERROR:FRONT_OBSTACLE_TOO_CLOSE"));
    return;
  }
  Serial.println(F("ACK: TESTING_LEFT_MOTOR_FORWARD"));
  currentDirection = 'T';
  diagnosticTestActive = true;
  diagnosticTestType = 1;
  diagnosticTestStartTime = millis();
  driveLeftMotor(BASE_SPEED);
}

void testRightForward() {
  stopMotors();
  if (emergencyStopActive) {
    Serial.println(F("ERROR:EMERGENCY_STOP_ACTIVE"));
    return;
  }
  if (!allSensorsMeasured()) {
    Serial.println(F("ERROR:SENSORS_NOT_READY"));
    return;
  }
  if (isFrontObstacleDetected()) {
    Serial.println(F("ERROR:FRONT_OBSTACLE_TOO_CLOSE"));
    return;
  }
  Serial.println(F("ACK: TESTING_RIGHT_MOTOR_FORWARD"));
  currentDirection = 'T';
  diagnosticTestActive = true;
  diagnosticTestType = 2;
  diagnosticTestStartTime = millis();
  driveRightMotor(BASE_SPEED);
}

void testLeftReverse() {
  stopMotors();
  if (emergencyStopActive) {
    Serial.println(F("ERROR:EMERGENCY_STOP_ACTIVE"));
    return;
  }
  if (!allSensorsMeasured()) {
    Serial.println(F("ERROR:SENSORS_NOT_READY"));
    return;
  }
  Serial.println(F("ACK: TESTING_LEFT_MOTOR_REVERSE"));
  currentDirection = 'T';
  diagnosticTestActive = true;
  diagnosticTestType = 3;
  diagnosticTestStartTime = millis();
  driveLeftMotor(-REVERSE_SPEED);
}

void testRightReverse() {
  stopMotors();
  if (emergencyStopActive) {
    Serial.println(F("ERROR:EMERGENCY_STOP_ACTIVE"));
    return;
  }
  if (!allSensorsMeasured()) {
    Serial.println(F("ERROR:SENSORS_NOT_READY"));
    return;
  }
  Serial.println(F("ACK: TESTING_RIGHT_MOTOR_REVERSE"));
  currentDirection = 'T';
  diagnosticTestActive = true;
  diagnosticTestType = 4;
  diagnosticTestStartTime = millis();
  driveRightMotor(-REVERSE_SPEED);
}

void updateDiagnosticTest() {
  if (diagnosticTestActive) {
    if (emergencyStopActive || !allSensorsMeasured()) {
      stopMotors();
      return;
    }
    checkProximityStop();
    if (millis() - diagnosticTestStartTime >= DIAGNOSTIC_TEST_DURATION_MS) {
      uint8_t completedType = diagnosticTestType;
      diagnosticTestActive = false;
      diagnosticTestType = 0;
      stopMotors();
      if (completedType == 1 || completedType == 3) {
        Serial.println(F("ACK: LEFT_MOTOR_TEST_COMPLETED"));
      } else if (completedType == 2 || completedType == 4) {
        Serial.println(F("ACK: RIGHT_MOTOR_TEST_COMPLETED"));
      }
    }
  }
}

// ============================================================================
// 7. ULTRASONIC SENSOR DRIVER (TIGHTLY BOUNDED TIMEOUT & ACCURATE CLOSE-RANGE DETECTION)
// ============================================================================

float measureDistanceCm(uint8_t trigPin, uint8_t echoPin, SensorState &state) {
  // Service serial immediately before initiating ultrasonic pulse
  processSerial();

  // Trigger 10us high pulse
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // Tightly bounded timeout (7000 us = ~120 cm horizon)
  // Keeps serial latency <= 7 ms even if no echo returns
  unsigned long duration = pulseIn(echoPin, HIGH, ULTRASONIC_TIMEOUT_US);

  // Service serial immediately after pulse reading completes
  processSerial();

  if (duration == 0) {
    state = SENSOR_NO_ECHO;
    return NO_ECHO_DISTANCE_CM; // Echo timed out (> 120 cm) -> Out of range / No echo
  }

  // Speed of sound = 343 m/s = 0.0343 cm/us -> distance = (duration * 0.0343) / 2
  float dist = (float)duration * 0.01715f;

  if (dist < 2.0f) {
    // CRITICAL SAFETY CHECK:
    // Physical minimum range of HC-SR04 is ~2 cm.
    // If an obstacle is directly touching or closer than 2 cm, duration is extremely small.
    // This MUST be classified as a valid critical close obstacle (2.0 cm),
    // NEVER as a clear path or no-echo condition!
    state = SENSOR_VALID;
    return 2.0f;
  }

  if (dist > 120.0f) {
    state = SENSOR_NO_ECHO;
    return NO_ECHO_DISTANCE_CM;
  }

  state = SENSOR_VALID;
  return dist;
}

// ============================================================================
// 8. GY-521 (MPU6050) DRIVER WITH SAFE 16-BIT PARSING & RESPONSIVE SCAN
// ============================================================================

// Helper: Safely reads two consecutive bytes from Wire and constructs a signed
// 16-bit integer without undefined evaluation order or 16-bit signed shift issues.
static inline int16_t read16FromWire() {
  uint8_t msb = (uint8_t)Wire.read();
  uint8_t lsb = (uint8_t)Wire.read();
  return (int16_t)(((uint16_t)msb << 8) | (uint16_t)lsb);
}

// Standard I2C Bus Clear / Clock Toggling Sequence
void recoverI2CBus() {
  pinMode(A4, INPUT_PULLUP); // SDA as input with pullup
  pinMode(A5, OUTPUT);       // SCL as output
  
  for (uint8_t i = 0; i < 9; i++) {
    digitalWrite(A5, HIGH);
    delayMicroseconds(10);
    digitalWrite(A5, LOW);
    delayMicroseconds(10);
  }
  
  // Generate I2C STOP condition: SCL HIGH while SDA transitions LOW -> HIGH
  pinMode(A4, OUTPUT);
  digitalWrite(A4, LOW);
  delayMicroseconds(10);
  digitalWrite(A5, HIGH);
  delayMicroseconds(10);
  digitalWrite(A4, HIGH);
  delayMicroseconds(10);
  
  pinMode(A4, INPUT_PULLUP);
  pinMode(A5, INPUT_PULLUP);
}

// Probes an I2C address, returns Wire.endTransmission status code:
// 0: Success (ACK received)
// 2: NACK on address (no device at this address)
// 4: Other / Bus error
byte probeI2C(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission(true);
}

// Scans I2C bus and returns MPU6050 address if found.
// Periodically services serial so emergency stops remain responsive during scan.
uint8_t scanForMPU(bool fullScan) {
  processSerial();
  if (emergencyStopActive) {
    stopMotors();
    return 0;
  }

  byte err68 = probeI2C(0x68);
  if (err68 == 0) return 0x68;

  processSerial();
  if (emergencyStopActive) {
    stopMotors();
    return 0;
  }

  byte err69 = probeI2C(0x69);
  if (err69 == 0) return 0x69;

  // On runtime reconnect (fullScan == false), do not scan 127 addresses
  if (!fullScan) {
    return 0;
  }

  // Diagnostic scan performed only on boot or explicit manual SCAN_I2C command
  Serial.print(F("INFO: I2C probe 0x68 returned error code: "));
  Serial.println(err68);
  if (err68 == 4) {
    Serial.println(F("WARN: Error 4 = Bus Error (SDA or SCL stuck LOW / shorted to GND!)"));
  } else if (err68 == 2) {
    Serial.println(F("WARN: Error 2 = Address NACK (no chip acknowledged at 0x68)"));
  }

  Serial.println(F("INFO: Scanning entire I2C bus (Addresses 1-127)..."));
  uint8_t devicesFound = 0;
  for (uint8_t a = 1; a < 127; a++) {
    processSerial(); // Keep emergency stop responsive during scan
    if (emergencyStopActive) {
      stopMotors();
      Serial.println(F("WARN: I2C scan aborted due to emergency stop!"));
      return 0;
    }

    byte res = probeI2C(a);
    if (res == 0) {
      devicesFound++;
      Serial.print(F("INFO: I2C device detected at 0x"));
      if (a < 16) Serial.print("0");
      Serial.println(a, HEX);
      if (a == 0x68 || a == 0x69) return a;
    }
  }

  if (devicesFound == 0) {
    Serial.println(F("WARN: No I2C devices responded! Check:"));
    Serial.println(F("  1. GY-521 SDA connected to A4?"));
    Serial.println(F("  2. GY-521 SCL connected to A5?"));
    Serial.println(F("  3. GY-521 VCC connected to 5V (or 3.3V)?"));
    Serial.println(F("  4. GY-521 GND connected to Arduino GND?"));
  }
  return 0;
}

bool initMPU6050(bool fullScan = false) {
  processSerial();
  if (emergencyStopActive) {
    stopMotors();
    imuConnected = false;
    return false;
  }

  if (!wireBegun) {
    pinMode(A4, INPUT_PULLUP);
    pinMode(A5, INPUT_PULLUP);
    int sdaVal = digitalRead(A4);
    int sclVal = digitalRead(A5);
    
    if (sdaVal == LOW || sclVal == LOW) {
      recoverI2CBus();
      delay(20);
    }

    Wire.begin();
    Wire.setClock(100000); // 100kHz standard mode
    wireBegun = true;
    delay(50);
  }

  uint8_t detectedAddr = scanForMPU(fullScan);
  if (detectedAddr == 0) {
    imuConnected = false;
    return false;
  }

  mpuAddress = detectedAddr;

  // Wake up MPU-6050 (PWR_MGMT_1 = 0x00)
  Wire.beginTransmission(mpuAddress);
  Wire.write(0x6B);
  Wire.write(0x00);
  byte err = Wire.endTransmission(true);

  if (err != 0) {
    imuConnected = false;
    return false;
  }

  delay(10);

  // Set Accelerometer range to ±2g
  Wire.beginTransmission(mpuAddress);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission(true);

  // Set Gyroscope range to ±250 deg/s
  Wire.beginTransmission(mpuAddress);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  // Gyro Z zero-point calibration (40 samples with interleaved serial checks)
  long zSum = 0;
  int validSamples = 0;
  for (int i = 0; i < 40; i++) {
    processSerial();
    if (emergencyStopActive) {
      stopMotors();
      imuConnected = false; // Exit immediately; do NOT continue or mark connected
      return false;
    }

    Wire.beginTransmission(mpuAddress);
    Wire.write(0x47); // GYRO_ZOUT_H
    Wire.endTransmission(true);
    Wire.requestFrom((uint8_t)mpuAddress, (uint8_t)2, (uint8_t)true);
    if (Wire.available() >= 2) {
      int16_t rawZ = read16FromWire();
      zSum += rawZ;
      validSamples++;
    }

    for (uint8_t d = 0; d < 3; d++) {
      delay(1);
      processSerial();
      if (emergencyStopActive) {
        stopMotors();
        imuConnected = false; // Exit immediately
        return false;
      }
    }
  }

  if (emergencyStopActive) {
    stopMotors();
    imuConnected = false;
    return false;
  }

  gyroZOffset = (validSamples > 0) ? ((float)zSum / (float)validSamples) : 0.0f;
  lastImuTime = millis();
  imuConnected = true;
  imuErrorCount = 0;

  Serial.print(F("INFO: GY-521 IMU Initialized Successfully at 0x"));
  Serial.print(mpuAddress, HEX);
  Serial.println(F("!"));
  return true;
}

void updateMPU6050() {
  if (!imuConnected) {
    // Non-blocking auto-reconnect retry every IMU_RETRY_INTERVAL_MS (3 seconds)
    // Uses fullScan=false so only 0x68 and 0x69 are probed (< 0.5ms execution time)
    unsigned long now = millis();
    if (now - lastImuRetryTime >= IMU_RETRY_INTERVAL_MS) {
      lastImuRetryTime = now;
      initMPU6050(false);
    }
    return;
  }

  unsigned long now = millis();
  float dt = (float)(now - lastImuTime) / 1000.0f;
  if (dt <= 0.0f || dt > 0.5f) dt = 0.02f;
  lastImuTime = now;

  Wire.beginTransmission(mpuAddress);
  Wire.write(0x3B); // ACCEL_XOUT_H
  byte err = Wire.endTransmission(true);

  if (err != 0) {
    imuErrorCount++;
    if (imuErrorCount >= IMU_MAX_ERRORS) {
      imuConnected = false;
      imuErrorCount = 0;
    }
    return;
  }

  Wire.requestFrom((uint8_t)mpuAddress, (uint8_t)14, (uint8_t)true);
  if (Wire.available() < 14) return;

  imuErrorCount = 0;

  // Safe 16-bit signed reading from Wire using read16FromWire()
  int16_t rawAcX = read16FromWire();
  int16_t rawAcY = read16FromWire();
  int16_t rawAcZ = read16FromWire();
  Wire.read(); Wire.read(); // Skip Temperature (2 bytes)
  Wire.read(); Wire.read(); // Skip GyroX     (2 bytes)
  Wire.read(); Wire.read(); // Skip GyroY     (2 bytes)
  int16_t rawGyZ = read16FromWire(); // GyroZ

  // Convert to engineering units (Default ±2g and ±250 deg/s)
  float ax = (float)rawAcX / 16384.0f;
  float ay = (float)rawAcY / 16384.0f;
  float az = (float)rawAcZ / 16384.0f;

  float gz = ((float)rawGyZ - gyroZOffset) / 131.0f; // deg/s

  // Pitch & Roll from accelerometer
  pitchAngle = atan2(ay, sqrt(ax * ax + az * az)) * 180.0f / PI;
  rollAngle  = atan2(-ax, az) * 180.0f / PI;

  // Deadband filter on gyro Z to suppress drift when stationary
  if (abs(gz) < 0.25f) gz = 0.0f;

  // Integrate Gyro Z for Yaw Heading angle
  yawAngle += gz * dt;

  // Keep yaw normalized between -180.0 and +180.0
  while (yawAngle > 180.0f)  yawAngle -= 360.0f;
  while (yawAngle < -180.0f) yawAngle += 360.0f;
}

// ============================================================================
// 9. TELEMETRY OUTPUT (Pi 5 Communication Protocol & Rate Tracking)
// ============================================================================

void sendTelemetryFrame() {
  unsigned long now = millis();
  if (lastTelemetryFrameTime > 0) {
    unsigned long dtMs = now - lastTelemetryFrameTime;
    if (dtMs > 0) {
      float instantHz = 1000.0f / (float)dtMs;
      if (actualTelemetryHz == 0.0f) {
        actualTelemetryHz = instantHz;
      } else {
        // Exponential moving average filter for smooth measured frequency
        actualTelemetryHz = (actualTelemetryHz * 0.85f) + (instantHz * 0.15f);
      }
    }
  }
  lastTelemetryFrameTime = now;
  telemetryFrameCount++;

  // Standard CartMate Telemetry Frame Format:
  // TELE,F:25.4,B:110.0,L:45.2,R:32.1,YAW:12.4,PITCH:1.1,ROLL:0.2,IMU:1
  Serial.print(F("TELE,F:"));
  Serial.print(distFront, 1);
  Serial.print(F(",B:"));
  Serial.print(distRear, 1);
  Serial.print(F(",L:"));
  Serial.print(distLeft, 1);
  Serial.print(F(",R:"));
  Serial.print(distRight, 1);
  Serial.print(F(",YAW:"));
  Serial.print(yawAngle, 1);
  Serial.print(F(",PITCH:"));
  Serial.print(pitchAngle, 1);
  Serial.print(F(",ROLL:"));
  Serial.print(rollAngle, 1);
  Serial.print(F(",IMU:"));
  Serial.print(imuConnected ? 1 : 0);
  Serial.println();
}

// ============================================================================
// 10. COMMAND PROCESSOR
// ============================================================================

void processCommand(const char* cmd) {
  // 1. Emergency Stop & Reset Commands (Highest Priority Latched Safety)
  if (strcmp(cmd, "EMERGENCY_STOP") == 0) {
    emergencyStopActive = true;
    stopMotors(); // Instantly stops PWM and aborts any active diagnostic test
    Serial.println(F("ACK:EMERGENCY_STOP_ACTIVE"));
    return;
  }
  else if (strcmp(cmd, "RESET_EMERGENCY_STOP") == 0) {
    emergencyStopActive = false;
    stopMotors();
    Serial.println(F("ACK:EMERGENCY_STOP_RESET"));
    return;
  }

  // 2. Normal Non-Latching Stop (Obstacle Recovery, Shelf Arrival, Manual Halt)
  else if (strcmp(cmd, "STOP") == 0 || strcmp(cmd, "REACHED") == 0 || strcmp(cmd, "x") == 0) {
    stopMotors();
    Serial.println(F("ACK:STOP"));
    return;
  }

  // 3. Movement Commands (Blocked while Emergency Stop is Active or Sensors are Unmeasured)
  if (emergencyStopActive) {
    stopMotors();
    Serial.println(F("ERROR:EMERGENCY_STOP_ACTIVE"));
    return;
  }

  bool isMovementCommand = (
    strcmp(cmd, "MOVE_FORWARD") == 0 || strcmp(cmd, "w") == 0 ||
    strcmp(cmd, "MOVE_BACKWARD") == 0 || strcmp(cmd, "s") == 0 ||
    strcmp(cmd, "TURN_LEFT") == 0 || strcmp(cmd, "a") == 0 ||
    strcmp(cmd, "TURN_RIGHT") == 0 || strcmp(cmd, "d") == 0 ||
    strcmp(cmd, "TEST_LEFT") == 0 || strcmp(cmd, "1") == 0 ||
    strcmp(cmd, "TEST_RIGHT") == 0 || strcmp(cmd, "2") == 0 ||
    strcmp(cmd, "3") == 0 || strcmp(cmd, "4") == 0
  );

  if (isMovementCommand && !allSensorsMeasured()) {
    stopMotors();
    Serial.println(F("ERROR:SENSORS_NOT_READY"));
    return;
  }

  // Direction-dependent pre-checks for movement commands
  if (strcmp(cmd, "MOVE_FORWARD") == 0 || strcmp(cmd, "w") == 0) {
    if (isFrontObstacleDetected()) {
      stopMotors();
      Serial.println(F("ERROR:FRONT_OBSTACLE_TOO_CLOSE"));
      return;
    }
    moveForward();
    Serial.println(F("ACK: EXECUTING_MOVE_FORWARD"));
  }
  else if (strcmp(cmd, "MOVE_BACKWARD") == 0 || strcmp(cmd, "s") == 0) {
    moveBackward();
    Serial.println(F("ACK: EXECUTING_MOVE_BACKWARD"));
  }
  else if (strcmp(cmd, "TURN_LEFT") == 0 || strcmp(cmd, "a") == 0) {
    // Both turn functions drive both wheels forward; apply front proximity guard.
    if (isFrontObstacleDetected()) {
      stopMotors();
      Serial.println(F("ERROR:FRONT_OBSTACLE_TOO_CLOSE"));
      return;
    }
    turnLeft();
    Serial.println(F("ACK: EXECUTING_TURN_LEFT"));
  }
  else if (strcmp(cmd, "TURN_RIGHT") == 0 || strcmp(cmd, "d") == 0) {
    // Both turn functions drive both wheels forward; apply front proximity guard.
    if (isFrontObstacleDetected()) {
      stopMotors();
      Serial.println(F("ERROR:FRONT_OBSTACLE_TOO_CLOSE"));
      return;
    }
    turnRight();
    Serial.println(F("ACK: EXECUTING_TURN_RIGHT"));
  }
  // Diagnostic Tests (Non-blocking)
  else if (strcmp(cmd, "TEST_LEFT") == 0 || strcmp(cmd, "1") == 0) {
    testLeftForward();
  }
  else if (strcmp(cmd, "TEST_RIGHT") == 0 || strcmp(cmd, "2") == 0) {
    testRightForward();
  }
  else if (strcmp(cmd, "3") == 0) {
    testLeftReverse();
  }
  else if (strcmp(cmd, "4") == 0) {
    testRightReverse();
  }
  // Telemetry & Rate Reporting
  else if (strcmp(cmd, "READ_SENSORS") == 0) {
    sendTelemetryFrame();
  }
  else if (strcmp(cmd, "GET_HZ") == 0 || strcmp(cmd, "RATE") == 0) {
    Serial.print(F("ACK:TELEMETRY_RATE:"));
    Serial.print(actualTelemetryHz, 1);
    Serial.println(F("_HZ"));
  }
  else if (strcmp(cmd, "RESET_YAW") == 0) {
    yawAngle = 0.0f;
    Serial.println(F("ACK: YAW_RESET_TO_ZERO"));
  }
  else if (strcmp(cmd, "GET_SENSOR_STATUS") == 0 || strcmp(cmd, "SENSOR_STATUS") == 0) {
    Serial.print(F("ACK:SENSOR_STATUS,F:"));
    Serial.print((uint8_t)stateFront);
    Serial.print(F(",B:"));
    Serial.print((uint8_t)stateRear);
    Serial.print(F(",L:"));
    Serial.print((uint8_t)stateLeft);
    Serial.print(F(",R:"));
    Serial.print((uint8_t)stateRight);
    Serial.println();
  }
  else if (strcmp(cmd, "SCAN_I2C") == 0 || strcmp(cmd, "RECONNECT_IMU") == 0) {
    stopMotors(); // Ensure motors cannot remain active during manual diagnostic scan
    if (emergencyStopActive) {
      Serial.println(F("WARN: I2C scan ignored: emergency stop active"));
    } else {
      initMPU6050(true);
    }
  }
  else if (strcmp(cmd, "STREAM_ON") == 0) {
    enableTelemetryStream = true;
    Serial.println(F("ACK: TELEMETRY_STREAM_ENABLED"));
  }
  else if (strcmp(cmd, "STREAM_OFF") == 0) {
    enableTelemetryStream = false;
    Serial.println(F("ACK: TELEMETRY_STREAM_DISABLED"));
  }
  else {
    Serial.print(F("ERROR: UNKNOWN_COMMAND: "));
    Serial.println(cmd);
  }
}

// ============================================================================
// 11. SERIAL POLLING WORKER
// ============================================================================

void processSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (bufferOverflow) {
        Serial.println(F("ERROR: COMMAND_TOO_LONG"));
      } else if (bufferIdx > 0) {
        serialBuffer[bufferIdx] = '\0';
        lastCommandTime = millis();
        processCommand(serialBuffer);
      }
      bufferIdx = 0;
      bufferOverflow = false;
    } else {
      if (bufferIdx < sizeof(serialBuffer) - 1) {
        if (!bufferOverflow) {
          serialBuffer[bufferIdx++] = c;
        }
      } else {
        bufferOverflow = true;
      }
    }
  }
}

// ============================================================================
// 12. SETUP
// ============================================================================

void setup() {
  // Motor PWM Outputs
  pinMode(LEFT_L_PWM, OUTPUT);
  pinMode(LEFT_R_PWM, OUTPUT);
  pinMode(RIGHT_L_PWM, OUTPUT);
  pinMode(RIGHT_R_PWM, OUTPUT);

  // Ultrasonic Sensor Pin Modes
  pinMode(FRONT_TRIG, OUTPUT);
  pinMode(FRONT_ECHO, INPUT);

  pinMode(REAR_TRIG, OUTPUT);
  pinMode(REAR_ECHO, INPUT);

  pinMode(LEFT_TRIG, OUTPUT);
  pinMode(LEFT_ECHO, INPUT);

  pinMode(RIGHT_TRIG, OUTPUT);
  pinMode(RIGHT_ECHO, INPUT);

  // Default triggers LOW
  digitalWrite(FRONT_TRIG, LOW);
  digitalWrite(REAR_TRIG, LOW);
  digitalWrite(LEFT_TRIG, LOW);
  digitalWrite(RIGHT_TRIG, LOW);

  // Stop Motors
  stopMotors();

  // Initialize Serial at 115200 baud
  Serial.begin(115200);
  lastCommandTime = millis();

  // Initialize IMU (GY-521) with startup settling delay
  delay(300);
  initMPU6050(true);

  Serial.println(F("ARDUINO_MOTOR_AND_SENSOR_HUB_READY"));
}

// ============================================================================
// 13. MAIN LOOP
// ============================================================================

void loop() {
  // 1. Process Incoming Serial Commands
  processSerial();

  // 2. Safety Enforcement: Keep motors stopped while Emergency Stop is latched
  if (emergencyStopActive) {
    if (currentDirection != 'S' || diagnosticTestActive) {
      stopMotors();
    }
  }

  // 3. Proximity Safety Check (Reflexive stop if moving toward close obstacle)
  checkProximityStop();

  // 4. Non-Blocking Diagnostic Test Handler
  updateDiagnosticTest();

  // 5. Safety Watchdog Timer (1.5s Auto-Stop for motion commands)
  if (!diagnosticTestActive && (millis() - lastCommandTime >= SAFETY_TIMEOUT_MS)) {
    if (currentDirection != 'S') {
      stopMotors();
      Serial.println(F("SAFETY: COMMAND_TIMEOUT_MOTORS_STOPPED"));
    }
  }

  // 6. Staggered Sensor Polling (Nominal 25ms step target; actual rate is measured via actualTelemetryHz)
  // Note: Obstacle measurements continue even when emergency stop is active so the host retains awareness.
  unsigned long now = millis();
  if (now - lastSensorStepTime >= 25) {
    lastSensorStepTime = now;

    switch (sensorStep) {
      case 0:
        distFront = measureDistanceCm(FRONT_TRIG, FRONT_ECHO, stateFront);
        checkProximityStop(); // Immediate check after front-left sensor measurement
        sensorStep = 1;
        break;

      case 1:
        distRear = measureDistanceCm(REAR_TRIG, REAR_ECHO, stateRear);
        checkProximityStop(); // Immediate check after front-left-corner sensor measurement
        sensorStep = 2;
        break;

      case 2:
        distLeft = measureDistanceCm(LEFT_TRIG, LEFT_ECHO, stateLeft);
        checkProximityStop(); // Immediate check after front-right sensor measurement
        sensorStep = 3;
        break;

      case 3:
        distRight = measureDistanceCm(RIGHT_TRIG, RIGHT_ECHO, stateRight);
        checkProximityStop(); // Immediate check after front-right-corner sensor measurement
        updateMPU6050();
        sensorStep = 0;
        break;
    }
  }

  // 7. Explicit Telemetry Stream Broadcast (Targeted 100ms interval)
  if (enableTelemetryStream && (now - lastTelemetrySendTime >= TELEMETRY_INTERVAL_MS)) {
    lastTelemetrySendTime = now;
    sendTelemetryFrame();
  }
}
