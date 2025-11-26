/*
  Autonomous Snowplow – Bare-Metal Final Controller
  Team Violet – SYSC 4805 (Fall 2025), Carleton University

  Team Members:
    - Adel Jaber       - 101228596
    - Uchenna Obikwelu - 101241887
    - Chanwoo Oh       - 101118334
    - Varrahan Uthayan - 101229572

  High-level behaviour:
    - The robot continuously cruises forward using a timed "cruise pattern"
      (long straight segments followed by small / medium / large turns).
    - Line sensors have the highest priority:
        If any of the 6 line sensors detect the black boundary tape,
        the robot immediately:
          1) Stops,
          2) Backs up,
          3) Turns right,
          4) Then resumes the cruise pattern.
    - Obstacle detection has second priority:
        3 ultrasonic sensors (front, left, right) are filtered with a
        median + hit-counter approach to ignore noise.
        If an obstacle is repeatedly detected within OBSTACLE_CM:
          1) The robot stops,
          2) Backs up briefly,
          3) Turns away from the obstacle,
          4) Then resumes cruise after a short grace period.
    - Cruise pattern has the lowest priority:
        It only runs when there is no line and no confirmed obstacle.

  This is the FINAL bare-metal code used on the robot for the demo.
*/

//////////////////// TUNE VALUES ////////////////////
// Base forward drive speed (PWM 0–255)
const int DRIVE_SPEED   = 100;     // forward speed (you can lower to be safe)
// Speed used for in-place turns
const int TURN_SPEED    = 250;     // spin speed

// How long to back up after a LINE hit (ms)
const int BACKUP_MS     = 500;     // backup duration after line/obstacle
// How long to back up after an OBSTACLE (shorter than line backup)
const int BACKUP_OBS_MS = 220; 

// How long to turn during a line/obstacle avoidance manoeuvre (ms)
const int TURN_TIME_MS  = 1000;    // NOT used for cruise, only for line/obstacle

// Timestamp of the last obstacle avoidance event
unsigned long lastObstacleTime = 0;
// After an obstacle, we drive straight for this window (ms)
// to avoid turning again immediately on the same object
const unsigned long OBSTACLE_GRACE_MS = 2000; // Don't do cruise turns for 2 seconds after obstacle

// Line sensor thresholds (calibrated from measurements)
// Left side sensors: pins A3..A5
const int LS_THRESHOLD = 720;      // left side threshold  (A3..A5)
// Right side sensors: pins A0..A2
const int RS_THRESHOLD = 930;      // right side threshold (A0..A2)

// Ultrasonic tuning parameters
// We consider something "close" if distance <= OBSTACLE_CM
const int OBSTACLE_CM       = 7;   // consider "close" if <= this
const int MIN_VALID_CM      = 3;   // ignore 0–2 cm as nonsense
const int MAX_VALID_CM      = 150; // ignore crazy far echoes

// To confirm an obstacle, it must be seen this many loops in a row
const int REQUIRED_HITS     = 3;   // must be close this many loops in a row

// Cruise pattern timing
// Straight driving time before performing a cruise turn (ms)
const unsigned long CRUISE_STRAIGHT_MS = 14000; // straight duration before each turn

// Turn durations for cruise pattern (ms) – all quite short
// These correspond to "small", "medium", and "large" turns.
// They are time-based, not angle-based, but roughly scale with angle.
const unsigned long CRUISE_TURN_SMALL_MS  = 500;
const unsigned long CRUISE_TURN_MED_MS    = 800;
const unsigned long CRUISE_TURN_LARGE_MS  = 1100;

//////////////////// MOTOR PINS ////////////////////
// Direction pins for the 4 motors (two per side)
const int MOTOR_DIR_PINS[4] = {22, 24, 26, 30};
// PWM pins for speed control
const int MOTOR_PWM_PINS[4] = {4, 5, 6, 7};

// Indices for left and right motors in the arrays above
const int LEFT_IDX[2]  = {0,1};
const int RIGHT_IDX[2] = {2,3};

//////////////////// ULTRASONIC PINS ////////////////////
// FRONT ultrasonic sensor
#define F_TRIG 50
#define F_ECHO 52
// LEFT ultrasonic sensor
#define L_TRIG 40
#define L_ECHO 42
// RIGHT ultrasonic sensor
#define R_TRIG 45
#define R_ECHO 47

//////////////////// SENSOR STRUCT ////////////////////
// Line sensor structure: stores pin, last raw reading, and threshold result.
// We use the "old style": triggered = (raw >= threshold)
struct Sensor {
  int pin;        // analog pin used by this sensor
  int raw;        // latest raw ADC value
  bool triggered; // true if above threshold (i.e., black line detected)
};

// 3 right-side line sensors: A0, A1, A2
Sensor RS[3] = {{A0,0,false}, {A1,0,false}, {A2,0,false}};
// 3 left-side line sensors: A3, A4, A5
Sensor LS[3] = {{A3,0,false}, {A4,0,false}, {A5,0,false}};

//////////////////// CRUISE PATTERN STATE ////////////////////
// cruiseStep cycles through 0..5:
//   0 = small left turn
//   1 = medium left turn
//   2 = large left turn
//   3 = small right turn
//   4 = medium right turn
//   5 = large right turn
int cruiseStep = 0;

// true  => currently executing a timed cruise turn
// false => currently in a straight-driving segment
bool cruiseInTurn = false;

// Timestamp when the current cruise state (straight or turn) started
unsigned long cruiseStateStart = 0;

//////////////////// ULTRASONIC STATE (HYSTERESIS) ////////////////////
// These counters implement simple "hit hysteresis":
// A sensor must report "close" several times in a row before we treat it
// as a real obstacle (to filter out noise/spikes).
int frontHits = 0;
int leftHits  = 0;
int rightHits = 0;

//////////////////// MOTOR FUNCTIONS ////////////////////

// Safely stop all 4 motors by setting PWM to 0
void stopMotors(){
  for(int i = 0; i < 4; i++){
    analogWrite(MOTOR_PWM_PINS[i], 0);
  }
}

// Drive forward with the same speed on all 4 motors
void driveForward(int speed){
  // Set both left motors to forward
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], HIGH);
  // Set both right motors to forward
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], HIGH);

  // Apply PWM speed to all motors
  for(int i = 0; i < 4; i++){
    analogWrite(MOTOR_PWM_PINS[i], speed);
  }
}

// Forward with different left/right speeds.
// This allows gentle arcs if we ever need it.
void driveForwardBias(int leftSpeed, int rightSpeed){
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], HIGH);

  analogWrite(MOTOR_PWM_PINS[LEFT_IDX[0]], leftSpeed);
  analogWrite(MOTOR_PWM_PINS[LEFT_IDX[1]], leftSpeed);
  analogWrite(MOTOR_PWM_PINS[RIGHT_IDX[0]], rightSpeed);
  analogWrite(MOTOR_PWM_PINS[RIGHT_IDX[1]], rightSpeed);
}

// Drive backward with the same speed on all 4 motors
void driveBackward(int speed){
  // Reverse direction on both sides
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], LOW);

  for(int i = 0; i < 4; i++){
    analogWrite(MOTOR_PWM_PINS[i], speed);
  }
}

// Turn right in place (no skidding pattern):
//   Left wheels forward, right wheels backward at TURN_SPEED.
void turnRight(){
  // First stop any motion to avoid abrupt direction changes
  stopMotors();  

  // Left side forward
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], HIGH);
  // Right side backward
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], LOW);

  for(int i = 0; i < 4; i++){
    analogWrite(MOTOR_PWM_PINS[i], TURN_SPEED);
  }
}

// Turn left in place (mirror of turnRight):
//   Left wheels backward, right wheels forward at TURN_SPEED.
void turnLeft(){
  stopMotors();  

  // Left side backward
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], LOW);
  // Right side forward
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], HIGH);

  for(int i = 0; i < 4; i++){
    analogWrite(MOTOR_PWM_PINS[i], TURN_SPEED);
  }
}

//////////////////// LINE SENSOR FUNCTIONS ////////////////////

// Read an analog sensor value.
// On Arduino Due this is already 12-bit.
int readSensor(int pin){
#if defined(ARDUINO_SAM_DUE)
  return analogRead(pin);      // 12-bit on Due
#else
  // On other boards (10-bit), shift left 2 bits to behave like 12-bit.
  return analogRead(pin) << 2; // scale 10-bit → 12-bit style
#endif
}

// Update all 6 line sensors (3 left, 3 right).
// Each sensor sets its "triggered" flag based on its side's threshold.
void updateLineSensors(){
  for(int i = 0; i < 3; i++){
    // Read raw values
    RS[i].raw = readSensor(RS[i].pin);
    LS[i].raw = readSensor(LS[i].pin);

    // OLD SIMPLE STYLE: per-side threshold, single boolean
    RS[i].triggered = (RS[i].raw >= RS_THRESHOLD);
    LS[i].triggered = (LS[i].raw >= LS_THRESHOLD);
  }
}

// Line detection: if ANY of the 6 sensors reports "black",
// we treat it as crossing the boundary line.
bool lineDetected(){
  for (int i = 0; i < 3; i++) {
    if (RS[i].triggered || LS[i].triggered) {
      // Optional debug output to Serial
      Serial.print("LINE DETECTED | RS[");
      Serial.print(i);
      Serial.print("]=");
      Serial.print(RS[i].raw);
      Serial.print("  LS[");
      Serial.print(i);
      Serial.print("]=");
      Serial.println(LS[i].raw);
      return true;
    }
  }
  return false;
}

//////////////////// ULTRASONIC FUNCTIONS ////////////////////

// Single raw distance measurement from one ultrasonic sensor (in cm).
long rawUltrasonicCM(int trigPin, int echoPin){
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  // 8 ms timeout – we do not wait forever for an echo
  long duration = pulseIn(echoPin, HIGH, 8000); // shorter timeout
  if (duration == 0) return 999;                 // no echo → treat as "no obstacle"

  long cm = duration / 29 / 2;
  return cm;
}

// Median of 3 back-to-back reads to kill spikes.
// Any value outside [MIN_VALID_CM, MAX_VALID_CM] is treated as "no obstacle".
long filteredUltrasonicCM(int trigPin, int echoPin){
  long a = rawUltrasonicCM(trigPin, echoPin);
  long b = rawUltrasonicCM(trigPin, echoPin);
  long c = rawUltrasonicCM(trigPin, echoPin);

  // Sort a, b, c so that b becomes the median
  if (a > b) { long t=a; a=b; b=t; }
  if (b > c) { long t=b; b=c; c=t; }
  if (a > b) { long t=a; a=b; b=t; }

  long m = b;

  // Filter out unrealistic readings
  if (m < MIN_VALID_CM || m > MAX_VALID_CM) return 999;
  return m;
}

// Decide which side has a confirmed obstacle.
// Return codes:
//   0 = none
//   1 = front
//   2 = left
//   3 = right
int obstacleSideDetected(){
  static long dFront = 999, dLeft = 999, dRight = 999;
  static int whichSensor = 0;

  // We rotate which sensor is refreshed each loop.
  // This spreads out ultrasonic activity and reduces interference.
  if (whichSensor == 0) {
    dFront = filteredUltrasonicCM(F_TRIG, F_ECHO);
  } else if (whichSensor == 1) {
    dLeft = filteredUltrasonicCM(L_TRIG, L_ECHO);
  } else { // 2
    dRight = filteredUltrasonicCM(R_TRIG, R_ECHO);
  }
  whichSensor = (whichSensor + 1) % 3;

  bool frontClose = (dFront <= OBSTACLE_CM);
  bool leftClose  = (dLeft  <= OBSTACLE_CM);
  bool rightClose = (dRight <= OBSTACLE_CM);

  // Update "hits" counters to enforce hysteresis
  frontHits = frontClose ? frontHits + 1 : 0;
  leftHits  = leftClose  ? leftHits  + 1 : 0;
  rightHits = rightClose ? rightHits + 1 : 0;

  bool frontSure = (frontHits >= REQUIRED_HITS);
  bool leftSure  = (leftHits  >= REQUIRED_HITS);
  bool rightSure = (rightHits >= REQUIRED_HITS);

  // Debug output for tuning
  Serial.print("OBST RAW: F=");
  Serial.print(dFront);
  Serial.print(" L=");
  Serial.print(dLeft);
  Serial.print(" R=");
  Serial.print(dRight);
  Serial.print("  hits(F/L/R)=");
  Serial.print(frontHits);
  Serial.print("/");
  Serial.print(leftHits);
  Serial.print("/");
  Serial.println(rightHits);

  int side = 0;

  // Decide which side to treat as the obstacle direction:
  if (leftSure && !rightSure) {
    side = 2; // LEFT obstacle
  } else if (rightSure && !leftSure) {
    side = 3; // RIGHT obstacle
  } else if (frontSure || (leftSure && rightSure)) {
    side = 1; // FRONT/both → treat as front
  }

  // Once an obstacle is confirmed, reset the hit counters
  if (side != 0) {
    frontHits = leftHits = rightHits = 0;
  }

  return side;
}

//////////////////// CRUISE PATTERN LOGIC ////////////////////
// We use 6 steps in the cruise pattern:
//  0,1,2 = left turns (small, medium, large)
//  3,4,5 = right turns (small, medium, large)

// Map each cruiseStep to its corresponding turn duration.
unsigned long getCruiseTurnDuration(int step){
  switch(step) {
    case 0: return CRUISE_TURN_SMALL_MS;  // L small
    case 1: return CRUISE_TURN_MED_MS;    // L med
    case 2: return CRUISE_TURN_LARGE_MS;  // L large
    case 3: return CRUISE_TURN_SMALL_MS;  // R small
    case 4: return CRUISE_TURN_MED_MS;    // R med
    case 5: return CRUISE_TURN_LARGE_MS;  // R large
  }
  // Fallback (should not happen)
  return CRUISE_TURN_SMALL_MS;
}

// Physically apply the cruise turn for the given step.
// Left for 0–2, right for 3–5.
void applyCruiseTurn(int step){
  if (step <= 2) {
    // 0,1,2 = LEFT turns
    turnLeft();
  } else {
    // 3,4,5 = RIGHT turns
    turnRight();
  }
}

// Cruise pattern state machine:
//  - When cruiseInTurn == false: drive straight until CRUISE_STRAIGHT_MS
//  - When cruiseInTurn == true:  perform the scheduled turn for its duration
void doCruisePattern(){
  unsigned long now = millis();

  if (cruiseInTurn) {
    // Currently turning
    unsigned long turnDur = getCruiseTurnDuration(cruiseStep);
    applyCruiseTurn(cruiseStep);

    // Turn finished -> go back to straight driving and advance to next step
    if (now - cruiseStateStart >= turnDur) {
      cruiseInTurn = false;
      cruiseStateStart = now;
      cruiseStep = (cruiseStep + 1) % 6;  // loop through 0..5
      stopMotors();
    }
  } else {
    // Currently in straight driving segment
    driveForward(DRIVE_SPEED);

    // After enough time, we enter a turn phase
    if (now - cruiseStateStart >= CRUISE_STRAIGHT_MS) {
      cruiseInTurn = true;
      cruiseStateStart = now;
    }
  }
}

//////////////////// SETUP & LOOP ////////////////////

void setup(){
  Serial.begin(115200);
  delay(500);

  // Configure motor pins
  for(int i = 0; i < 4; i++){
    pinMode(MOTOR_DIR_PINS[i], OUTPUT);
    pinMode(MOTOR_PWM_PINS[i], OUTPUT);
  }
  stopMotors();

  // Configure line sensor pins
  for(int i = 0; i < 3; i++){
    pinMode(RS[i].pin, INPUT);
    pinMode(LS[i].pin, INPUT);
  }

  // Configure ultrasonic pins
  pinMode(F_TRIG, OUTPUT);
  pinMode(F_ECHO, INPUT);
  pinMode(L_TRIG, OUTPUT);
  pinMode(L_ECHO, INPUT);
  pinMode(R_TRIG, OUTPUT);
  pinMode(R_ECHO, INPUT);

  // Initialize cruise timing
  cruiseStateStart = millis();

  Serial.println("READY: snowplow – bare-metal controller (line-first + 3 ultrasonics + cruise pattern)");
  delay(2000);
}

void loop(){
  // 1) Always update line sensors first
  updateLineSensors();

  // 2) HIGHEST PRIORITY: line safety
  if (lineDetected()){
    Serial.println(">>> LINE HIT ACTION <<<");

    // Stop and give motors time to settle
    stopMotors();
    delay(150);

    // Back up away from the boundary
    driveBackward(140);
    delay(BACKUP_MS);

    stopMotors();
    delay(180);

    // Turn right away from the line
    // (we keep the same cruiseStep, so the pattern is not reset)
    turnRight();
    delay(TURN_TIME_MS);

    stopMotors();
    delay(220);

    // Reset cruise timing but DO NOT reset cruiseStep
    cruiseInTurn = false;
    cruiseStateStart = millis();
  }
  else {
    // 3) SECOND PRIORITY: obstacle avoidance
    int obs = obstacleSideDetected();
    if (obs != 0){
      Serial.println(">>> OBSTACLE AVOID <<<");
      stopMotors();
      delay(50);

      // Shorter backup for obstacles (to reduce risk of hitting boxes behind)
      driveBackward(140);
      delay(BACKUP_OBS_MS);

      stopMotors();
      delay(180);

      // Turn away from the obstacle:
      //   obs == 2 → left obstacle → turn right
      //   obs == 3 → right obstacle → turn left
      //   obs == 1 → front / both → default right turn
      if (obs == 2) {
        turnRight();
      } else if (obs == 3) {
        turnLeft();
      } else {
        turnRight();
      }
      delay(TURN_TIME_MS);

      stopMotors();
      delay(220);

      // Remember when we last avoided an obstacle
      // and restart cruise timing (without resetting cruiseStep)
      lastObstacleTime = millis();
      cruiseInTurn = false;
      cruiseStateStart = millis();
    }
    else {
      // 4) LOWEST PRIORITY: cruise pattern
      // If we recently avoided an obstacle, drive straight for a grace period
      // to avoid turning again on the same object.
      if (millis() - lastObstacleTime > OBSTACLE_GRACE_MS) {
        // Normal cruise = timed straight + turn cycle
        doCruisePattern();
      } else {
        // Grace period: just drive straight
        driveForward(DRIVE_SPEED);
      }
    }
  }

  // Small delay to keep the main loop stable and serial readable
  delay(20);
}
