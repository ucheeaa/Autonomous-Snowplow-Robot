/*
  SNOWPLOW FINAL:
  - Smart line detection (separate thresholds L/R)
  - 3 ultrasonics: FRONT, LEFT, RIGHT (median + hysteresis)
  - Cruise pattern:
      * Straight for CRUISE_STRAIGHT_MS, then one turn from a 6-step cycle:
        L-small, L-med, L-big, R-small, R-med, R-big
      * Pattern DOES NOT reset on line/obstacle → less corner hugging
  - Obstacle-aware turn:
      * Left obstacle → turn right
      * Right obstacle → turn left
      * Front/both → turn right (default)
*/

<<<<<<< HEAD
//////////////////// TUNE VALUES ////////////////////
const int DRIVE_SPEED   = 100;     // forward speed (you can lower to be safe)
const int TURN_SPEED    = 250;     // spin speed
const int BACKUP_MS     = 500;     // backup duration after line/obstacle
const int TURN_TIME_MS  = 1000;    // NOT used for cruise, only for line/obstacle
=======
//////////////////// USER TUNING ////////////////////
// --- Line sensing (your sensors read HIGH on black) ---
const bool INVERT_POLARITY = true;
const int  BASELINE        = 650;   // white level
const int  TRIP_DELTA      = 275;   // baseline + 275 ≈ 925 threshold
const int  HYSTERESIS      = 80;
const int  PRE_MARGIN      = 120;   // slow before threshold
const float EMA_ALPHA      = 0.35f; // smoothing 0..1
const int WDT_TIMEOUT      = 1280;   // 5 second watchdog timer
>>>>>>> cf88b9933fde769efab8f5e1acab6d47da396ded

unsigned long lastObstacleTime = 0;
const unsigned long OBSTACLE_GRACE_MS = 2000; // Don't do cruise turns for 2 seconds after obstacle

// Line thresholds (from your measurements)
const int LS_THRESHOLD = 780;      // left side threshold  (A3..A5)
const int RS_THRESHOLD = 930;      // right side threshold (A0..A2)

// Ultrasonic tuning
const int OBSTACLE_CM       = 6;  // consider "close" if <= this
const int MIN_VALID_CM      = 3;   // ignore 0–2 cm as nonsense
const int MAX_VALID_CM      = 150; // ignore crazy far echoes
const int REQUIRED_HITS     = 3;   // must be close this many loops in a row

// Cruise pattern timing
const unsigned long CRUISE_STRAIGHT_MS = 13000; // straight duration before each turn

// Turn durations for cruise pattern (ms) – all quite short
const unsigned long CRUISE_TURN_SMALL_MS  = 500;
const unsigned long CRUISE_TURN_MED_MS    = 800;
const unsigned long CRUISE_TURN_LARGE_MS  = 1100;

//////////////////// MOTOR PINS ////////////////////
const int MOTOR_DIR_PINS[4] = {22, 24, 26, 30};
const int MOTOR_PWM_PINS[4] = {4, 5, 6, 7};
const int LEFT_IDX[2]  = {0,1};
const int RIGHT_IDX[2] = {2,3};

//////////////////// ULTRASONIC PINS ////////////////////
// FRONT ultrasonic
#define F_TRIG 50
#define F_ECHO 52
// LEFT ultrasonic
#define L_TRIG 40
#define L_ECHO 42
// RIGHT ultrasonic
#define R_TRIG 45
#define R_ECHO 47

//////////////////// SENSOR STRUCT ////////////////////
// USE THE OLD STYLE: triggered = (raw >= threshold)
struct Sensor {
  int pin;
  int raw;
  bool triggered;
};

Sensor RS[3] = {{A0,0,false}, {A1,0,false}, {A2,0,false}};
Sensor LS[3] = {{A3,0,false}, {A4,0,false}, {A5,0,false}};

//////////////////// CRUISE PATTERN STATE ////////////////////
// cruiseStep: 0..5
// 0 = L-small, 1 = L-med, 2 = L-large, 3 = R-small, 4 = R-med, 5 = R-large
int cruiseStep = 0;
bool cruiseInTurn = false;
unsigned long cruiseStateStart = 0;

//////////////////// ULTRASONIC STATE (HYSTERESIS) ////////////////////
int frontHits = 0;
int leftHits  = 0;
int rightHits = 0;

//////////////////// MOTOR FUNCTIONS ////////////////////

void stopMotors(){
  for(int i = 0; i < 4; i++){
    analogWrite(MOTOR_PWM_PINS[i], 0);
  }
}

void driveForward(int speed){
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], HIGH);

  for(int i = 0; i < 4; i++){
    analogWrite(MOTOR_PWM_PINS[i], speed);
  }
}

// Forward with different left/right speeds (gentle arcs if you want later)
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

void driveBackward(int speed){
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], LOW);

  for(int i = 0; i < 4; i++){
    analogWrite(MOTOR_PWM_PINS[i], speed);
  }
}

// Turn right in place - NO SKIDDING
void turnRight(){
  stopMotors();  

  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], LOW);

  for(int i = 0; i < 4; i++){
    analogWrite(MOTOR_PWM_PINS[i], TURN_SPEED);
  }
}

// Turn left in place - NO SKIDDING
void turnLeft(){
  stopMotors();  

  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], HIGH);

  for(int i = 0; i < 4; i++){
    analogWrite(MOTOR_PWM_PINS[i], TURN_SPEED);
  }
}

//////////////////// LINE SENSOR FUNCTIONS ////////////////////

int readSensor(int pin){
#if defined(ARDUINO_SAM_DUE)
  return analogRead(pin);      // 12-bit on Due
#else
  return analogRead(pin) << 2; // scale 10-bit → 12-bit style
#endif
}

void updateLineSensors(){
  for(int i = 0; i < 3; i++){
    RS[i].raw = readSensor(RS[i].pin);
    LS[i].raw = readSensor(LS[i].pin);

    // OLD SIMPLE STYLE: per-side threshold, single boolean
    RS[i].triggered = (RS[i].raw >= RS_THRESHOLD);
    LS[i].triggered = (LS[i].raw >= LS_THRESHOLD);
  }
}

// OLD SIMPLE LINE DETECTION: any sensor sees black → line
bool lineDetected(){
  for (int i = 0; i < 3; i++) {
    if (RS[i].triggered || LS[i].triggered) {
      // Optional debug:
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

long rawUltrasonicCM(int trigPin, int echoPin){
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 8000); // shorter timeout
  if (duration == 0) return 999;                 // no echo

  long cm = duration / 29 / 2;
  return cm;
}

// median of 3 reads to kill spikes
long filteredUltrasonicCM(int trigPin, int echoPin){
  long a = rawUltrasonicCM(trigPin, echoPin);
  long b = rawUltrasonicCM(trigPin, echoPin);
  long c = rawUltrasonicCM(trigPin, echoPin);

  if (a > b) { long t=a; a=b; b=t; }
  if (b > c) { long t=b; b=c; c=t; }
  if (a > b) { long t=a; a=b; b=t; }

  long m = b;

  if (m < MIN_VALID_CM || m > MAX_VALID_CM) return 999;
  return m;
}

// 0 = none, 1 = front, 2 = left, 3 = right
int obstacleSideDetected(){
  static long dFront = 999, dLeft = 999, dRight = 999;
  static int whichSensor = 0;

  // Rotate which sensor we refresh each loop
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

  frontHits = frontClose ? frontHits + 1 : 0;
  leftHits  = leftClose  ? leftHits  + 1 : 0;
  rightHits = rightClose ? rightHits + 1 : 0;

  bool frontSure = (frontHits >= REQUIRED_HITS);
  bool leftSure  = (leftHits  >= REQUIRED_HITS);
  bool rightSure = (rightHits >= REQUIRED_HITS);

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

  if (leftSure && !rightSure) {
    side = 2; // LEFT obstacle
  } else if (rightSure && !leftSure) {
    side = 3; // RIGHT obstacle
  } else if (frontSure || (leftSure && rightSure)) {
    side = 1; // FRONT/both → treat as front
  }

  if (side != 0) {
    frontHits = leftHits = rightHits = 0;
  }

  return side;
}

//////////////////// CRUISE PATTERN LOGIC ////////////////////
// We’ll use 6 steps now: 0..5
// 0,1,2 = left turns (small, med, large)
// 3,4,5 = right turns (small, med, large)

unsigned long getCruiseTurnDuration(int step){
  switch(step) {
    case 0: return CRUISE_TURN_SMALL_MS;  // L small
    case 1: return CRUISE_TURN_MED_MS;    // L med
    case 2: return CRUISE_TURN_LARGE_MS;  // L large
    case 3: return CRUISE_TURN_SMALL_MS;  // R small
    case 4: return CRUISE_TURN_MED_MS;    // R med
    case 5: return CRUISE_TURN_LARGE_MS;  // R large
  }
  return CRUISE_TURN_SMALL_MS;
}

void applyCruiseTurn(int step){
  if (step <= 2) {
    // 0,1,2 = LEFT turns
    turnLeft();
  } else {
    // 3,4,5 = RIGHT turns
    turnRight();
  }
}

void doCruisePattern(){
  unsigned long now = millis();

  if (cruiseInTurn) {
    unsigned long turnDur = getCruiseTurnDuration(cruiseStep);
    applyCruiseTurn(cruiseStep);

    if (now - cruiseStateStart >= turnDur) {
      cruiseInTurn = false;
      cruiseStateStart = now;
      cruiseStep = (cruiseStep + 1) % 6;
      stopMotors();
    }
  } else {
    driveForward(DRIVE_SPEED);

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

  for(int i = 0; i < 4; i++){
    pinMode(MOTOR_DIR_PINS[i], OUTPUT);
    pinMode(MOTOR_PWM_PINS[i], OUTPUT);
  }
  stopMotors();

  for(int i = 0; i < 3; i++){
    pinMode(RS[i].pin, INPUT);
    pinMode(LS[i].pin, INPUT);
  }

  pinMode(F_TRIG, OUTPUT);
  pinMode(F_ECHO, INPUT);
  pinMode(L_TRIG, OUTPUT);
  pinMode(L_ECHO, INPUT);
  pinMode(R_TRIG, OUTPUT);
  pinMode(R_ECHO, INPUT);

<<<<<<< HEAD
  cruiseStateStart = millis();

  Serial.println("READY: snowplow – old line detection + 3 ultrasonics + cruise pattern");
  delay(2000);
}

void loop(){
  updateLineSensors();

  if (lineDetected()){
    Serial.println(">>> LINE HIT ACTION <<<");
    stopMotors();
    delay(150);

    driveBackward(140);
    delay(BACKUP_MS);

    stopMotors();
    delay(180);

    // after line, we still use same cruiseStep (NO reset)
    turnRight();  // basic right turn away from line
    delay(TURN_TIME_MS);

    stopMotors();
    delay(220);

    cruiseInTurn = false;
    cruiseStateStart = millis();
=======
  // Watchdog timer
  WDT->WDT_MR = WDT_MR_WDRSTEN | WDT_MR_WDV(WDT_TIMEOUT) | WDT_MR_WDD(WDT_TIMEOUT);

  Serial.println(F("[Boustro] Cruise -> stop on black -> back -> U-turn -> push -> cruise"));
  Serial.print(F("[PULSES_90]=")); Serial.print(PULSES_90);
  Serial.print(F("  TURN_DUTY%=")); Serial.println(TURN_DUTY);
}

void loop(){
  
  // Reset the WDT
  WDT->WDT_CR = WDT_CR_KEY_PASSWD | WDT_CR_WDRSTT;
  
  // emergency stop
  if (Serial.available()){
    char c = Serial.read();
    if (c=='x' || c=='X'){ stopMotors(); while(1){} }
>>>>>>> cf88b9933fde769efab8f5e1acab6d47da396ded
  }
  else {
    int obs = obstacleSideDetected();
    if (obs != 0){
      Serial.println(">>> OBSTACLE AVOID <<<");
      stopMotors();
      delay(50);

      driveBackward(140);
      delay(BACKUP_MS);

      stopMotors();
      delay(180);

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

      lastObstacleTime = millis();
      cruiseInTurn = false;
      cruiseStateStart = millis();
    }
    else {
      if (millis() - lastObstacleTime > OBSTACLE_GRACE_MS) {
        doCruisePattern();
      } else {
        driveForward(DRIVE_SPEED);
      }
    }
  }

  delay(20);
}