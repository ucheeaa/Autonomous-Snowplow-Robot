/*
 * Autonomous Snowplow Robot
 *
 * Arduino-based control software for an autonomous snowplow robot.
 * The robot navigates inside a taped boundary, detects black boundary lines,
 * avoids close-range obstacles, and drives forward to push simulated snow cubes.
 *
 * Hardware:
 * - 4 DC motors controlled using direction and PWM pins
 * - 6 analog line sensors
 * - 2 ultrasonic sensors: front and left
 *
 * Behavior:
 * - Boundary detection has highest priority.
 * - When a line is detected, the robot stops, reverses, turns, and resumes motion.
 * - Obstacle detection is enabled only after the robot has entered the arena.
 * - A short delay after boundary detection helps prevent false obstacle triggers.
 */

const int DRIVE_SPEED = 100;
const int TURN_SPEED = 140;

const int BACKUP_MS_LINE = 550;
const int TURN_TIME_LINE = 850;

const int BACKUP_MS_OBS = 350;
const int TURN_TIME_OBS = 650;

const int RS_THRESHOLD = 850;
const int LS_THRESHOLD = 720;

const int OBSTACLE_DISTANCE_CM = 6;
const unsigned long OBSTACLE_ENABLE_DELAY_MS = 1000;

const int MOTOR_DIR_PINS[4] = {22, 24, 26, 30};
const int MOTOR_PWM_PINS[4] = {4, 5, 6, 7};

const int LEFT_IDX[2] = {0, 1};
const int RIGHT_IDX[2] = {2, 3};

#define F_TRIG 50
#define F_ECHO 52
#define L_TRIG 40
#define L_ECHO 42

struct Sensor {
  int pin;
  int raw;
  bool triggered;
};

Sensor RS[3] = {{A0, 0, false}, {A1, 0, false}, {A2, 0, false}};
Sensor LS[3] = {{A3, 0, false}, {A4, 0, false}, {A5, 0, false}};

bool anyLineSeen = false;
unsigned long lastLineTimeMs = 0;

void stopMotors() {
  for (int i = 0; i < 4; i++) {
    analogWrite(MOTOR_PWM_PINS[i], 0);
  }
}

void driveForward(int speed) {
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], HIGH);

  for (int i = 0; i < 4; i++) {
    analogWrite(MOTOR_PWM_PINS[i], speed);
  }
}

void driveBackward(int speed) {
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], LOW);

  for (int i = 0; i < 4; i++) {
    analogWrite(MOTOR_PWM_PINS[i], speed);
  }
}

void turnRight() {
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], LOW);

  for (int i = 0; i < 4; i++) {
    analogWrite(MOTOR_PWM_PINS[i], TURN_SPEED);
  }
}

int readSensor(int pin) {
#if defined(ARDUINO_SAM_DUE)
  return analogRead(pin);
#else
  return analogRead(pin) << 2;
#endif
}

void updateLineSensors() {
  for (int i = 0; i < 3; i++) {
    RS[i].raw = readSensor(RS[i].pin);
    LS[i].raw = readSensor(LS[i].pin);

    RS[i].triggered = (RS[i].raw >= RS_THRESHOLD);
    LS[i].triggered = (LS[i].raw >= LS_THRESHOLD);
  }
}

bool isLineDetected() {
  for (int i = 0; i < 3; i++) {
    if (RS[i].triggered || LS[i].triggered) {
      return true;
    }
  }

  return false;
}

long readUltrasonicCM(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000);

  if (duration == 0) {
    return 999;
  }

  return duration / 29 / 2;
}

bool isObstacleDetected() {
  long frontDistance = readUltrasonicCM(F_TRIG, F_ECHO);
  long leftDistance = readUltrasonicCM(L_TRIG, L_ECHO);

  bool frontClose = frontDistance > 0 && frontDistance <= OBSTACLE_DISTANCE_CM;
  bool leftClose = leftDistance > 0 && leftDistance <= OBSTACLE_DISTANCE_CM;

  if (frontClose) {
    Serial.print("Front obstacle detected at ");
    Serial.print(frontDistance);
    Serial.println(" cm");
    return true;
  }

  if (leftClose) {
    Serial.print("Left obstacle detected at ");
    Serial.print(leftDistance);
    Serial.println(" cm");
    return true;
  }

  return false;
}

void handleLineHit() {
  Serial.println("Boundary line detected");

  anyLineSeen = true;
  lastLineTimeMs = millis();

  stopMotors();
  delay(50);

  driveBackward(140);
  delay(BACKUP_MS_LINE);

  stopMotors();
  delay(80);

  turnRight();
  delay(TURN_TIME_LINE);

  stopMotors();
  delay(120);
}

void handleObstacle() {
  Serial.println("Obstacle avoidance triggered");

  stopMotors();
  delay(40);

  driveBackward(140);
  delay(BACKUP_MS_OBS);

  stopMotors();
  delay(60);

  turnRight();
  delay(TURN_TIME_OBS);

  stopMotors();
  delay(100);
}

void setup() {
  Serial.begin(115200);
  delay(500);

  for (int i = 0; i < 4; i++) {
    pinMode(MOTOR_DIR_PINS[i], OUTPUT);
    pinMode(MOTOR_PWM_PINS[i], OUTPUT);
  }

  stopMotors();

  for (int i = 0; i < 3; i++) {
    pinMode(RS[i].pin, INPUT);
    pinMode(LS[i].pin, INPUT);
  }

  pinMode(F_TRIG, OUTPUT);
  pinMode(F_ECHO, INPUT);
  pinMode(L_TRIG, OUTPUT);
  pinMode(L_ECHO, INPUT);

  Serial.println("Autonomous snowplow ready. Starting in 2 seconds...");
  delay(2000);
}

void loop() {
  updateLineSensors();

  unsigned long currentTimeMs = millis();

  if (isLineDetected()) {
    handleLineHit();
    return;
  }

  bool obstaclesAllowed =
      anyLineSeen &&
      (currentTimeMs - lastLineTimeMs) > OBSTACLE_ENABLE_DELAY_MS;

  if (obstaclesAllowed && isObstacleDetected()) {
    handleObstacle();
  } else {
    driveForward(DRIVE_SPEED);
  }

  delay(5);
}