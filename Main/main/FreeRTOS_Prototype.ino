/*
  SNOWPLOW with FreeRTOS:
  - Multi-threaded architecture for better sensor responsiveness
  - Separate tasks for: sensors, ultrasonics, motor control, cruise pattern
  - Thread-safe state management using mutexes and queues
  - Smart line detection with separate L/R thresholds
  - 3 ultrasonics with median filtering and hysteresis
  - Cruise pattern with 6-step cycle
*/

// FreeRTOS Core Headers
#include <FreeRTOS.h>
#include <task.h>
#include <queue.h>
#include <semphr.h>

// Arduino Due standard library
#include <Arduino.h>

//////////////////// TUNE VALUES ////////////////////
const int DRIVE_SPEED   = 100;
const int TURN_SPEED    = 250;
const int BACKUP_MS     = 500;
const int TURN_TIME_MS  = 1000;

const unsigned long OBSTACLE_GRACE_MS = 2000;

// Line thresholds
const int LS_THRESHOLD = 720;
const int RS_THRESHOLD = 930;

// Ultrasonic tuning
const int OBSTACLE_CM       = 6;
const int MIN_VALID_CM      = 3;
const int MAX_VALID_CM      = 150;
const int REQUIRED_HITS     = 3;

// Cruise pattern timing
const unsigned long CRUISE_STRAIGHT_MS = 14000;
const unsigned long CRUISE_TURN_SMALL_MS  = 500;
const unsigned long CRUISE_TURN_MED_MS    = 800;
const unsigned long CRUISE_TURN_LARGE_MS  = 1100;

//////////////////// MOTOR PINS ////////////////////
const int MOTOR_DIR_PINS[4] = {22, 24, 26, 30};
const int MOTOR_PWM_PINS[4] = {4, 5, 6, 7};
const int LEFT_IDX[2]  = {0, 1};
const int RIGHT_IDX[2] = {2, 3};

//////////////////// ULTRASONIC PINS ////////////////////
#define F_TRIG 50
#define F_ECHO 52
#define L_TRIG 40
#define L_ECHO 42
#define R_TRIG 45
#define R_ECHO 47

//////////////////// SENSOR STRUCT ////////////////////
struct Sensor {
  int pin;
  int raw;
  bool triggered;
};

Sensor RS[3] = {{A0, 0, false}, {A1, 0, false}, {A2, 0, false}};
Sensor LS[3] = {{A3, 0, false}, {A4, 0, false}, {A5, 0, false}};

//////////////////// SHARED STATE (Protected by Mutex) ////////////////////
enum RobotState {
  STATE_CRUISE,
  STATE_LINE_AVOID,
  STATE_OBSTACLE_AVOID
};

struct SharedState {
  RobotState currentState;
  bool lineDetected;
  int obstacleDetected;  // 0=none, 1=front, 2=left, 3=right
  int cruiseStep;
  bool cruiseInTurn;
  unsigned long cruiseStateStart;
  unsigned long lastObstacleTime;
} sharedState;

//////////////////// FREERTOS HANDLES ////////////////////
SemaphoreHandle_t stateMutex;
QueueHandle_t motorCommandQueue;

enum MotorCommand {
  CMD_STOP,
  CMD_FORWARD,
  CMD_BACKWARD,
  CMD_TURN_LEFT,
  CMD_TURN_RIGHT
};

struct MotorMsg {
  MotorCommand cmd;
  int param;  // speed or duration
};

//////////////////// MOTOR FUNCTIONS ////////////////////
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

void turnLeft() {
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], HIGH);

  for (int i = 0; i < 4; i++) {
    analogWrite(MOTOR_PWM_PINS[i], TURN_SPEED);
  }
}

//////////////////// LINE SENSOR FUNCTIONS ////////////////////
int readSensor(int pin) {
  return analogRead(pin);  // 12-bit on Due
}

void updateLineSensors() {
  for (int i = 0; i < 3; i++) {
    RS[i].raw = readSensor(RS[i].pin);
    LS[i].raw = readSensor(LS[i].pin);

    RS[i].triggered = (RS[i].raw >= RS_THRESHOLD);
    LS[i].triggered = (LS[i].raw >= LS_THRESHOLD);
  }
}

bool checkLineDetected() {
  for (int i = 0; i < 3; i++) {
    if (RS[i].triggered || LS[i].triggered) {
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
long rawUltrasonicCM(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 8000);
  if (duration == 0) return 999;

  long cm = duration / 29 / 2;
  return cm;
}

long filteredUltrasonicCM(int trigPin, int echoPin) {
  long a = rawUltrasonicCM(trigPin, echoPin);
  long b = rawUltrasonicCM(trigPin, echoPin);
  long c = rawUltrasonicCM(trigPin, echoPin);

  if (a > b) { long t = a; a = b; b = t; }
  if (b > c) { long t = b; b = c; c = t; }
  if (a > b) { long t = a; a = b; b = t; }

  long m = b;

  if (m < MIN_VALID_CM || m > MAX_VALID_CM) return 999;
  return m;
}

//////////////////// CRUISE PATTERN FUNCTIONS ////////////////////
unsigned long getCruiseTurnDuration(int step) {
  switch (step) {
    case 0: return CRUISE_TURN_SMALL_MS;
    case 1: return CRUISE_TURN_MED_MS;
    case 2: return CRUISE_TURN_LARGE_MS;
    case 3: return CRUISE_TURN_SMALL_MS;
    case 4: return CRUISE_TURN_MED_MS;
    case 5: return CRUISE_TURN_LARGE_MS;
  }
  return CRUISE_TURN_SMALL_MS;
}

void applyCruiseTurn(int step) {
  if (step <= 2) {
    turnLeft();
  } else {
    turnRight();
  }
}

//////////////////// FREERTOS TASKS ////////////////////

// Task 1: Line Sensor Reading (High Priority)
static void taskLineSensors(void* pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(50);  // 20 Hz

  while (1) {
    updateLineSensors();
    bool lineFound = checkLineDetected();

    if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
      sharedState.lineDetected = lineFound;
      xSemaphoreGive(stateMutex);
    }

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

// Task 2: Ultrasonic Sensors (Medium Priority)
static void taskUltrasonics(void* pvParameters) {
  static long dFront = 999, dLeft = 999, dRight = 999;
  static int frontHits = 0, leftHits = 0, rightHits = 0;
  int whichSensor = 0;

  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(300);  // 3.3 Hz - Read each sensor ~1 per second

  while (1) {
    // Rotate sensor reading - only one sensor per cycle
    if (whichSensor == 0) {
      dFront = filteredUltrasonicCM(F_TRIG, F_ECHO);
    } else if (whichSensor == 1) {
      dLeft = filteredUltrasonicCM(L_TRIG, L_ECHO);
    } else {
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
      side = 2;  // Left obstacle
      Serial.println(">>> LEFT OBSTACLE DETECTED <<<");
    } else if (rightSure && !leftSure) {
      side = 3;  // Right obstacle
      Serial.println(">>> RIGHT OBSTACLE DETECTED <<<");
    } else if (frontSure || (leftSure && rightSure)) {
      side = 1;  // Front/both obstacle
      Serial.println(">>> FRONT OBSTACLE DETECTED <<<");
    }

    // Update shared state
    if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
      // Only update if we have a new detection OR clear if no obstacle
      if (side != 0) {
        sharedState.obstacleDetected = side;
        // Reset hit counters after setting the obstacle
        frontHits = leftHits = rightHits = 0;
      } else {
        // Only clear obstacle state if no sensors are triggered
        sharedState.obstacleDetected = 0;
      }
      xSemaphoreGive(stateMutex);
    }

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

// Task 3: Motor Control (Highest Priority)
static void taskMotorControl(void* pvParameters) {
  MotorMsg msg;
  MotorMsg currentCmd = {CMD_STOP, 0};

  while (1) {
    // Check for new commands with a timeout
    if (xQueueReceive(motorCommandQueue, &msg, pdMS_TO_TICKS(50))) {
      currentCmd = msg;
      
      switch (currentCmd.cmd) {
        case CMD_STOP:
          stopMotors();
          break;
        case CMD_FORWARD:
          driveForward(currentCmd.param);
          break;
        case CMD_BACKWARD:
          driveBackward(currentCmd.param);
          break;
        case CMD_TURN_LEFT:
          turnLeft();
          break;
        case CMD_TURN_RIGHT:
          turnRight();
          break;
      }
    }
    // If no new command, maintain current motor state
    // This prevents motors from stopping when queue is empty
  }
}

// Task 4: Main Decision Logic
static void taskMainControl(void* pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(20);

  while (1) {
    bool lineDetected = false;
    int obstacleDetected = 0;
    RobotState currentState;

    // Read shared state
    if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
      lineDetected = sharedState.lineDetected;
      obstacleDetected = sharedState.obstacleDetected;
      currentState = sharedState.currentState;
      xSemaphoreGive(stateMutex);
    }

    MotorMsg msg;

    if (lineDetected) {
      Serial.println(">>> LINE HIT ACTION <<<");
      
      msg.cmd = CMD_STOP;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(150));

      msg.cmd = CMD_BACKWARD;
      msg.param = 140;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(BACKUP_MS));

      msg.cmd = CMD_STOP;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(180));

      msg.cmd = CMD_TURN_RIGHT;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(TURN_TIME_MS));

      msg.cmd = CMD_STOP;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(220));

      if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
        sharedState.lineDetected = false;
        sharedState.cruiseInTurn = false;
        sharedState.cruiseStateStart = millis();
        xSemaphoreGive(stateMutex);
      }
    }
    else if (obstacleDetected != 0) {
      Serial.print(">>> OBSTACLE AVOID - Side: ");
      Serial.print(obstacleDetected);
      Serial.println(" <<<");

      msg.cmd = CMD_STOP;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(50));

      msg.cmd = CMD_BACKWARD;
      msg.param = 140;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(BACKUP_MS));

      msg.cmd = CMD_STOP;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(180));

      if (obstacleDetected == 2) {
        Serial.println("Turning RIGHT (away from left obstacle)");
        msg.cmd = CMD_TURN_RIGHT;
      } else if (obstacleDetected == 3) {
        Serial.println("Turning LEFT (away from right obstacle)");
        msg.cmd = CMD_TURN_LEFT;
      } else {
        Serial.println("Turning RIGHT (front/both obstacle)");
        msg.cmd = CMD_TURN_RIGHT;
      }
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(TURN_TIME_MS));

      msg.cmd = CMD_STOP;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(220));

      if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
        sharedState.obstacleDetected = 0;  // Clear the obstacle flag
        sharedState.lastObstacleTime = millis();
        sharedState.cruiseInTurn = false;
        sharedState.cruiseStateStart = millis();
        xSemaphoreGive(stateMutex);
      }
    }
    else {
      // Cruise pattern
      unsigned long now = millis();
      bool inTurn = false;
      int step = 0;
      unsigned long stateStart = 0;
      unsigned long lastObsTime = 0;

      if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
        inTurn = sharedState.cruiseInTurn;
        step = sharedState.cruiseStep;
        stateStart = sharedState.cruiseStateStart;
        lastObsTime = sharedState.lastObstacleTime;
        xSemaphoreGive(stateMutex);
      }

      if (now - lastObsTime > OBSTACLE_GRACE_MS) {
        if (inTurn) {
          unsigned long turnDur = getCruiseTurnDuration(step);
          
          // Send turn command
          if (step <= 2) {
            msg.cmd = CMD_TURN_LEFT;
          } else {
            msg.cmd = CMD_TURN_RIGHT;
          }
          xQueueSend(motorCommandQueue, &msg, 0);

          if (now - stateStart >= turnDur) {
            msg.cmd = CMD_STOP;
            xQueueSend(motorCommandQueue, &msg, 0);

            if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
              sharedState.cruiseInTurn = false;
              sharedState.cruiseStateStart = millis();
              sharedState.cruiseStep = (step + 1) % 6;
              xSemaphoreGive(stateMutex);
            }
          }
        } else {
          msg.cmd = CMD_FORWARD;
          msg.param = DRIVE_SPEED;
          xQueueSend(motorCommandQueue, &msg, 0);

          if (now - stateStart >= CRUISE_STRAIGHT_MS) {
            if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
              sharedState.cruiseInTurn = true;
              sharedState.cruiseStateStart = millis();
              xSemaphoreGive(stateMutex);
            }
          }
        }
      } else {
        msg.cmd = CMD_FORWARD;
        msg.param = DRIVE_SPEED;
        xQueueSend(motorCommandQueue, &msg, 0);
      }
    }

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

//////////////////// SETUP ////////////////////
void setup() {
  Serial.begin(115200);
  delay(500);

  // Initialize motors
  for (int i = 0; i < 4; i++) {
    pinMode(MOTOR_DIR_PINS[i], OUTPUT);
    pinMode(MOTOR_PWM_PINS[i], OUTPUT);
  }
  stopMotors();

  // Initialize sensors
  for (int i = 0; i < 3; i++) {
    pinMode(RS[i].pin, INPUT);
    pinMode(LS[i].pin, INPUT);
  }

  pinMode(F_TRIG, OUTPUT);
  pinMode(F_ECHO, INPUT);
  pinMode(L_TRIG, OUTPUT);
  pinMode(L_ECHO, INPUT);
  pinMode(R_TRIG, OUTPUT);
  pinMode(R_ECHO, INPUT);

  // Initialize shared state
  sharedState.currentState = STATE_CRUISE;
  sharedState.lineDetected = false;
  sharedState.obstacleDetected = 0;
  sharedState.cruiseStep = 0;
  sharedState.cruiseInTurn = false;
  sharedState.cruiseStateStart = millis();
  sharedState.lastObstacleTime = 0;

  // Create mutex
  stateMutex = xSemaphoreCreateMutex();
  
  // Create queue for motor commands
  motorCommandQueue = xQueueCreate(10, sizeof(MotorMsg));

  Serial.println("Creating FreeRTOS tasks...");

  // Create tasks with appropriate priorities
  // Motor has the highest priority to ensure responsive control
  xTaskCreate(taskMotorControl, "Motor", 256, NULL, 4, NULL);      // Highest
  xTaskCreate(taskLineSensors, "LineSens", 256, NULL, 3, NULL);    // High
  xTaskCreate(taskUltrasonics, "Ultrasonic", 512, NULL, 2, NULL);  // Medium
  xTaskCreate(taskMainControl, "Control", 512, NULL, 1, NULL);     // Low - runs infrequently
  Serial.println("READY: Snowplow with FreeRTOS");
  
  // Start scheduler
  vTaskStartScheduler();

  // Should never reach here
  Serial.println("ERROR: Scheduler failed to start!");
  while (1);
}

void loop() {
  // Empty - FreeRTOS tasks handle everything
}
