/*
  SNOWPLOW with FreeRTOS (Proof-of-Concept Controller)

  Architecture overview:
  - Runs on Arduino Due with FreeRTOS.
  - Uses a multi-threaded structure to separate:
      * Line sensor sampling
      * Ultrasonic distance measurement
      * Main decision logic (state machine)
      * Motor control output
  - Shared state (lineDetected, obstacleDetected, cruise pattern) is protected
    with a mutex to avoid race conditions between tasks.
  - Motor commands are sent through a FreeRTOS queue so that only ONE task
    (taskMotorControl) actually writes to the motor pins.

  Behaviour (high level):
  - Line sensors:
      * If any sensor crosses its threshold, we treat it as a boundary line and
        execute a backup + turn sequence.
  - Ultrasonics:
      * Three sensors: front, left, right.
      * Uses median filtering and hit counters (hysteresis) before declaring
        a real obstacle.
      * Obstacle is tagged as:
          1 = front/both, 2 = left, 3 = right.
  - Cruise pattern:
      * Default behaviour is forward motion plus a 6-step turn sequence:
          0,1,2 = left turns (small/med/large)
          3,4,5 = right turns (small/med/large)
      * After handling line or obstacle, the cruise pattern continues from
        its current step rather than resetting.
*/

//////////////////// FreeRTOS + Arduino Includes ////////////////////
#include <FreeRTOS.h>
#include <task.h>
#include <queue.h>
#include <semphr.h>
#include <Arduino.h>

//////////////////// TUNE VALUES ////////////////////
// Forward and turning speeds
const int DRIVE_SPEED   = 100;
const int TURN_SPEED    = 250;

// Durations for basic avoidance maneuvers (ms)
const int BACKUP_MS     = 500;
const int TURN_TIME_MS  = 1000;

// Grace period after an obstacle before we allow cruise turns again
const unsigned long OBSTACLE_GRACE_MS = 2000;

// Line thresholds (from calibration)
// LS = left-side sensors (A3..A5), RS = right-side sensors (A0..A2)
const int LS_THRESHOLD = 720;
const int RS_THRESHOLD = 930;

// Ultrasonic tuning
const int OBSTACLE_CM       = 6;    // "close" if <= this distance
const int MIN_VALID_CM      = 3;    // ignore unrealistically small
const int MAX_VALID_CM      = 150;  // ignore far / noisy readings
const int REQUIRED_HITS     = 3;    // must be close this many cycles in a row

// Cruise pattern timing
const unsigned long CRUISE_STRAIGHT_MS    = 14000;
const unsigned long CRUISE_TURN_SMALL_MS  = 500;
const unsigned long CRUISE_TURN_MED_MS    = 800;
const unsigned long CRUISE_TURN_LARGE_MS  = 1100;

//////////////////// MOTOR PINS ////////////////////
// Motor driver direction pins (4 motors total, 2 per side)
const int MOTOR_DIR_PINS[4] = {22, 24, 26, 30};
// PWM pins for speed control
const int MOTOR_PWM_PINS[4] = {4, 5, 6, 7};

// Indices for left and right motors in the arrays above
// This makes it easier to refer to "all left" or "all right".
const int LEFT_IDX[2]  = {0, 1};
const int RIGHT_IDX[2] = {2, 3};

//////////////////// ULTRASONIC PINS ////////////////////
// 3 HC-SR04-style sensors: front, left, right
#define F_TRIG 50
#define F_ECHO 52
#define L_TRIG 40
#define L_ECHO 42
#define R_TRIG 45
#define R_ECHO 47

//////////////////// SENSOR STRUCT + ARRAYS ////////////////////
// Line sensor representation: raw ADC value + simple threshold flag.
struct Sensor {
  int pin;
  int raw;
  bool triggered;
};

// Right side sensors: A0, A1, A2
Sensor RS[3] = {{A0, 0, false}, {A1, 0, false}, {A2, 0, false}};
// Left side sensors: A3, A4, A5
Sensor LS[3] = {{A3, 0, false}, {A4, 0, false}, {A5, 0, false}};

//////////////////// SHARED STATE (Protected by Mutex) ////////////////////
// High-level robot modes (for clarity – we mostly use flags directly)
enum RobotState {
  STATE_CRUISE,
  STATE_LINE_AVOID,
  STATE_OBSTACLE_AVOID
};

// All shared state that is written/read from multiple tasks goes here.
// Access is always wrapped with stateMutex.
struct SharedState {
  RobotState currentState;

  // From line sensor task
  bool lineDetected;

  // From ultrasonic task: 0=none, 1=front, 2=left, 3=right
  int obstacleDetected;

  // Cruise pattern: which step and timing
  int           cruiseStep;        // 0..5
  bool          cruiseInTurn;      // true while we are in a pattern turn
  unsigned long cruiseStateStart;  // millis() when current cruise phase started

  // For obstacle grace window
  unsigned long lastObstacleTime;
} sharedState;

//////////////////// FREERTOS HANDLES ////////////////////
// Mutex for sharedState
SemaphoreHandle_t stateMutex;

// Queue for motor commands (only motor task actually drives pins)
QueueHandle_t motorCommandQueue;

// Motor command types the control task can send
enum MotorCommand {
  CMD_STOP,
  CMD_FORWARD,
  CMD_BACKWARD,
  CMD_TURN_LEFT,
  CMD_TURN_RIGHT
};

// Message format placed on motorCommandQueue
struct MotorMsg {
  MotorCommand cmd;
  int param;  // speed (for forward/backward) or unused for turn/stop
};

//////////////////// MOTOR HELPER FUNCTIONS (Low-level) ////////////////////
// These functions directly control the pins. Only the Motor task should
// call them (via the command queue).

void stopMotors() {
  for (int i = 0; i < 4; i++) {
    analogWrite(MOTOR_PWM_PINS[i], 0);
  }
}

void driveForward(int speed) {
  // Set directions: both left and right forward
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]],  HIGH);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]],  HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], HIGH);

  // Apply same speed to all motors
  for (int i = 0; i < 4; i++) {
    analogWrite(MOTOR_PWM_PINS[i], speed);
  }
}

void driveBackward(int speed) {
  // Set directions: both left and right backward
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]],  LOW);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]],  LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], LOW);

  for (int i = 0; i < 4; i++) {
    analogWrite(MOTOR_PWM_PINS[i], speed);
  }
}

void turnRight() {
  // Left wheels forward, right wheels backward → rotate in place to the right
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]],  HIGH);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]],  HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], LOW);

  for (int i = 0; i < 4; i++) {
    analogWrite(MOTOR_PWM_PINS[i], TURN_SPEED);
  }
}

void turnLeft() {
  // Left wheels backward, right wheels forward → rotate in place to the left
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]],  LOW);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]],  LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], HIGH);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], HIGH);

  for (int i = 0; i < 4; i++) {
    analogWrite(MOTOR_PWM_PINS[i], TURN_SPEED);
  }
}

//////////////////// LINE SENSOR FUNCTIONS ////////////////////

// Simple ADC read (Due is already 12-bit)
int readSensor(int pin) {
  return analogRead(pin);
}

// Update raw values and threshold flags for all 6 line sensors.
void updateLineSensors() {
  for (int i = 0; i < 3; i++) {
    RS[i].raw = readSensor(RS[i].pin);
    LS[i].raw = readSensor(LS[i].pin);

    // OLD SIMPLE STYLE: per-side threshold, single boolean
    RS[i].triggered = (RS[i].raw >= RS_THRESHOLD);
    LS[i].triggered = (LS[i].raw >= LS_THRESHOLD);
  }
}

// Returns true if ANY sensor detects line.
// Also prints readings for debugging when line is detected.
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
// Basic HC-SR04 style range function in cm with timeout.
long rawUltrasonicCM(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 8000); // 8 ms timeout
  if (duration == 0) return 999;                // treat as "no obstacle"

  // Speed of sound ~ 343 m/s → ~29 μs per cm round-trip, divide by 2 to get one-way.
  long cm = duration / 29 / 2;
  return cm;
}

// Median of 3 reads to reject spikes.
long filteredUltrasonicCM(int trigPin, int echoPin) {
  long a = rawUltrasonicCM(trigPin, echoPin);
  long b = rawUltrasonicCM(trigPin, echoPin);
  long c = rawUltrasonicCM(trigPin, echoPin);

  // Sort a,b,c so that b becomes the median.
  if (a > b) { long t = a; a = b; b = t; }
  if (b > c) { long t = b; b = c; c = t; }
  if (a > b) { long t = a; a = b; b = t; }

  long m = b;

  // Clamp to valid range, otherwise treat as no obstacle.
  if (m < MIN_VALID_CM || m > MAX_VALID_CM) return 999;
  return m;
}

//////////////////// CRUISE PATTERN FUNCTIONS ////////////////////
// Map cruiseStep (0..5) to a turn duration.
unsigned long getCruiseTurnDuration(int step) {
  switch (step) {
    case 0: return CRUISE_TURN_SMALL_MS;  // left small
    case 1: return CRUISE_TURN_MED_MS;    // left medium
    case 2: return CRUISE_TURN_LARGE_MS;  // left large
    case 3: return CRUISE_TURN_SMALL_MS;  // right small
    case 4: return CRUISE_TURN_MED_MS;    // right medium
    case 5: return CRUISE_TURN_LARGE_MS;  // right large
  }
  return CRUISE_TURN_SMALL_MS;
}

// Helper: turn left for steps 0–2, right for 3–5.
// (In this version, the motor task actually performs the turn; this
// function is kept for clarity.)
void applyCruiseTurn(int step) {
  if (step <= 2) {
    turnLeft();
  } else {
    turnRight();
  }
}

//////////////////// FREERTOS TASKS ////////////////////

// Task 1: Line Sensor Sampling Task (High Priority)
// - Periodically reads line sensors and updates sharedState.lineDetected.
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

// Task 2: Ultrasonic Sampling Task (Medium Priority)
// - Rotates through F/L/R sensors, applies median + hit-count filtering,
//   and writes obstacleDetected into sharedState.
static void taskUltrasonics(void* pvParameters) {
  static long dFront = 999, dLeft = 999, dRight = 999;
  static int frontHits = 0, leftHits = 0, rightHits = 0;
  int whichSensor = 0;

  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(300);  // ~3.3 Hz task

  while (1) {
    // Read exactly one sensor each cycle to spread the load.
    if (whichSensor == 0) {
      dFront = filteredUltrasonicCM(F_TRIG, F_ECHO);
    } else if (whichSensor == 1) {
      dLeft = filteredUltrasonicCM(L_TRIG, L_ECHO);
    } else {
      dRight = filteredUltrasonicCM(R_TRIG, R_ECHO);
    }
    whichSensor = (whichSensor + 1) % 3;

    // Threshold each direction
    bool frontClose = (dFront <= OBSTACLE_CM);
    bool leftClose  = (dLeft  <= OBSTACLE_CM);
    bool rightClose = (dRight <= OBSTACLE_CM);

    // Hysteresis counters: require REQUIRED_HITS before declaring obstacle
    frontHits = frontClose ? frontHits + 1 : 0;
    leftHits  = leftClose  ? leftHits  + 1 : 0;
    rightHits = rightClose ? rightHits + 1 : 0;

    bool frontSure = (frontHits >= REQUIRED_HITS);
    bool leftSure  = (leftHits  >= REQUIRED_HITS);
    bool rightSure = (rightHits >= REQUIRED_HITS);

    // Debug print for obstacle readings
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

    // Decide which side has the obstacle.
    int side = 0;
    if (leftSure && !rightSure) {
      side = 2;  // left obstacle
      Serial.println(">>> LEFT OBSTACLE DETECTED <<<");
    } else if (rightSure && !leftSure) {
      side = 3;  // right obstacle
      Serial.println(">>> RIGHT OBSTACLE DETECTED <<<");
    } else if (frontSure || (leftSure && rightSure)) {
      side = 1;  // front / both sides
      Serial.println(">>> FRONT OBSTACLE DETECTED <<<");
    }

    // Update sharedState.obstacleDetected under mutex.
    if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
      if (side != 0) {
        sharedState.obstacleDetected = side;
        // Once we latch an obstacle, reset hit counters so we don't repeat.
        frontHits = leftHits = rightHits = 0;
      } else {
        // No obstacle → clear flag
        sharedState.obstacleDetected = 0;
      }
      xSemaphoreGive(stateMutex);
    }

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

// Task 3: Motor Control Task (Highest Priority)
// - The ONLY task that actually writes to the motor pins.
// - Listens on motorCommandQueue and applies the latest command.
static void taskMotorControl(void* pvParameters) {
  MotorMsg msg;
  MotorMsg currentCmd = {CMD_STOP, 0};

  while (1) {
    // Wait up to 50 ms for a new command. If none arrives, we keep
    // the last command active to avoid flicker.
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
    // No new command → do nothing, motors keep their last state.
  }
}

// Task 4: Main Decision / State-Machine Task (Lower Priority)
// - Reads line + obstacle state.
// - Decides when to:
//     * Perform line avoidance
//     * Perform obstacle avoidance
//     * Run normal cruise pattern.
static void taskMainControl(void* pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(20);  // 50 Hz decision loop

  while (1) {
    bool lineDetected = false;
    int obstacleDetected = 0;
    RobotState currentState;

    // Snapshot of shared state under mutex
    if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
      lineDetected     = sharedState.lineDetected;
      obstacleDetected = sharedState.obstacleDetected;
      currentState     = sharedState.currentState;
      xSemaphoreGive(stateMutex);
    }

    MotorMsg msg;

    // 1) Line avoidance has highest priority
    if (lineDetected) {
      Serial.println(">>> LINE HIT ACTION <<<");

      // Stop
      msg.cmd = CMD_STOP;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(150));

      // Backup
      msg.cmd = CMD_BACKWARD;
      msg.param = 140;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(BACKUP_MS));

      // Stop
      msg.cmd = CMD_STOP;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(180));

      // Turn right away from boundary
      msg.cmd = CMD_TURN_RIGHT;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(TURN_TIME_MS));

      // Stop again
      msg.cmd = CMD_STOP;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(220));

      // Reset line flag and restart cruise timing
      if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
        sharedState.lineDetected      = false;
        sharedState.cruiseInTurn      = false;
        sharedState.cruiseStateStart  = millis();
        xSemaphoreGive(stateMutex);
      }
    }
    // 2) Obstacle avoidance (if any side is flagged)
    else if (obstacleDetected != 0) {
      Serial.print(">>> OBSTACLE AVOID - Side: ");
      Serial.print(obstacleDetected);
      Serial.println(" <<<");

      // Stop
      msg.cmd = CMD_STOP;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(50));

      // Backup a bit
      msg.cmd = CMD_BACKWARD;
      msg.param = 140;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(BACKUP_MS));

      msg.cmd = CMD_STOP;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(180));

      // Turn away from obstacle side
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

      // Final stop
      msg.cmd = CMD_STOP;
      xQueueSend(motorCommandQueue, &msg, 0);
      vTaskDelay(pdMS_TO_TICKS(220));

      // Clear obstacle flag and restart cruise timing + grace window
      if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
        sharedState.obstacleDetected  = 0;
        sharedState.lastObstacleTime  = millis();
        sharedState.cruiseInTurn      = false;
        sharedState.cruiseStateStart  = millis();
        xSemaphoreGive(stateMutex);
      }
    }
    // 3) No line, no obstacle → run cruise pattern
    else {
      unsigned long now = millis();
      bool inTurn = false;
      int step = 0;
      unsigned long stateStart = 0;
      unsigned long lastObsTime = 0;

      // Read cruise state
      if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
        inTurn       = sharedState.cruiseInTurn;
        step         = sharedState.cruiseStep;
        stateStart   = sharedState.cruiseStateStart;
        lastObsTime  = sharedState.lastObstacleTime;
        xSemaphoreGive(stateMutex);
      }

      // Only perform pattern turns if we are past the obstacle grace period
      if (now - lastObsTime > OBSTACLE_GRACE_MS) {
        if (inTurn) {
          // Turning phase of cruise
          unsigned long turnDur = getCruiseTurnDuration(step);

          // Select direction based on step (0–2 left, 3–5 right)
          if (step <= 2) {
            msg.cmd = CMD_TURN_LEFT;
          } else {
            msg.cmd = CMD_TURN_RIGHT;
          }
          xQueueSend(motorCommandQueue, &msg, 0);

          // End of turn → stop and move to next step
          if (now - stateStart >= turnDur) {
            msg.cmd = CMD_STOP;
            xQueueSend(motorCommandQueue, &msg, 0);

            if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
              sharedState.cruiseInTurn      = false;
              sharedState.cruiseStateStart  = millis();
              sharedState.cruiseStep        = (step + 1) % 6;
              xSemaphoreGive(stateMutex);
            }
          }
        } else {
          // Straight phase of cruise
          msg.cmd   = CMD_FORWARD;
          msg.param = DRIVE_SPEED;
          xQueueSend(motorCommandQueue, &msg, 0);

          // After CRUISE_STRAIGHT_MS, start a turn
          if (now - stateStart >= CRUISE_STRAIGHT_MS) {
            if (xSemaphoreTake(stateMutex, portMAX_DELAY)) {
              sharedState.cruiseInTurn     = true;
              sharedState.cruiseStateStart = millis();
              xSemaphoreGive(stateMutex);
            }
          }
        }
      } else {
        // During grace window: just go straight to clear area
        msg.cmd   = CMD_FORWARD;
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

  // Motor pins
  for (int i = 0; i < 4; i++) {
    pinMode(MOTOR_DIR_PINS[i], OUTPUT);
    pinMode(MOTOR_PWM_PINS[i], OUTPUT);
  }
  stopMotors();

  // Line sensors
  for (int i = 0; i < 3; i++) {
    pinMode(RS[i].pin, INPUT);
    pinMode(LS[i].pin, INPUT);
  }

  // Ultrasonic pins
  pinMode(F_TRIG, OUTPUT);
  pinMode(F_ECHO, INPUT);
  pinMode(L_TRIG, OUTPUT);
  pinMode(L_ECHO, INPUT);
  pinMode(R_TRIG, OUTPUT);
  pinMode(R_ECHO, INPUT);

  // Initialize shared state
  sharedState.currentState      = STATE_CRUISE;
  sharedState.lineDetected      = false;
  sharedState.obstacleDetected  = 0;
  sharedState.cruiseStep        = 0;
  sharedState.cruiseInTurn      = false;
  sharedState.cruiseStateStart  = millis();
  sharedState.lastObstacleTime  = 0;

  // Create mutex and motor queue
  stateMutex        = xSemaphoreCreateMutex();
  motorCommandQueue = xQueueCreate(10, sizeof(MotorMsg));

  Serial.println("Creating FreeRTOS tasks...");

  // Task priorities:
  // 4 = highest, 1 = lowest in this sketch.
  xTaskCreate(taskMotorControl, "Motor",      256, NULL, 4, NULL); // Highest: reacts fast
  xTaskCreate(taskLineSensors,  "LineSens",   256, NULL, 3, NULL); // High: boundaries
  xTaskCreate(taskUltrasonics,  "Ultrasonic", 512, NULL, 2, NULL); // Medium: obstacles
  xTaskCreate(taskMainControl,  "Control",    512, NULL, 1, NULL); // Orchestrates state

  Serial.println("READY: Snowplow with FreeRTOS");

  // Start the RTOS scheduler (never returns on success)
  vTaskStartScheduler();

  // If we ever get here, the scheduler failed.
  Serial.println("ERROR: Scheduler failed to start!");
  while (1) { }
}

// Empty loop – everything is driven by FreeRTOS tasks.
void loop() {
}
