/*
  UT7_EmergencyStop_Obstacle.ino
  Verify: when obstacle distance ≤ 5 cm, motors stop immediately.

  Uses ultrasonic sensor on TRIG=D8, ECHO=D9.
  Motors: DIR(22,24,26,30), PWM(4,5,6,7)
*/

const int TRIG = 8;
const int ECHO = 9;
const int MOTOR_DIR_PINS[4] = {22,24,26,30};
const int MOTOR_PWM_PINS[4] = {4,5,6,7};

const float STOP_DISTANCE_CM = 5.0;   // Emergency stop threshold

void setup() {
  Serial.begin(115200);
  for (int i=0;i<4;i++){
    pinMode(MOTOR_DIR_PINS[i], OUTPUT);
    pinMode(MOTOR_PWM_PINS[i], OUTPUT);
  }
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  Serial.println(F("\n[UT7] Emergency Stop on Obstacle Proximity"));
  Serial.println(F("System drives forward until obstacle ≤ 5 cm, then stops."));
}

float readDistanceCM() {
  digitalWrite(TRIG, LOW); delayMicroseconds(2);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  long us = pulseIn(ECHO, HIGH, 25000UL);
  if (us == 0) return -1;
  return (us * 0.0343) / 2.0;
}

void driveForward(int pwm){
  for(int i=0;i<4;i++) digitalWrite(MOTOR_DIR_PINS[i], HIGH);
  for(int i=0;i<4;i++) analogWrite(MOTOR_PWM_PINS[i], pwm);
}

void stopMotors(){
  for(int i=0;i<4;i++) analogWrite(MOTOR_PWM_PINS[i], 0);
  Serial.println(F("[UT7] Emergency stop activated! Motors halted."));
}

void loop() {
  float cm = readDistanceCM();
  if (cm < 0) return; // no echo
  Serial.print("Distance: "); Serial.print(cm,1); Serial.println(" cm");

  if (cm <= STOP_DISTANCE_CM) {
    stopMotors();
    while (1); // hold stop state
  } else {
    driveForward(100); // normal motion
  }
  delay(200);
}
