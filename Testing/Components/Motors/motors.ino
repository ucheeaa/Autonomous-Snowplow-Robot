/*
 
4-Wheel Motor Test (Arduino Due + Cytron drivers)
All motors run at the same time*/

const int MOTOR_DIR_PINS[4] = {22, 24, 26, 28}; // DIR pins
const int MOTOR_PWM_PINS[4] = {4, 5, 6, 7};     // PWM pins

void setup() {
  Serial.begin(115200);
  delay(100); // allow Serial monitor to start

  // Setup motor pins
  for (int i = 0; i < 4; i++) {
    pinMode(MOTOR_DIR_PINS[i], OUTPUT);
    pinMode(MOTOR_PWM_PINS[i], OUTPUT);
    digitalWrite(MOTOR_DIR_PINS[i], HIGH); // forward direction
  }

  Serial.println("All motors spinning at 50% duty for 2 seconds");

  // Spin all motors at ~50%
  for (int i = 0; i < 4; i++) {
    analogWrite(MOTOR_PWM_PINS[i], 128); // 0–255 → ~50%
  }
  delay(5000);

  // Stop all motors
  for (int i = 0; i < 4; i++) {
    analogWrite(MOTOR_PWM_PINS[i], 0);
  }
  Serial.println("All motors stopped");
}

void loop() {
  // nothing
}