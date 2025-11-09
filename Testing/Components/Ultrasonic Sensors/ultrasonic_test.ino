// ultrasonic_test.ino
// HC-SR04 unit test with filtering + state-change logs
// Works on Arduino Due if ECHO is level-shifted to 3.3V (IMPORTANT)

const int TRIG = 8;    // digital out
const int ECHO = 9;    // digital in  (MUST be 3.3V max on Due)

const int LED_WARN = 12;   // optional: blinks when object near
const int LED_STOP = 13;   // optional: on-board LED for "too close"

// ---- Tune these to your robot ----
const float WARN_CM = 35.0;   // start planning to avoid
const float STOP_CM = 20.0;   // immediate stop/avoid
const uint32_t PULSE_TIMEOUT_US = 30000; // ~5m max range (sound RTT)

// Filtering
const int SAMPLES = 5;        // median of 5 for stability
const int MEASURE_PERIOD_MS = 80;

enum Zone { CLEAR, WARN, STOP };
Zone zone = CLEAR;

void setup() {
  Serial.begin(115200);
  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);
  pinMode(LED_WARN, OUTPUT);
  pinMode(LED_STOP, OUTPUT);
  digitalWrite(TRIG, LOW);
  digitalWrite(LED_WARN, LOW);
  digitalWrite(LED_STOP, LOW);

  Serial.println(F("[Ultrasonic Test] Zones: CLEAR > WARN > STOP"));
  Serial.println(F("Place objects at different distances to see transitions."));
  Serial.println(F("Note: On Arduino Due, ECHO must be level-shifted to 3.3V."));
}

float readOnceCm() {
  // Trigger 10 µs pulse
  digitalWrite(TRIG, LOW); delayMicroseconds(2);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG, LOW);

  // Read echo (µs). Returns 0 on timeout.
  unsigned long us = pulseIn(ECHO, HIGH, PULSE_TIMEOUT_US);
  if (us == 0) return -1.0f;             // no echo
  return us / 58.0f;                      // approximate cm
}

float medianCm() {
  float buf[SAMPLES];
  int n = 0;
  for (int i = 0; i < SAMPLES; ++i) {
    float v = readOnceCm();
    if (v > 0) buf[n++] = v;             // keep only valid
    delay(5);
  }
  if (n == 0) return -1.0f;

  // simple insertion sort (small n)
  for (int i = 1; i < n; ++i) {
    float key = buf[i]; int j = i - 1;
    while (j >= 0 && buf[j] > key) { buf[j+1] = buf[j]; j--; }
    buf[j+1] = key;
  }
  return buf[n/2]; // median
}

Zone classify(float cm) {
  if (cm < 0)         return CLEAR;   // treat no-echo as clear (air/absorptive)
  if (cm <= STOP_CM)  return STOP;
  if (cm <= WARN_CM)  return WARN;
  return CLEAR;
}

void applyIndicators(Zone z) {
  digitalWrite(LED_STOP, z == STOP ? HIGH : LOW);
  digitalWrite(LED_WARN, z == WARN ? HIGH : LOW);
}

void loop() {
  float cm = medianCm();
  Zone z = classify(cm);

  // Log only on transitions (clean console)
  if (z != zone) {
    zone = z;
    Serial.print(F("cm="));
    if (cm < 0) Serial.print(F("NO_ECHO"));
    else        Serial.print(cm, 1);
    Serial.print(F(" -> "));
    if (zone == CLEAR) Serial.println(F("CLEAR"));
    else if (zone == WARN) Serial.println(F("WARN"));
    else Serial.println(F("STOP"));
  }

  applyIndicators(zone);
  delay(MEASURE_PERIOD_MS);
}