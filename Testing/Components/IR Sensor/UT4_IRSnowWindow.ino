/*
  UT4_IRSnowWindow.ino
  Verify: detect snow cubes in 2–8 cm with ≥95% accuracy; no false trigger beyond 10 cm.
  Board: Arduino Due (12-bit ADC). Serial: 115200.

  Place IR sensor facing forward.
  - Calibrate with two known distances (cm) and their ADC readings.
  - 'w' = window test (2–8 cm) accuracy
  - 'f' = far test  (>10 cm) false triggers
  - 's' = live stream
*/

//////////////// USER SETTINGS ////////////////
// Analog pin for IR sensor:
const int IR_PIN = A6;

// Detection window (cm):
const float MIN_CM = 2.0f;
const float MAX_CM = 8.0f;
const float FAR_CM = 10.0f;   // beyond this must be no-detect

// Trial config:
const int   TRIALS        = 10;     // run this many placements
const int   TRIAL_SECONDS = 4;      // seconds per placement
const int   SAMPLE_HZ     = 25;     // sampling rate

// --- Calibration: measure adc at two known distances (hold steady & read 's' stream) ---
const float CAL_DIST1_CM = 3.0f;    // e.g., 3 cm
const int   CAL_ADC1     = 3000;    // <-- put your measured ADC
const float CAL_DIST2_CM = 12.0f;   // e.g., 12 cm
const int   CAL_ADC2     = 1500;    // <-- put your measured ADC
///////////////////////////////////////////////

float A_const=0, B_const=0; // distance model: d_cm = A*(1/adc) + B

inline int read12(int pin){
#if defined(ARDUINO_SAM_DUE)
  return analogRead(pin); // Due is 12-bit native
#else
  return analogRead(pin) << 2;
#endif
}

// Fit A,B for d = A*(1/adc) + B using two points
void fitModel(){
  float x1 = 1.0f / (float)CAL_ADC1;
  float x2 = 1.0f / (float)CAL_ADC2;
  float y1 = CAL_DIST1_CM, y2 = CAL_DIST2_CM;
  A_const = (y1 - y2) / (x1 - x2);
  B_const = y1 - A_const * x1;
}

float readDistanceCm(){
  int adc = read12(IR_PIN);
  if (adc < 1) adc = 1;
  return A_const * (1.0f/adc) + B_const;
}

void stream(){
  Serial.println(F("[UT4] Streaming cm & detect (q to quit)"));
  while (true){
    if (Serial.available() && Serial.read()=='q') break;
    float cm = readDistanceCm();
    bool detect = (cm >= MIN_CM && cm <= MAX_CM);
    Serial.print(F("cm=")); Serial.print(cm,2);
    Serial.print(F("  detect=")); Serial.println(detect ? F("1") : F("0"));
    delay(1000 / SAMPLE_HZ);
  }
}

void windowTest(){
  Serial.println(F("[UT4] Window test: place snow at 2–8 cm each trial; hold steady."));
  int totalSamples=0, correctDetect=0;
  for (int t=1; t<=TRIALS; ++t){
    Serial.print(F("  Trial ")); Serial.print(t); Serial.println(F("..."));
    unsigned long t0 = millis();
    while (millis() - t0 < (unsigned long)TRIAL_SECONDS*1000UL){
      float cm = readDistanceCm();
      bool detect = (cm >= MIN_CM && cm <= MAX_CM);
      totalSamples++;
      if (detect) correctDetect++;
      delay(1000 / SAMPLE_HZ);
    }
  }
  float acc = (totalSamples>0) ? (100.0f * correctDetect / totalSamples) : 0.0f;
  Serial.print(F("[UT4] Window accuracy: ")); Serial.print(acc,1); Serial.println(F("%)"));
  Serial.println(acc >= 95.0f ? F("PASS (>=95%)") : F("FAIL (<95%)"));
}

void farTest(){
  Serial.println(F("[UT4] Far test: keep all objects >10 cm away the whole time."));
  int totalSamples=0, falseTriggers=0;
  unsigned long t0 = millis();
  const int SECONDS = TRIALS * TRIAL_SECONDS; // same duration as window test
  while (millis() - t0 < (unsigned long)SECONDS*1000UL){
    float cm = readDistanceCm();
    bool detect = (cm >= MIN_CM && cm <= MAX_CM);
    totalSamples++;
    if (detect && cm > FAR_CM) falseTriggers++;
    delay(1000 / SAMPLE_HZ);
  }
  float fpr = (totalSamples>0) ? (100.0f * falseTriggers / totalSamples) : 0.0f;
  Serial.print(F("[UT4] False trigger rate (>10cm): ")); Serial.print(fpr,2); Serial.println(F("%)"));
  Serial.println(falseTriggers==0 ? F("PASS (no false triggers)") : F("FAIL (spurious detects)"));
}

void setup(){
  Serial.begin(115200); while(!Serial){}
  pinMode(IR_PIN, INPUT);
  fitModel();
  Serial.println(F("\n[UT4] Snow detection by IR sensor (2–8 cm window, ≥95% accuracy; >10 cm no trigger)"));
  Serial.println(F("Commands: s=stream, w=window test, f=far test, q=quit stream"));
  Serial.print(F("Model: d = ")); Serial.print(A_const,4); Serial.print(F("*(1/ADC) + "));
  Serial.println(B_const,4);
}

void loop(){
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c=='s') stream();
  else if (c=='w') windowTest();
  else if (c=='f') farTest();
}
