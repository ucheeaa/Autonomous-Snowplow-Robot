/*
  UT1_LineSensors_2Chan.ino
  Purpose: Unit test for two end line sensors only.
  Action: Manually move robot toward/away from the black boundary 10 times.
          On each *new* detection, print: "boundary detected, move away"

  Board: Arduino Due (12-bit ADC)
  Serial: 115200 baud

  Wiring (change pins if needed):
    - Right-end sensor -> A0
    - Left-end  sensor -> A5
*/

//////////////////// USER TUNING ////////////////////
// Your sensors read HIGHER on black:
const bool  INVERT_POLARITY = true;

// Thresholding (start with these; adjust if needed)
const int   TRIP_DELTA   = 275;     // how far from baseline to trip
const int   HYSTERESIS   = 80;      // prevents chatter around threshold
const float EMA_ALPHA    = 0.35f;   // smoothing factor (0..1)

// Calibration
const uint16_t CALIB_MS  = 1200;    // time to average white baseline; keep sensors over white

// Test target
const uint8_t TARGET_DETECTIONS = 10; // stop after this many boundary hits

//////////////////// PINS ////////////////////
const int SENSOR_RIGHT_PIN = A0; // right end
const int SENSOR_LEFT_PIN  = A5; // left end

//////////////////// SENSOR STRUCT ////////////////////
struct Chan {
  int pin;
  int raw;     // latest ADC
  int ema;     // filtered
  int base;    // calibrated white baseline
  bool st;     // debounced "on black" state
  const char* name;
};

Chan RS = {SENSOR_RIGHT_PIN, 0, 0, 650, false, "right"};
Chan LS = {SENSOR_LEFT_PIN,  0, 0, 650, false, "left" };

//////////////////// ADC HELPER (12-bit on Due) ////////////////////
int read12(int pin){
#if defined(ARDUINO_SAM_DUE) || defined(ARDUINO_ARCH_SAMD) || defined(ESP32)
  int v = analogRead(pin);
  #ifdef ADC_RESOLUTION
    #if ADC_RESOLUTION < 12
      v = map(v, 0, (1<<ADC_RESOLUTION)-1, 0, 4095);
    #endif
  #endif
  return v;
#else
  return analogRead(pin) << 2; // scale 10-bit → 12-bit
#endif
}

//////////////////// THRESHOLDS ////////////////////
inline int enterTh(const Chan& c){
  return c.base + (INVERT_POLARITY ? +TRIP_DELTA : -TRIP_DELTA);
}
inline int exitTh (const Chan& c){
  return c.base + (INVERT_POLARITY ? +(TRIP_DELTA - HYSTERESIS)
                                   : -(TRIP_DELTA - HYSTERESIS));
}

//////////////////// CALIBRATION ////////////////////
void calibrate(Chan& c){
  // Average while held over WHITE floor
  uint32_t t0 = millis();
  uint32_t acc = 0, n = 0;
  while (millis() - t0 < CALIB_MS){
    int v = read12(c.pin);
    acc += (uint32_t)v;
    n++;
    delay(4);
  }
  c.base = (n ? (int)(acc / n) : 650);
  c.raw = read12(c.pin);
  c.ema = c.raw;
  c.st  = false;
}

//////////////////// UPDATE ONE SENSOR ////////////////////
bool updateAndDetect(Chan& c){
  // Return true only on a *new* crossing into "black"
  c.raw = read12(c.pin);
  c.ema = c.ema + (int)(EMA_ALPHA * (c.raw - c.ema));

  const int ent = enterTh(c);
  const int ext = exitTh(c);

  bool prev = c.st;

  if (!c.st) c.st = INVERT_POLARITY ? (c.ema >= ent) : (c.ema <= ent);
  else       c.st = INVERT_POLARITY ? (c.ema >= ext) : (c.ema <= ext);

  // Rising edge = first detection event
  return (!prev && c.st);
}

//////////////////// SETUP/LOOP ////////////////////
uint8_t detectionCount = 0;

void setup(){
  Serial.begin(115200);
  while(!Serial){} // Due USB

  Serial.println(F("\n[UT1] Line Sensor Detection (2 channels)"));
  Serial.println(F("Hold sensors over WHITE while I calibrate the baselines..."));
  delay(300);

  calibrate(RS);
  calibrate(LS);

  Serial.print(F("Calibrated baselines → right="));
  Serial.print(RS.base);
  Serial.print(F(", left="));
  Serial.println(LS.base);

  Serial.println(F("Now manually move each sensor toward/away from the BLACK line."));
  Serial.println(F("On each new boundary detection you'll see: \"boundary detected, move away\""));
  Serial.println(F("Target detections: 10\n"));
}

void loop(){
  // Stop the test after TARGET_DETECTIONS events
  if (detectionCount >= TARGET_DETECTIONS){
    Serial.println(F("[UT1] Complete. Reboot to run again."));
    while (1) { /* halt */ }
  }

  bool hitR = updateAndDetect(RS);
  bool hitL = updateAndDetect(LS);

  if (hitR){
    detectionCount++;
    Serial.print(F("boundary detected, move away  ["));
    Serial.print(RS.name);
    Serial.print(F("]  count="));
    Serial.println(detectionCount);
  }

  if (hitL){
    detectionCount++;
    Serial.print(F("boundary detected, move away  ["));
    Serial.print(LS.name);
    Serial.print(F("]  count="));
    Serial.println(detectionCount);
  }

  // Optional debug trace (uncomment for tuning):
  // Serial.print("R ema="); Serial.print(RS.ema);
  // Serial.print(" (ent="); Serial.print(enterTh(RS));
  // Serial.print(", ext="); Serial.print(exitTh(RS)); Serial.print(")  ");
  // Serial.print("L ema="); Serial.print(LS.ema);
  // Serial.print(" (ent="); Serial.print(enterTh(LS));
  // Serial.print(", ext="); Serial.print(exitTh(LS)); Serial.println(")");

  delay(8); // ~125 Hz sampling
}
