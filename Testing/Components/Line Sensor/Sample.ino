/*
  sketch_oct15a_sensor_only.ino
  Dual line sensors (black-on-white detection) with Serial Plotter output.
  NO MOTOR MOVEMENT. Manual (fixed) calibration based on observed values.

  Observed (your environment):
    White: ~550–750
    Black: ~900–1000

  Fixed settings below lock this in so you don't need startup calibration.
  Open Serial Plotter @ 115200 to see: L_ema, L_baseline, R_ema, R_baseline.
  Onboard LED turns ON if either sensor detects black.
*/

// ========================== USER TUNABLES ==========================
const int PIN_LEFT_SENSOR  = A0;
const int PIN_RIGHT_SENSOR = A1;

// Your sensors read HIGHER on black → invert polarity = true
bool INVERT_POLARITY = true;

// Smoothing / thresholds
const float EMA_ALPHA   = 0.20f;  // 0.10–0.30 typical
const int   TRIP_DELTA  = 275;    // baseline + 275 ≈ ~925 threshold
const int   HYSTERESIS  = 80;     // prevents flicker near threshold

// Enable to print 4 columns: L_ema,L_base,R_ema,R_base (Serial Plotter friendly)
const bool  DEBUG_PLOT  = true;

// Onboard LED indicates detection (either sensor on black)
#ifndef LED_BUILTIN
#define LED_BUILTIN 13
#endif
const int LED_ANY_BLACK = LED_BUILTIN;  // ON when either sensor sees black

// ====================== LINE SENSOR MODULE =========================
struct LineChan {
  int pin;
  int raw;       // 0..4095 normalized
  int ema;       // smoothed reading
  int baseline;  // fixed white level (manual)
  bool state;    // "black seen?"
};

LineChan L = { PIN_LEFT_SENSOR,  0, 0, 650, false }; // fixed white baseline ~650
LineChan R = { PIN_RIGHT_SENSOR, 0, 0, 650, false }; // fixed white baseline ~650

inline int read12bit(int pin) {
  // Normalize analogRead() to ~12-bit (0..4095) across common boards
  #if defined(ARDUINO_ARCH_SAMD) || defined(ARDUINO_SAM_DUE) || defined(ESP32)
    int v = analogRead(pin);
    // If board uses <12-bit ADC by default, map to 12-bit range
    #ifdef ADC_RESOLUTION
      #if ADC_RESOLUTION < 12
        v = map(v, 0, (1 << ADC_RESOLUTION) - 1, 0, 4095);
      #endif
    #endif
    return v;
  #else
    // AVR (0..1023) -> scale to 12-bit
    return analogRead(pin) << 2;
  #endif
}

void sensorInit(LineChan& C) {
  C.raw = read12bit(C.pin);
  C.ema = C.raw;   // start EMA at current reading
  // C.baseline is already fixed (manual), do not overwrite it
  C.state = false;
}

void sensorUpdate(LineChan& C) {
  C.raw = read12bit(C.pin);
  C.ema = C.ema + (int)(EMA_ALPHA * (C.raw - C.ema));

  // Fixed thresholds from fixed baseline
  const int enterTrip = C.baseline + (INVERT_POLARITY ? +TRIP_DELTA : -TRIP_DELTA);
  const int exitTrip  = C.baseline + (INVERT_POLARITY ? +(TRIP_DELTA - HYSTERESIS)
                                                      : -(TRIP_DELTA - HYSTERESIS));

  if (!C.state) {
    // look for entry into black
    C.state = INVERT_POLARITY ? (C.ema >= enterTrip) : (C.ema <= enterTrip);
  } else {
    // remain tripped until we move sufficiently back toward white
    C.state = INVERT_POLARITY ? (C.ema >= exitTrip)  : (C.ema <= exitTrip);
  }
}

bool leftOnBlack()  { return L.state; }
bool rightOnBlack() { return R.state; }

void sensorsDebugPlot() {
  // Four comma-separated columns for Serial Plotter
  Serial.print(L.ema);      Serial.print(',');
  Serial.print(L.baseline); Serial.print(',');
  Serial.print(R.ema);      Serial.print(',');
  Serial.println(R.baseline);
}

// Log when states change (helps debugging if not using the plotter)
void logStateChanges() {
  static bool prevL = false, prevR = false;
  if (L.state != prevL) {
    Serial.print(F("[LEFT] ")); Serial.println(L.state ? F("BLACK") : F("WHITE"));
    prevL = L.state;
  }
  if (R.state != prevR) {
    Serial.print(F("[RIGHT] ")); Serial.println(R.state ? F("BLACK") : F("WHITE"));
    prevR = R.state;
  }
}

// ============================== SETUP ==============================
void setup() {
  pinMode(LED_ANY_BLACK, OUTPUT);
  digitalWrite(LED_ANY_BLACK, LOW);

  Serial.begin(115200);
  delay(50);

  // Initialize sensors (keeps fixed baselines)
  sensorInit(L);
  sensorInit(R);

  Serial.println(F("[Manual calibration] Using fixed white baselines and thresholds."));
  Serial.print(F("[Baseline] L=")); Serial.print(L.baseline);
  Serial.print(F("  R="));          Serial.println(R.baseline);
  Serial.print(F("[Trip] enter at ~")); 
  Serial.print(L.baseline + TRIP_DELTA); 
  Serial.println(F(" when EMA crosses upward (INVERT_POLARITY=true)."));
}

// =============================== LOOP =============================
void loop() {
  sensorUpdate(L);
  sensorUpdate(R);

  // LED shows detection (either sensor on black)
  digitalWrite(LED_ANY_BLACK, (leftOnBlack() || rightOnBlack()) ? HIGH : LOW);

  if (DEBUG_PLOT) sensorsDebugPlot();
  logStateChanges();

  delay(50); // ~20 Hz updates for smooth plotting
}
