/*
  sketch_oct15a.ino
  4WD robot: drive forward, slow down near a black line, STOP on black.
  Tuned for your sensors (higher reading on black).

  Detection:
    INVERT_POLARITY = true
    Baseline = 650
    TRIP_DELTA = 275  -> threshold ≈ 925
    HYSTERESIS = 80
*/

#include <CytronMotorDriver.h>

// ========================== USER SETTINGS ==========================
const int PIN_LEFT_SENSOR  = A0;
const int PIN_RIGHT_SENSOR = A1;

bool  INVERT_POLARITY = true;   // Higher values on black → true
const float EMA_ALPHA   = 0.35f; // snappier response (0.2–0.4 typical)
const int   TRIP_DELTA  = 275;   // baseline + 275 ≈ ~925 threshold
const int   HYSTERESIS  = 80;    // reduces flicker near threshold

// --- Speed profile ---
const int   CRUISE_SPEED  = 110; // normal forward speed
const int   CRAWL_SPEED   = 60;  // slow when near threshold
const int   LEFT_TRIM     = 0;   // + speeds up left side
const int   RIGHT_TRIM    = 0;   // + speeds up right side
const int   ACCEL_STEP    = 6;   // smooth acceleration steps

// Pre-trigger margin: slow down when within this of threshold
const int   PRE_MARGIN    = 150; // start crawling ~150 below threshold

// Loop rate / plotting
const int   LOOP_DELAY_MS = 10;  // faster sampling (~100 Hz)
const bool  DEBUG_PLOT    = false;

// ========================== MOTOR SETUP ============================
CytronMD motor1(PWM_DIR, 4, 22); // Back-Left
CytronMD motor2(PWM_DIR, 5, 24); // Front-Left
CytronMD motor3(PWM_DIR, 6, 26); // Back-Right
CytronMD motor4(PWM_DIR, 7, 28); // Front-Right

// Direction corrections (right side fixed to forward)
const int M1_SIGN = -1; // back-left
const int M2_SIGN = -1; // front-left
const int M3_SIGN = -1; // back-right (flipped)
const int M4_SIGN = -1; // front-right (flipped)

// ========================== SENSOR MODULE ==========================
struct LineChan {
  int pin;
  int raw;
  int ema;
  int baseline;
  bool state;
};

LineChan L = { PIN_LEFT_SENSOR,  0, 0, 650, false };
LineChan R = { PIN_RIGHT_SENSOR, 0, 0, 650, false };

inline int read12bit(int pin) {
#if defined(ARDUINO_ARCH_SAMD) || defined(ARDUINO_SAM_DUE) || defined(ESP32)
  int v = analogRead(pin);
  #ifdef ADC_RESOLUTION
    #if ADC_RESOLUTION < 12
      v = map(v, 0, (1 << ADC_RESOLUTION) - 1, 0, 4095);
    #endif
  #endif
  return v;
#else
  return analogRead(pin) << 2; // scale 10-bit to 12-bit
#endif
}

void sensorInit(LineChan& C) {
  C.raw = read12bit(C.pin);
  C.ema = C.raw;
  C.state = false;
}

static inline int enterThreshold(const LineChan& C) {
  return C.baseline + (INVERT_POLARITY ? +TRIP_DELTA : -TRIP_DELTA);
}
static inline int exitThreshold(const LineChan& C) {
  return C.baseline + (INVERT_POLARITY ? +(TRIP_DELTA - HYSTERESIS)
                                       : -(TRIP_DELTA - HYSTERESIS));
}

void sensorUpdate(LineChan& C) {
  C.raw = read12bit(C.pin);
  C.ema = C.ema + (int)(EMA_ALPHA * (C.raw - C.ema));

  // EMA-based state with hysteresis
  const int enterTrip = enterThreshold(C);
  const int exitTrip  = exitThreshold(C);

  if (!C.state) {
    C.state = INVERT_POLARITY ? (C.ema >= enterTrip) : (C.ema <= enterTrip);
  } else {
    C.state = INVERT_POLARITY ? (C.ema >= exitTrip)  : (C.ema <= exitTrip);
  }
}

// Fast path: if RAW crosses threshold, treat as black immediately
bool rawCrossed(const LineChan& C) {
  const int enterTrip = enterThreshold(C);
  return INVERT_POLARITY ? (C.raw >= enterTrip) : (C.raw <= enterTrip);
}

bool leftOnBlack()  { return L.state || rawCrossed(L); }
bool rightOnBlack() { return R.state || rawCrossed(R); }

// ========================== DRIVE HELPERS ==========================
inline int clampPWM(int v) { return (v < -255 ? -255 : (v > 255 ? 255 : v)); }

void setMotor(CytronMD& m, int signedPwm, int SIGN) {
  int sp = clampPWM(signedPwm * SIGN);
  m.setSpeed(sp);
}

void driveLR(int leftPWM, int rightPWM) {
  setMotor(motor1, leftPWM,  M1_SIGN);
  setMotor(motor2, leftPWM,  M2_SIGN);
  setMotor(motor3, rightPWM, M3_SIGN);
  setMotor(motor4, rightPWM, M4_SIGN);
}

void stopMotors() { driveLR(0, 0); }

int curLeft = 0, curRight = 0;
void setTargetForward(int base, int lTrim, int rTrim) {
  int targetLeft  = clampPWM(base + lTrim);
  int targetRight = clampPWM(base + rTrim);

  if (curLeft  < targetLeft)  curLeft  = min(curLeft  + ACCEL_STEP, targetLeft);
  if (curLeft  > targetLeft)  curLeft  = max(curLeft  - ACCEL_STEP, targetLeft);
  if (curRight < targetRight) curRight = min(curRight + ACCEL_STEP, targetRight);
  if (curRight > targetRight) curRight = max(curRight - ACCEL_STEP, targetRight);

  driveLR(curLeft, curRight);
}

// ============================== DEBUG =============================
void sensorsDebugPlot() {
  Serial.print(L.ema);      Serial.print(',');
  Serial.print(L.baseline); Serial.print(',');
  Serial.print(R.ema);      Serial.print(',');
  Serial.println(R.baseline);
}

// ============================== SETUP ==============================
void setup() {
  Serial.begin(115200);
  delay(50);

  sensorInit(L);
  sensorInit(R);
  stopMotors();

  Serial.println(F("[Run] Cruise forward, crawl near threshold, STOP on black."));
  Serial.print(F("[Threshold] ~")); Serial.println(enterThreshold(L));
}

// =============================== LOOP =============================
void loop() {
  sensorUpdate(L);
  sensorUpdate(R);

  // Decide speed tier based on proximity to threshold
  const int L_enter = enterThreshold(L);
  const int R_enter = enterThreshold(R);

  bool nearLeft  = INVERT_POLARITY ? (L.ema >= (L_enter - PRE_MARGIN))
                                   : (L.ema <= (L_enter + PRE_MARGIN));
  bool nearRight = INVERT_POLARITY ? (R.ema >= (R_enter - PRE_MARGIN))
                                   : (R.ema <= (R_enter + PRE_MARGIN));
  bool nearAny   = nearLeft || nearRight;

  // Stop immediately if either sensor hits black (EMA or RAW fast-path)
  if (leftOnBlack() || rightOnBlack()) {
    curLeft = curRight = 0;
    stopMotors();
  } else {
    // Slow down when close to threshold to give sensors time to react
    int commanded = nearAny ? CRAWL_SPEED : CRUISE_SPEED;
    setTargetForward(commanded, LEFT_TRIM, RIGHT_TRIM);
  }

  if (DEBUG_PLOT) sensorsDebugPlot();
  delay(LOOP_DELAY_MS);
}
