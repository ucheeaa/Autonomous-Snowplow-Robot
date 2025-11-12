/*
  Boustro_6Sensors_EncUTurn_Due_FD04A.ino
  Arduino Due + Cytron FD04A (L298P x2), 6 analog line sensors on A0..A5, encoder on D2.

  Behavior:
    - Cruise forward.
    - On black line: STOP → back up → 90° right → 90° right (scaled) → short push forward → resume.
    - Sensors ignored briefly after turn to avoid retriggering at the edge.

  Serial @115200:
    x : hard stop (halt)
*/

//////////////////// USER TUNING ////////////////////
// --- Line sensing (your sensors read HIGH on black) ---
const bool INVERT_POLARITY = true;
const int  BASELINE        = 650;   // white level
const int  TRIP_DELTA      = 275;   // baseline + 275 ≈ 925 threshold
const int  HYSTERESIS      = 80;
const int  PRE_MARGIN      = 120;   // slow before threshold
const float EMA_ALPHA      = 0.35f; // smoothing 0..1

// --- Cruise speeds (keep gentle) ---
const int   CRUISE_PWM  = 90;   // 0..255
const int   CRAWL_PWM   = 60;   // near line
const float MS_PER_CM   = 65.0f; // distance timing (tune to floor)

// --- U-turn (right) using encoder pulses ---
uint32_t PULSES_90          = 433; // your stable 90° pulse count
int      TURN_DUTY          = 72;  // % of 255 (60–80 typical)
float    UTURN_SECOND_SCALE = 0.92f; // second 90 at 92% (0.88–0.96)
const uint32_t TURN_TIMEOUT_MS = 4000;

// --- Maneuver geometry ---
const int   BACKUP_CM           = 8;    // reverse before U-turn
const float POST_TURN_PUSH_CM   = 10.0; // push back into field
const uint16_t POST_TURN_IGNORE_MS = 900; // ignore sensors after turn

//////////////////// PINS (your wiring) ////////////////////
const int MOTOR_DIR_PINS[4] = {22, 24, 26, 30};  // M1..M4 DIR
const int MOTOR_PWM_PINS[4] = { 4,  5,  6,  7};  // M1..M4 PWM
const int LEFT_IDX[2]  = {0,1}; // M1,M2
const int RIGHT_IDX[2] = {2,3}; // M3,M4

const int ENC_A_PIN = 2; // D2 -> PB25/TIOA0

//////////////////// SENSOR STRUCT ////////////////////
struct Chan { int pin, raw, ema, base; bool st; };
Chan RS[3]={{A0,0,0,BASELINE,false},{A1,0,0,BASELINE,false},{A2,0,0,BASELINE,false}}; // right side
Chan LS[3]={{A3,0,0,BASELINE,false},{A4,0,0,BASELINE,false},{A5,0,0,BASELINE,false}}; // left side

//////////////////// HELPERS ////////////////////
inline int clamp255(int v){ return v<0?0:(v>255?255:v); }

/////////////////// WATCHDOG TIMER ////////////////////
const unsigned long WATCHDOG_INTERVAL = 300000;
unsigned long last_kick = 0;

void setDirLeft(bool fwd){
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]],  fwd ? HIGH : LOW);
  digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]],  fwd ? HIGH : LOW);
}
void setDirRight(bool fwd){
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], fwd ? HIGH : LOW);
  digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], fwd ? HIGH : LOW);
}
void driveLR(int L, int R){ // signed -255..255
  int Lp = clamp255(abs(L)), Rp = clamp255(abs(R));
  analogWrite(MOTOR_PWM_PINS[LEFT_IDX[0]],  Lp);
  analogWrite(MOTOR_PWM_PINS[LEFT_IDX[1]],  Lp);
  analogWrite(MOTOR_PWM_PINS[RIGHT_IDX[0]], Rp);
  analogWrite(MOTOR_PWM_PINS[RIGHT_IDX[1]], Rp);
  setDirLeft(L>=0); setDirRight(R>=0);
}
void stopMotors(){ driveLR(0,0); }

// ADC scale to 12-bit on Due/ESP; else scale 10->12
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
  return analogRead(pin) << 2;
#endif
}

inline int enterTh(const Chan& c){
  return c.base + (INVERT_POLARITY ? +TRIP_DELTA : -TRIP_DELTA);
}
inline int exitTh (const Chan& c){
  return c.base + (INVERT_POLARITY ? +(TRIP_DELTA - HYSTERESIS)
                                   : -(TRIP_DELTA - HYSTERESIS));
}
void sInit(Chan& c){ c.raw=read12(c.pin); c.ema=c.raw; c.st=false; }
void sUpd (Chan& c){
  c.raw = read12(c.pin);
  c.ema = c.ema + (int)(EMA_ALPHA * (c.raw - c.ema));
  const int ent = enterTh(c), ext = exitTh(c);
  if (!c.st) c.st = INVERT_POLARITY ? (c.ema >= ent) : (c.ema <= ent);
  else       c.st = INVERT_POLARITY ? (c.ema >= ext) : (c.ema <= ext);
}
void initAll(){ for(int i=0;i<3;i++){ sInit(RS[i]); sInit(LS[i]); } }
void updAll (){ for(int i=0;i<3;i++){ sUpd(RS[i]); sUpd(LS[i]); } }

bool anyBlack(){
  for (int i=0;i<3;i++) if (RS[i].st || LS[i].st) return true;
  return false;
}
bool nearAny(){
  for (int i=0;i<3;i++){
    int tR = enterTh(RS[i]), tL = enterTh(LS[i]);
    bool nR = INVERT_POLARITY ? (RS[i].ema >= (tR - PRE_MARGIN)) : (RS[i].ema <= (tR + PRE_MARGIN));
    bool nL = INVERT_POLARITY ? (LS[i].ema >= (tL - PRE_MARGIN)) : (LS[i].ema <= (tL + PRE_MARGIN));
    if (nR || nL) return true;
  }
  return false;
}

// Simple distance by time (gentle)
void drive_distance_cm(float cm, int pwm){
  unsigned long ms = (unsigned long)(fabs(cm) * MS_PER_CM);
  int sp = clamp255(abs(pwm));
  if (cm >= 0) driveLR(sp, sp);
  else         driveLR(-sp, -sp);
  delay(ms);
  stopMotors();
}
void forward_push(float cm){ drive_distance_cm(cm, 120); } // gentle push

//////////////////// ENCODER (Due TC0 Ch.0 D2) ////////////////////
volatile uint32_t lastRA_A=0, pulseCountA=0;
const uint32_t MIN_TICKS=2000, MAX_TICKS=1000000;

void TC0_Handler(){
  uint32_t sr = TC0->TC_CHANNEL[0].TC_SR;
  if (sr & TC_SR_LDRAS){
    uint32_t ra = TC0->TC_CHANNEL[0].TC_RA;
    if (lastRA_A){
      uint32_t dt = ra - lastRA_A;
      if (dt > MIN_TICKS && dt < MAX_TICKS) pulseCountA++;
    }
    lastRA_A = ra;
  }
}

void spinRightStart(){ // left fwd, right rev
  int duty = constrain(TURN_DUTY, 0, 100);
  setDirLeft(true); setDirRight(false);
  int pwm = map(duty, 0, 100, 0, 255);
  analogWrite(MOTOR_PWM_PINS[LEFT_IDX[0]],  pwm);
  analogWrite(MOTOR_PWM_PINS[LEFT_IDX[1]],  pwm);
  analogWrite(MOTOR_PWM_PINS[RIGHT_IDX[0]], pwm);
  analogWrite(MOTOR_PWM_PINS[RIGHT_IDX[1]], pwm);
}
void turnRight90_raw(uint32_t targetPulses){
  noInterrupts(); pulseCountA=0; interrupts();
  spinRightStart();
  uint32_t t0 = millis();
  while (pulseCountA < targetPulses){
    if (millis() - t0 > TURN_TIMEOUT_MS) break;
  }
  stopMotors();
  delay(120);
}
void turnRight90(){ turnRight90_raw(PULSES_90); }
void turnRight90_scaled(float scale){
  uint32_t tgt = (uint32_t)(PULSES_90 * scale + 0.5f);
  turnRight90_raw(tgt);
}
void uTurnRight(){
  turnRight90();
  turnRight90_scaled(UTURN_SECOND_SCALE);
}

//////////////////// FSM ////////////////////
enum S { ENTER, CRUISE, AT_LINE, MANEUVER } st = ENTER;
unsigned long ignoreUntil = 0;

void setup(){
  Serial.begin(115200);

  // Force safe outputs ASAP to avoid back-power spin
  for(int i=0;i<4;i++){
    pinMode(MOTOR_DIR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_DIR_PINS[i], LOW);
    pinMode(MOTOR_PWM_PINS[i], OUTPUT);
    analogWrite(MOTOR_PWM_PINS[i], 0);
  }
  stopMotors();

  // Encoder init
  PMC->PMC_PCER0 |= PMC_PCER0_PID27;        // enable TC0 ch0
  PIOB->PIO_PDR  = PIO_PDR_P25;             // PB25 to peripheral
  PIOB->PIO_ABSR &= ~PIO_ABSR_P25;          // Peripheral A
  pinMode(ENC_A_PIN, INPUT);
  TC0->TC_CHANNEL[0].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK1 |
                               TC_CMR_ABETRG |
                               TC_CMR_LDRA_RISING |
                               TC_CMR_ETRGEDG_RISING;
  TC0->TC_CHANNEL[0].TC_CCR = TC_CCR_SWTRG | TC_CCR_CLKEN;
  TC0->TC_CHANNEL[0].TC_IER = TC_IER_LDRAS;
  NVIC_EnableIRQ(TC0_IRQn);

  // Sensors
  initAll();

  Serial.println(F("[Boustro] Cruise -> stop on black -> back -> U-turn -> push -> cruise"));
  Serial.print(F("[PULSES_90]=")); Serial.print(PULSES_90);
  Serial.print(F("  TURN_DUTY%=")); Serial.println(TURN_DUTY);

  wdt_enable(WDTO_8S);
}

void loop(){

  unsigned long current_time = millis();

  // Kick the watchdog every 5 minutes
  if (current_time - last_kick > WATCHDOG_INTERVAL) {
    Serial.println("Kicking watchdog");
    wdt_reset(); // Reset the WDT
    lastKick = now;
  }
  
  // emergency stop
  if (Serial.available()){
    char c = Serial.read();
    if (c=='x' || c=='X'){ stopMotors(); while(1){} }
  }

  updAll();

  switch(st){
    case ENTER:
      // tiny kick to break stiction
      driveLR(140,140); delay(180); stopMotors();
      st = CRUISE;
      break;

    case CRUISE: {
      if (millis() >= ignoreUntil && anyBlack()){
        stopMotors();
        st = AT_LINE;
        break;
      }
      int sp = nearAny() ? CRAWL_PWM : CRUISE_PWM;
      driveLR(sp, sp);
    } break;

    case AT_LINE:
      stopMotors();
      drive_distance_cm(-BACKUP_CM, 120); // back gently
      st = MANEUVER;
      break;

    case MANEUVER:
      uTurnRight();                                   // two 90s (scaled second)
      forward_push(POST_TURN_PUSH_CM);                // pull body inside
      ignoreUntil = millis() + POST_TURN_IGNORE_MS;   // avoid edge retrigger
      // small restart
      driveLR(130,130); delay(150); stopMotors();
      st = CRUISE;
      break;
  }

  delay(8);
}
