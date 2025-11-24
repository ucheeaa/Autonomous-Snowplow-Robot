/*
  UT2_Encoders_Dual_And_Turn90.ino
  Two encoders + 90° right turn (closed-loop on LEFT), log both.

  Controls:
    m : manual pulses (spin wheels by hand; both sides print)
    s : spin in place RIGHT for SPIN_MS ms (open-loop), report pulses/sec L/R
    t : closed-loop 90° RIGHT using PULSES_90 on LEFT; also log RIGHT pulses
    x : emergency stop + halt
*/

//////////////////// USER TUNING ////////////////////
uint32_t PULSES_90   = 433;   // left encoder pulses for 90°
int      TURN_DUTY   = 72;    // % of 255
const    uint32_t TURN_TIMEOUT_MS = 4000;
const    uint32_t SPIN_MS = 1200;
const    uint8_t  REP_TURNS = 3;

//////////////////// PINS (match your main build) ////////////////////
const int MOTOR_DIR_PINS[4] = {22, 24, 26, 30};  // M1..M4 DIR
const int MOTOR_PWM_PINS[4] = { 4,  5,  6,  7};  // M1..M4 PWM
const int LEFT_IDX[2]  = {0,1};
const int RIGHT_IDX[2] = {2,3};

// Encoders:
const int ENC_A_PIN = 2; // LEFT encoder -> D2 (PB25 / TIOA0 capture)
const int ENC_B_PIN = 3; // RIGHT encoder -> D3 (any interrupt-capable pin)

//////////////////// UTIL ////////////////////
inline int clamp255(int v){ return v<0?0:(v>255?255:v); }
void setDirLeft(bool f){ digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[0]], f?HIGH:LOW);
                         digitalWrite(MOTOR_DIR_PINS[LEFT_IDX[1]], f?HIGH:LOW); }
void setDirRight(bool f){digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[0]], f?HIGH:LOW);
                         digitalWrite(MOTOR_DIR_PINS[RIGHT_IDX[1]], f?HIGH:LOW); }
void driveLR(int L, int R){
  int Lp=clamp255(abs(L)), Rp=clamp255(abs(R));
  analogWrite(MOTOR_PWM_PINS[LEFT_IDX[0]],  Lp);
  analogWrite(MOTOR_PWM_PINS[LEFT_IDX[1]],  Lp);
  analogWrite(MOTOR_PWM_PINS[RIGHT_IDX[0]], Rp);
  analogWrite(MOTOR_PWM_PINS[RIGHT_IDX[1]], Rp);
  setDirLeft(L>=0); setDirRight(R>=0);
}
void stopMotors(){ driveLR(0,0); }

//////////////////// ENCODERS ////////////////////
// LEFT (D2) via TC0 capture — robust at speed
volatile uint32_t lastRA_A=0, pulsesL=0;
const uint32_t MIN_TICKS=2000, MAX_TICKS=1000000;
void TC0_Handler(){
  uint32_t sr = TC0->TC_CHANNEL[0].TC_SR;
  if (sr & TC_SR_LDRAS){
    uint32_t ra = TC0->TC_CHANNEL[0].TC_RA;
    if (lastRA_A){
      uint32_t dt = ra - lastRA_A;
      if (dt > MIN_TICKS && dt < MAX_TICKS) pulsesL++;
    }
    lastRA_A = ra;
  }
}
void encoderLeftInit(){
  PMC->PMC_PCER0 |= PMC_PCER0_PID27; // enable TC0 ch0
  PIOB->PIO_PDR  = PIO_PDR_P25;      // PB25 to peripheral
  PIOB->PIO_ABSR &= ~PIO_ABSR_P25;   // Peripheral A
  pinMode(ENC_A_PIN, INPUT);
  TC0->TC_CHANNEL[0].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK1 |
                               TC_CMR_ABETRG | TC_CMR_LDRA_RISING | TC_CMR_ETRGEDG_RISING;
  TC0->TC_CHANNEL[0].TC_CCR = TC_CCR_SWTRG | TC_CCR_CLKEN;
  TC0->TC_CHANNEL[0].TC_IER = TC_IER_LDRAS;
  NVIC_EnableIRQ(TC0_IRQn);
}

// RIGHT (D3) via simple interrupt on rising edge
volatile uint32_t pulsesR=0;
void isrRight(){ pulsesR++; }
void encoderRightInit(){
  pinMode(ENC_B_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_B_PIN), isrRight, RISING);
}

//////////////////// TURN CONTROL (CW spin = right turn) ////////////////////
void spinRightStart(){
  int pwm = map(constrain(TURN_DUTY,0,100), 0,100, 0,255);
  setDirLeft(true); setDirRight(false);
  analogWrite(MOTOR_PWM_PINS[LEFT_IDX[0]],  pwm);
  analogWrite(MOTOR_PWM_PINS[LEFT_IDX[1]],  pwm);
  analogWrite(MOTOR_PWM_PINS[RIGHT_IDX[0]], pwm);
  analogWrite(MOTOR_PWM_PINS[RIGHT_IDX[1]], pwm);
}

//////////////////// MODES ////////////////////
void zeroCounts(){ noInterrupts(); pulsesL=0; pulsesR=0; interrupts(); }

void modeManualPulse(){
  Serial.println(F("[UT2] Manual pulse test (10s). Spin wheels by hand."));
  zeroCounts();
  uint32_t t0=millis(), last=0;
  while (millis()-t0<10000){
    if (millis()-last>200){
      uint32_t l,r; noInterrupts(); l=pulsesL; r=pulsesR; interrupts();
      Serial.print(F("L=")); Serial.print(l);
      Serial.print(F("  R=")); Serial.println(r);
      last=millis();
    }
    if (Serial.available()){
      char c=Serial.read(); if (c=='x'||c=='X'){ Serial.println(F("[UT2] ABORTED")); return; }
    }
  }
  Serial.println(F("[UT2] Manual test done."));
}

void modeSpinMs(){
  Serial.print(F("[UT2] Open-loop spin RIGHT for ")); Serial.print(SPIN_MS); Serial.println(F(" ms"));
  zeroCounts();
  spinRightStart();
  delay(SPIN_MS);
  stopMotors();
  uint32_t l,r; noInterrupts(); l=pulsesL; r=pulsesR; interrupts();
  float lps = (1000.0f*l)/SPIN_MS, rps=(1000.0f*r)/SPIN_MS;
  Serial.print(F("Result: L pulses=")); Serial.print(l); Serial.print(F(" (")); Serial.print(lps,1); Serial.print(F("/s)  "));
  Serial.print(F("R pulses=")); Serial.print(r); Serial.print(F(" (")); Serial.print(rps,1); Serial.println(F("/s)"));
}

void modeTurn90(){
  Serial.print(F("[UT2] Closed-loop RIGHT 90° using LEFT target PULSES_90="));
  Serial.print(PULSES_90); Serial.print(F(", TURN_DUTY=")); Serial.print(TURN_DUTY); Serial.println(F("%)"));
  for (uint8_t i=1;i<=REP_TURNS;i++){
    Serial.print(F("  Trial ")); Serial.print(i); Serial.println(F(":"));
    zeroCounts();
    uint32_t t0=millis();
    spinRightStart();
    while (true){
      uint32_t l; noInterrupts(); l=pulsesL; interrupts();
      if (l>=PULSES_90) break;
      if (millis()-t0>TURN_TIMEOUT_MS){ Serial.println(F("    TIMEOUT before target.")); break; }
      if (Serial.available()){
        char c=Serial.read(); if (c=='x'||c=='X'){ stopMotors(); Serial.println(F("[UT2] ABORTED")); while(1){} }
      }
    }
    stopMotors();
    delay(120);
    uint32_t l=0,r=0; noInterrupts(); l=pulsesL; r=pulsesR; interrupts();
    uint32_t dt=millis()-t0;
    Serial.print(F("    L=")); Serial.print(l);
    Serial.print(F("  R=")); Serial.print(r);
    Serial.print(F("  time(ms)=")); Serial.print(dt);
    Serial.print(F("  hitTarget=")); Serial.println(l>=PULSES_90 ? F("yes") : F("no"));
  }
  Serial.println(F("Tuning: UNDER-rotate → raise TURN_DUTY or PULSES_90; OVER-rotate → lower them."));
}

//////////////////// SETUP/LOOP ////////////////////
void setup(){
  Serial.begin(115200); while(!Serial){}
  // Safe outputs
  for(int i=0;i<4;i++){ pinMode(MOTOR_DIR_PINS[i],OUTPUT); digitalWrite(MOTOR_DIR_PINS[i],LOW);
                        pinMode(MOTOR_PWM_PINS[i],OUTPUT); analogWrite(MOTOR_PWM_PINS[i],0); }
  stopMotors();

  encoderLeftInit();
  encoderRightInit();

  Serial.println(F("\n[UT2] Dual Encoders + 90° Right Turn"));
  Serial.println(F("Commands: m=manual pulses, s=spin(ms), t=turn 90°, x=STOP"));
  Serial.print  (F("PULSES_90=")); Serial.print(PULSES_90);
  Serial.print  (F("  TURN_DUTY=")); Serial.print(TURN_DUTY); Serial.println(F("%)"));
}

void loop(){
  if (!Serial.available()) return;
  char c=Serial.read();
  if (c=='x'||c=='X'){ stopMotors(); Serial.println(F("[UT2] Emergency stop. Halting.")); while(1){} }
  if (c=='m') modeManualPulse();
  else if (c=='s') modeSpinMs();
  else if (c=='t') modeTurn90();
}
