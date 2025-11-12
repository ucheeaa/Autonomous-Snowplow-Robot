/*
  UT3_SpeedCap_0p30ms_Log.ino
  Purpose: Verify robot speed cap ≤ 0.30 m/s over a 2-minute enclosed-path run.
  Action: Press 'g' to start 120s logging. Reports 1 Hz speed, then summary + PASS/FAIL.
  Safety: 'x' = emergency halt (just stops logging; does not control motors).

  >>> SET THESE THREE CALIB VALUES <<<
    WHEEL_DIAMETER_M        : e.g., 0.065 for 65 mm wheels
    TICKS_PER_WHEEL_REV_L/R : encoder ticks per *wheel* revolution (after gearing)
*/

//////////////////// CALIB (EDIT) ////////////////////
const float    WHEEL_DIAMETER_M        = 0.065f; // <-- set exact
const uint32_t TICKS_PER_WHEEL_REV_L   = 20;     // <-- set exact
const uint32_t TICKS_PER_WHEEL_REV_R   = 20;     // <-- set exact

//////////////////// LIMITS ////////////////////
const float SPEED_CAP_MS = 0.30f;   // required limit
const uint32_t TEST_SECONDS = 120;  // 2 minutes

//////////////////// ENCODERS ////////////////////
// Left on D2 via TC0 capture (same as UT2)
const int ENC_L_PIN = 2;
volatile uint32_t lastRA_L=0, ticksL=0;
const uint32_t MIN_TICKS=2000, MAX_TICKS=1000000;
void TC0_Handler(){
  uint32_t sr = TC0->TC_CHANNEL[0].TC_SR;
  if (sr & TC_SR_LDRAS){
    uint32_t ra = TC0->TC_CHANNEL[0].TC_RA;
    if (lastRA_L){
      uint32_t dt = ra - lastRA_L;
      if (dt > MIN_TICKS && dt < MAX_TICKS) ticksL++;
    }
    lastRA_L = ra;
  }
}
void encLeftInit(){
  PMC->PMC_PCER0 |= PMC_PCER0_PID27;
  PIOB->PIO_PDR  = PIO_PDR_P25;
  PIOB->PIO_ABSR &= ~PIO_ABSR_P25;  // Peripheral A
  pinMode(ENC_L_PIN, INPUT);
  TC0->TC_CHANNEL[0].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK1 |
                               TC_CMR_ABETRG | TC_CMR_LDRA_RISING | TC_CMR_ETRGEDG_RISING;
  TC0->TC_CHANNEL[0].TC_CCR = TC_CCR_SWTRG | TC_CCR_CLKEN;
  TC0->TC_CHANNEL[0].TC_IER = TC_IER_LDRAS;
  NVIC_EnableIRQ(TC0_IRQn);
}
// Right on D3 via attachInterrupt
const int ENC_R_PIN = 3;
volatile uint32_t ticksR=0;
void isrRight(){ ticksR++; }
void encRightInit(){
  pinMode(ENC_R_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_R_PIN), isrRight, RISING);
}

//////////////////// SPEED MATH ////////////////////
const float PI_F = 3.14159265f;
const float CIRCUM_M = PI_F * WHEEL_DIAMETER_M;
const float M_PER_TICK_L = CIRCUM_M / (float)TICKS_PER_WHEEL_REV_L;
const float M_PER_TICK_R = CIRCUM_M / (float)TICKS_PER_WHEEL_REV_R;

void zeroTicks(){ noInterrupts(); ticksL=0; ticksR=0; interrupts(); }

//////////////////// TEST STATE ////////////////////
bool testing=false;
uint32_t startMs=0, lastSecMark=0, secs=0;
uint32_t prevTicksL=0, prevTicksR=0;
float totalDistM=0.0f, maxSpeed=0.0f;

void beginTest(){
  zeroTicks();
  prevTicksL = prevTicksR = 0;
  totalDistM = 0.0f; maxSpeed = 0.0f;
  secs = 0;
  startMs = lastSecMark = millis();
  testing = true;
  Serial.println(F("[UT3] Started 120s speed logging (1 Hz). Press 'x' to abort logging."));
}

void endTest(bool aborted){
  float avgSpeed = (secs>0) ? (totalDistM / (float)secs) : 0.0f;
  Serial.println(F("\n[UT3] Summary:"));
  Serial.print  (F("  Duration (s): ")); Serial.println(secs);
  Serial.print  (F("  Total dist (m): ")); Serial.println(totalDistM, 3);
  Serial.print  (F("  Avg speed (m/s): ")); Serial.println(avgSpeed, 3);
  Serial.print  (F("  Max inst. speed (m/s): ")); Serial.println(maxSpeed, 3);

  bool pass = (maxSpeed <= SPEED_CAP_MS + 1e-6) && (avgSpeed <= SPEED_CAP_MS + 1e-6);
  Serial.print(F("  Verdict: ")); Serial.println(pass ? F("PASS") : F("FAIL"));
  if (aborted) Serial.println(F("  Note: Aborted early by user."));
  testing=false;
}

//////////////////// ARDUINO ////////////////////
void setup(){
  Serial.begin(115200);
  while(!Serial){}
  encLeftInit();
  encRightInit();

  Serial.println(F("\n[UT3] Speed Capacity Limit Check (≤ 0.30 m/s for 120 s)"));
  Serial.println(F("Controls: g=start  x=abort"));
  Serial.print  (F("Wheel D (m): ")); Serial.println(WHEEL_DIAMETER_M,3);
  Serial.print  (F("Ticks/rev L,R: ")); Serial.print(TICKS_PER_WHEEL_REV_L); Serial.print(F(", "));
  Serial.println(TICKS_PER_WHEEL_REV_R);
}

void loop(){
  if (Serial.available()){
    char c = Serial.read();
    if (c=='g' && !testing) beginTest();
    if ((c=='x' || c=='X') && testing){ endTest(true); }
  }
  if (!testing) return;

  uint32_t now = millis();
  if (now - lastSecMark >= 1000){
    lastSecMark += 1000; // 1 Hz
    secs++;

    // read tick deltas safely
    uint32_t l,r; noInterrupts(); l=ticksL; r=ticksR; interrupts();
    uint32_t dL = l - prevTicksL;
    uint32_t dR = r - prevTicksR;
    prevTicksL = l; prevTicksR = r;

    // distance in the last 1 s (use average of wheels, absolute)
    float dLm = dL * M_PER_TICK_L;
    float dRm = dR * M_PER_TICK_R;
    float dAvg = 0.5f * (dLm + dRm);
    totalDistM += dAvg;

    // speed over last second
    float instSpeed = dAvg / 1.0f; // m/s
    if (instSpeed > maxSpeed) maxSpeed = instSpeed;

    Serial.print(F("[s=")); Serial.print(secs); Serial.print(F("] "));
    Serial.print(F("dL=")); Serial.print(dL); Serial.print(F(" dR=")); Serial.print(dR);
    Serial.print(F("  v=")); Serial.print(instSpeed,3); Serial.print(F(" m/s"));
    Serial.print(F("  dist_total=")); Serial.print(totalDistM,3); Serial.println(F(" m"));

    if (secs >= TEST_SECONDS) endTest(false);
  }
}
