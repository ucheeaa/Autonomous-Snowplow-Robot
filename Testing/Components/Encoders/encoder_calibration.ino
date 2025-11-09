/*
  encoder_calibration.ino  (Arduino Due)

  Goal: measure pulses per wheel revolution (manual), then compute:
        - distance per pulse (cm/pulse)
        - example: pulses for 10 cm
        - (optional) estimate pulses for 90° spin using geometry

  Hardware:
    - Wheel encoder to D2 (PB25 / TIOA0) → rising edges counted via Timer Counter capture
    - Spin/drive motors NOT required (rotate wheel by hand)

  Serial @115200 commands:
    z : zero pulse counter
    m : mark toggle (start/stop one full revolution) → prints pulses/rev & cm/pulse
    p : print live pulse count snapshot
    g : print geometry-based 90° estimate (uses B_CM, CHI, WHEEL_DIAMETER_CM)
*/

//////////////////// USER INPUTS ////////////////////
const float WHEEL_DIAMETER_CM = 6.0f;  // your wheel diameter (measure rubber-to-rubber)
const float B_CM              = 12.0f; // track width (center-to-center)
const float CHI               = 1.48f; // skid factor from your notes

// Example helper: show pulses for this distance
const float EXAMPLE_DISTANCE_CM = 10.0f;

//////////////////// Encoder on D2 (PB25 / TIOA0) ////////////////////
const int ENC_A_PIN = 2;
volatile uint32_t pulses = 0, lastRA = 0;

// Debounce window (42 MHz TC): ~47.6 µs .. 23.8 ms
const uint32_t MIN_TICKS = 2000;
const uint32_t MAX_TICKS = 1000000;

void TC0_Handler(){
  uint32_t sr = TC0->TC_CHANNEL[0].TC_SR;
  if (sr & TC_SR_LDRAS){
    uint32_t ra = TC0->TC_CHANNEL[0].TC_RA;
    if (lastRA){
      uint32_t dt = ra - lastRA;
      if (dt > MIN_TICKS && dt < MAX_TICKS) pulses++;
    }
    lastRA = ra;
  }
}

void encoderInit(){
  PMC->PMC_PCER0 |= PMC_PCER0_PID27;            // enable TC0 ch0
  PIOB->PIO_PDR  = PIO_PDR_P25;                 // PB25 → peripheral
  PIOB->PIO_ABSR &= ~PIO_ABSR_P25;              // Peripheral A (TIOA0)
  pinMode(ENC_A_PIN, INPUT);

  TC0->TC_CHANNEL[0].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK1 | // TCLK1 = MCK/2 = 42 MHz
                               TC_CMR_ABETRG               | // TIOA is external trigger
                               TC_CMR_LDRA_RISING          | // load RA on rising edge
                               TC_CMR_ETRGEDG_RISING;        // trigger on rising
  TC0->TC_CHANNEL[0].TC_CCR = TC_CCR_SWTRG | TC_CCR_CLKEN;
  TC0->TC_CHANNEL[0].TC_IER = TC_IER_LDRAS;
  NVIC_EnableIRQ(TC0_IRQn);
}

//////////////////// Math helpers ////////////////////
float circumference_cm(){ return 3.1415926535f * WHEEL_DIAMETER_CM; }

void printBanner(){
  Serial.println(F("\n== Encoder Calibration (Due, D2 capture) =="));
  Serial.print(F("Wheel D = ")); Serial.print(WHEEL_DIAMETER_CM); Serial.println(F(" cm"));
  Serial.print(F("Track B = ")); Serial.print(B_CM);              Serial.println(F(" cm"));
  Serial.print(F("Skid  CHI = ")); Serial.println(CHI);
  Serial.println(F("\nCommands:"));
  Serial.println(F("  z : zero pulse counter"));
  Serial.println(F("  m : mark toggle (start/stop one full wheel revolution)"));
  Serial.println(F("  p : print live pulse count"));
  Serial.println(F("  g : estimate pulses for 90° spin (uses B, CHI, D)"));
  Serial.println(F("\nHow-to for pulses/rev:"));
  Serial.println(F("  1) Press 'z' to zero."));
  Serial.println(F("  2) Press 'm' to MARK START, rotate the wheel exactly ONE revolution by hand."));
  Serial.println(F("  3) Press 'm' again to MARK END → results printed.\n"));
}

//////////////////// Mark logic ////////////////////
bool markActive = false;
uint32_t markStart = 0;

void startMark(){
  noInterrupts(); markStart = pulses; interrupts();
  markActive = true;
  Serial.println(F("[MARK] Start — rotate wheel exactly ONE full revolution..."));
}
void endMark(){
  uint32_t start, now;
  noInterrupts(); start = markStart; now = pulses; interrupts();
  markActive = false;

  uint32_t dP = (now >= start) ? (now - start) : 0;
  float C  = circumference_cm();
  float cm_per_pulse = (dP > 0) ? (C / dP) : 0.0f;
  float pulses_per_10cm = (cm_per_pulse > 0) ? (EXAMPLE_DISTANCE_CM / cm_per_pulse) : 0;

  Serial.println(F("[MARK] End"));
  Serial.print(F("Pulses per revolution: ")); Serial.println(dP);
  Serial.print(F("Wheel circumference:   ")); Serial.print(C, 3); Serial.println(F(" cm"));
  Serial.print(F("Distance per pulse:    ")); Serial.print(cm_per_pulse, 5); Serial.println(F(" cm/pulse"));
  Serial.print(F("Pulses for ")); Serial.print(EXAMPLE_DISTANCE_CM);
  Serial.print(F(" cm: ")); Serial.println(pulses_per_10cm, 2);
  Serial.println(F("→ Use these in your motion code (distance drive / turns)."));
}

void print90degEstimate(){
  // For an in-place spin with skid factor:
  // arc per wheel for 90° ≈ (π/2) * (CHI * B/2)
  float C     = circumference_cm();
  float X0_cm = CHI * (B_CM * 0.5f);
  float arc90 = (3.1415926535f * 0.5f) * X0_cm;      // cm traveled by wheel for 90°
  Serial.println(F("[Geometry] 90° estimate:"));
  Serial.print(F("Wheel arc ~ ")); Serial.print(arc90, 3); Serial.println(F(" cm for 90°"));

  // Need pulses/rev from your last measurement
  Serial.println(F("If you already measured pulses/rev with 'm':"));
  Serial.println(F("  PULSES_90 ≈ (arc90 / circumference) * pulses_per_rev"));
  Serial.println(F("Plug your pulses_per_rev & compute once; then hard-code PULSES_90."));
}

//////////////////// Setup/Loop ////////////////////
void setup(){
  Serial.begin(115200);
  delay(50);
  encoderInit();
  printBanner();
}

void loop(){
  if (Serial.available()){
    char c = Serial.read();
    switch(c){
      case 'z': noInterrupts(); pulses = 0; interrupts();
                Serial.println(F("[Zero] pulses = 0")); break;

      case 'm': if (!markActive) startMark(); else endMark(); break;

      case 'p': { uint32_t snap; noInterrupts(); snap = pulses; interrupts();
                  Serial.print(F("[Pulses] ")); Serial.println(snap); } break;

      case 'g': print90degEstimate(); break;

      default: break;
    }
  }

  // Optional: periodic live count
  static uint32_t t0=0;
  if (millis() - t0 > 250){
    t0 = millis();
    uint32_t snap; noInterrupts(); snap = pulses; interrupts();
    Serial.print(F("live=")); Serial.println(snap);
  }
}
