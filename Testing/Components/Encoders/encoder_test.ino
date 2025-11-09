// encoder_test.ino
// Arduino Due encoder unit test using TC0 Ch.0 (pin D2 = PB25 = TIOA0)
// Verifies that encoder pulses are being detected and counted correctly.
//
// Functionality:
// - Prints live pulse count every 0.25s
// - Type 'r' in Serial Monitor to reset pulse count
// - Rotate wheel slowly forward/backward to see live increments
//
// Hardware:
// - Connect encoder A channel to D2 (through level shifter if >3.3V)
// - Common GND between encoder and Arduino Due

const int ENC_A_PIN = 2;
volatile uint32_t pulses = 0, lastRA = 0;

// Debounce range for valid pulses (tune if noisy)
const uint32_t MIN_TICKS = 2000;     // ~47.6 µs
const uint32_t MAX_TICKS = 1000000;  // ~23.8 ms

// --- Interrupt handler for Timer Counter 0 Channel 0 ---
void TC0_Handler() {
  uint32_t sr = TC0->TC_CHANNEL[0].TC_SR;
  if (sr & TC_SR_LDRAS) { // Rising edge captured
    uint32_t ra = TC0->TC_CHANNEL[0].TC_RA;
    if (lastRA) {
      uint32_t dt = ra - lastRA;
      if (dt > MIN_TICKS && dt < MAX_TICKS) pulses++;
    }
    lastRA = ra;
  }
}

// --- Encoder initialization ---
void encoderInit() {
  PMC->PMC_PCER0 |= PMC_PCER0_PID27;  // Enable TC0 channel 0 clock
  PIOB->PIO_PDR  = PIO_PDR_P25;       // Disable GPIO on PB25
  PIOB->PIO_ABSR &= ~PIO_ABSR_P25;    // Peripheral A
  pinMode(ENC_A_PIN, INPUT);

  // Configure TC0 Ch.0 to capture rising edges on TIOA0
  TC0->TC_CHANNEL[0].TC_CMR = TC_CMR_TCCLKS_TIMER_CLOCK1 | 
                              TC_CMR_ABETRG | 
                              TC_CMR_LDRA_RISING | 
                              TC_CMR_ETRGEDG_RISING;
  TC0->TC_CHANNEL[0].TC_CCR = TC_CCR_SWTRG | TC_CCR_CLKEN;
  TC0->TC_CHANNEL[0].TC_IER = TC_IER_LDRAS;
  NVIC_EnableIRQ(TC0_IRQn);
}

void setup() {
  Serial.begin(115200);
  delay(100);
  encoderInit();
  Serial.println(F("[Encoder Test]"));
  Serial.println(F("Rotate the wheel slowly. Counts will increase."));
  Serial.println(F("Type 'r' to reset the pulse count."));
  Serial.println(F("Ensure common GND between Arduino and encoder."));
}

void loop() {
  if (Serial.available() && Serial.read() == 'r') {
    noInterrupts();
    pulses = 0;
    interrupts();
    Serial.println(F("Pulse count reset to 0."));
  }

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 250) {  // print every 250ms
    lastPrint = millis();
    Serial.print(F("Pulses: "));
    Serial.println(pulses);
  }
}
