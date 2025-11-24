// Unit test to ensure watchdog timer of 5 seconds has been correctly configured 
// Determines if watchdog timer correctly reboots after timer is set up

const int WDT_TIMEOUT = 1280;   // 5 second watchdog timer

void setup(){
  Serial.begin(115200);
  
  // Initialize Watchdog timer using registers
  WDT->WDT_MR = WDT_MR_WDRSTEN | WDT_MR_WDV(WDT_TIMEOUT) | WDT_MR_WDD(WDT_TIMEOUT);  
  Serial.println("Initialized Setup");
}

void loop() {
  // Sleep for a second without resetting watchdog timer
  delay(1000);
}
