/* UT5_Ultrasonic_Fixed.ino
   Verify: within 5–15 cm of a fixed obstacle, the ultrasonic sensor detects it.

   Wiring: TRIG=D8, ECHO=D9
   Serial: 115200
*/
const int TRIG=8, ECHO=9;
const float MIN_CM=5.0, MAX_CM=15.0;

void setup(){
  Serial.begin(115200);
  pinMode(TRIG,OUTPUT); pinMode(ECHO,INPUT);
  Serial.println("\n[UT5] Fixed obstacle detection (5–15 cm). Place box at set distances.");
}

float readCM(){
  digitalWrite(TRIG,LOW); delayMicroseconds(2);
  digitalWrite(TRIG,HIGH); delayMicroseconds(10);
  digitalWrite(TRIG,LOW);
  long us=pulseIn(ECHO,HIGH,30000UL);            // 30 ms timeout
  if(!us) return -1;                             // no echo
  return (us*0.0343f)/2.0f;                      // cm
}

void loop(){
  float cm=readCM();
  if(cm<0){ Serial.println("No echo"); delay(200); return; }
  bool inRange=(cm>=MIN_CM && cm<=MAX_CM);
  Serial.print("d="); Serial.print(cm,1); Serial.print(" cm  ");
  Serial.println(inRange? "DETECTED (fixed)" : "no detect");
  delay(150);
}
