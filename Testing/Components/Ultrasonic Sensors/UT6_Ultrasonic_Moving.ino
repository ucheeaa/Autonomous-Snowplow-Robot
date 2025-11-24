/* UT6_Ultrasonic_Moving.ino
   Verify: while a moving obstacle passes through 5–15 cm, detection stays active.

   Wiring: TRIG=D8, ECHO=D9
   Serial: 115200
*/
const int TRIG=8, ECHO=9;
const float MIN_CM=5.0, MAX_CM=15.0;
const uint16_t SAMPLE_MS=50;   // 20 Hz
bool lastDet=false;

void setup(){
  Serial.begin(115200);
  pinMode(TRIG,OUTPUT); pinMode(ECHO,INPUT);
  Serial.println("\n[UT6] Moving obstacle detection (5–15 cm). Move object toward/away slowly.");
}

float readCM(){
  digitalWrite(TRIG,LOW); delayMicroseconds(2);
  digitalWrite(TRIG,HIGH); delayMicroseconds(10);
  digitalWrite(TRIG,LOW);
  long us=pulseIn(ECHO,HIGH,30000UL);
  if(!us) return -1;
  return (us*0.0343f)/2.0f;
}

void loop(){
  float cm=readCM();
  bool det=false;
  if(cm>0) det = (cm>=MIN_CM && cm<=MAX_CM);

  // edge logging (show when detection starts/stops)
  if(det!=lastDet){
    Serial.print(det? "[ENTER] " : "[EXIT]  ");
    Serial.print("d="); Serial.print(cm,1); Serial.println(" cm");
    lastDet=det;
  }

  // periodic trace
  static uint32_t t0=0; uint32_t now=millis();
  if(now-t0>=250){
    Serial.print("d="); Serial.print(cm<0? -1:cm,1);
    Serial.print(" cm  det="); Serial.println(det?1:0);
    t0=now;
  }
  delay(SAMPLE_MS);
}
