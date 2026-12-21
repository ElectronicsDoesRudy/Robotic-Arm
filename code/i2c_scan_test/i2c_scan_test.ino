// step 6 check: should print "found 0x40" (PCA9685). 0x70 may also show (all-call address), that's normal.
#include <Wire.h>
void setup() {
  Serial.begin(115200); Wire.begin(21, 22); delay(500);
  for (uint8_t a = 1; a < 127; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) Serial.printf("found 0x%02X\n", a); }
  Serial.println("scan done");
}
void loop() {}
