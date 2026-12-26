// robotic arm (no-wrist) firmware - ESP32 DevKit + PCA9685
// laptop sends one line per frame over USB serial @115200:  A,<base>,<shoulder>,<elbow>,<gripper>\n   (degrees, 0-180)
// board answers "OK" once at boot. if no line arrives for 1s the arm holds still (watchdog).
// libraries: "Adafruit PWM Servo Driver Library" (Arduino library manager)
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pca(0x40);
const int SDA_PIN = 21, SCL_PIN = 22;

// joint table: PCA channel, min/max allowed angle (inside the collision sweep range), home angle, pulse at 0 and 180 deg (us)
struct Joint { uint8_t ch; float lo, hi, home; int us0, us180; };
Joint J[4] = {
  {0,  0, 180,  90, 500, 2500},   // base   (+-90 deg about home)
  {1, 10, 170,  90, 500, 2500},   // shoulder: tune lo/hi in stage N
  {2,  5, 175,  90, 500, 2500},   // elbow
  {4, 40, 140, 90, 500, 2500},    // gripper V2 (MG90S + rack, 1.8:1): 40 = jaws parallel (closed), 140 = about 55 deg open. find the real 'closed' angle in stage N, jaws must not be driven past parallel
};
float cur[4], target[4];
const float MAX_STEP = 2.0;          // deg per 20ms tick = 100 deg/s, keeps current spikes down
unsigned long lastRx = 0, lastTick = 0;
String line;

void writeJoint(int i, float deg) {
  float us = J[i].us0 + (J[i].us180 - J[i].us0) * deg / 180.0;
  pca.writeMicroseconds(J[i].ch, (uint16_t)us);
}

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  for (int i = 0; i < 4; i++) { cur[i] = target[i] = J[i].home; writeJoint(i, cur[i]); }
  Serial.println("OK");
}

void parse(const String &s) {
  if (!s.startsWith("A,")) return;
  float v[4]; int idx = 0, start = 2;
  for (int k = 2; k <= (int)s.length() && idx < 4; k++) {
    if (k == (int)s.length() || s[k] == ',') { v[idx++] = s.substring(start, k).toFloat(); start = k + 1; }
  }
  if (idx != 4) return;
  for (int i = 0; i < 4; i++) target[i] = constrain(v[i], J[i].lo, J[i].hi);
  lastRx = millis();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { parse(line); line = ""; } else if (c != '\r' && line.length() < 64) line += c;
  }
  if (millis() - lastRx > 1000) for (int i = 0; i < 4; i++) target[i] = cur[i];   // watchdog: hold
  if (millis() - lastTick >= 20) {
    lastTick = millis();
    for (int i = 0; i < 4; i++) {
      float d = constrain(target[i] - cur[i], -MAX_STEP, MAX_STEP);
      if (fabs(d) > 0.01) { cur[i] += d; writeJoint(i, cur[i]); }
    }
  }
}
