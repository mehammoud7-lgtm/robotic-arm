// Receives lines "S,a1,a2,a3,a4,a5\n" (degrees 0..180) over USB serial @115200
// and drives 5 servos with smooth slew-rate limiting. Arduino Uno/Nano/Mega.
#include <Servo.h>

const uint8_t N = 5;
const uint8_t PINS[N] = {3, 5, 6, 9, 10};      // joint1, joint2, joint3, joint4, gripper
const int HOME[N] = {90, 90, 90, 90, 20};
const int STEP_DEG = 2;                        // max degrees per tick
const unsigned long TICK_MS = 15;

Servo servos[N];
int cur[N], target[N];
String buf;
unsigned long lastTick = 0;

void applyLine(const String &s) {
  if (!s.startsWith("S,")) return;
  int vals[N], idx = 0, start = 2;
  while (idx < N && start <= (int)s.length()) {
    int comma = s.indexOf(',', start);
    if (comma < 0) comma = s.length();
    vals[idx++] = constrain(s.substring(start, comma).toInt(), 0, 180);
    start = comma + 1;
  }
  if (idx == N) {
    for (uint8_t i = 0; i < N; i++) target[i] = vals[i];
    Serial.println("OK");
  }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < N; i++) {
    cur[i] = target[i] = HOME[i];
    servos[i].attach(PINS[i]);
    servos[i].write(cur[i]);
  }
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') { applyLine(buf); buf = ""; }
    else if (c != '\r' && buf.length() < 64) buf += c;
  }
  if (millis() - lastTick >= TICK_MS) {
    lastTick = millis();
    for (uint8_t i = 0; i < N; i++) {
      if (cur[i] < target[i]) cur[i] = min(cur[i] + STEP_DEG, target[i]);
      else if (cur[i] > target[i]) cur[i] = max(cur[i] - STEP_DEG, target[i]);
      servos[i].write(cur[i]);
    }
  }
}
