// Turret servo control: reads commands from the Pi and drives the two servos.
// Protocol (ros2_ws/src/turret_serial/turret_serial/protocol.py), 115200 baud:
//
//     C <delta_elevation_deg> <base_speed>\n        e.g.  C 2.50 -0.300
//
// delta_elevation_deg: added to the current pitch angle (+ = up), clamped to limits.
// base_speed: -1.0 (full right) .. 1.0 (full left), 0 = stop. Continuous yaw servo.
// Watchdog: no valid line for WATCHDOG_MS -> yaw stops (pitch holds).
//
// Test by hand: Serial Monitor at 115200, line ending "Newline", type "C 5 0.5".
// Pump and valve are not used here.

#include <Servo.h>

// Pins
const int PITCH_PIN = 6;
const int YAW_PIN = 10;

// Pitch (180 servo), degrees
const float PITCH_START = 115;   // horizontal
const float PITCH_MIN = 0;      // lowest allowed
const float PITCH_MAX = 180;     // highest allowed

// Yaw (continuous servo), microseconds
const int YAW_STOP = 1460;
const int YAW_RANGE = 100;       // us from stop to full speed (1360 = left, 1560 = right)

const long BAUD = 115200;
const unsigned long WATCHDOG_MS = 500;
const byte LINE_MAX = 32;

Servo pitchServo;
Servo yawServo;

float pitch = PITCH_START;
unsigned long lastCommandMs = 0;
bool stopped = true;

char line[LINE_MAX];
byte len = 0;

void setup() {
  Serial.begin(BAUD);
  yawServo.attach(YAW_PIN);
  yawServo.writeMicroseconds(YAW_STOP);
  pitchServo.attach(PITCH_PIN);
  pitchServo.write(round(pitch));
  Serial.println(F("control ready"));
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line[len] = '\0';
      handleLine(line);
      len = 0;
    } else if (len < LINE_MAX - 1) {
      line[len++] = c;
    } else {
      Serial.println(F("ERR line too long"));
      len = 0;
    }
  }

  // Watchdog: the Pi stopped talking, stop spinning.
  if (!stopped && millis() - lastCommandMs > WATCHDOG_MS) {
    yawServo.writeMicroseconds(YAW_STOP);
    stopped = true;
    Serial.println(F("WATCHDOG stop"));
  }
}

void handleLine(char *s) {
  Serial.print(F("IN "));
  Serial.println(s);

  // Arduino's sscanf has no %f, so parse with strtod.
  if (s[0] != 'C' || s[1] != ' ') {
    Serial.print(F("ERR unknown: "));
    Serial.println(s);
    return;
  }
  char *p = s + 2;
  char *end;
  float delta = strtod(p, &end);
  if (end == p) { Serial.println(F("ERR bad delta_elevation")); return; }
  p = end;
  float speed = strtod(p, &end);
  if (end == p) { Serial.println(F("ERR bad base_speed")); return; }

  // Pitch: relative move, clamped.
  pitch = constrain(pitch + delta, PITCH_MIN, PITCH_MAX);
  pitchServo.write(round(pitch));

  // Yaw: + speed = left = fewer microseconds.
  speed = constrain(speed, -1.0, 1.0);
  int yawUs = YAW_STOP - round(speed * YAW_RANGE);
  yawServo.writeMicroseconds(yawUs);

  lastCommandMs = millis();
  stopped = false;

  Serial.print(F("OK pitch="));
  Serial.print(pitch, 1);
  Serial.print(F(" yaw_us="));
  Serial.println(yawUs);
}
