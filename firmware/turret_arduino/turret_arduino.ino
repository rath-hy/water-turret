// Water turret — Arduino Uno firmware.
//
// Deliberately dumb: all calibration (angles -> pulse widths, speed -> pump
// duty) happens on the Pi as ROS parameters. This sketch only applies raw
// pulse widths and a PWM duty, and stops everything if the Pi goes quiet.
//
// Protocol (115200 baud, ASCII, newline-terminated) — see
// ros2_ws/src/turret_hardware/turret_hardware/protocol.py:
//   C <base_us> <elev_us> <pump_duty>   set servos (µs) and pump (0-255)
//   S                                   stop base + pump
// Replies: "READY" at boot, "ERR <reason>" on a bad line.
//
// Test by hand from the Serial Monitor (set line ending to "Newline"):
//   C 1500 1500 0    -> base stopped, elevation centered, pump off
//   C 1600 1500 0    -> base turns slowly (stops after 500 ms: watchdog)

#include <Servo.h>

// ---- Wiring (change to match the build) -----------------------------------
const uint8_t BASE_SERVO_PIN = 9;
const uint8_t ELEV_SERVO_PIN = 10;
const uint8_t PUMP_PIN = 5;  // PWM pin -> MOSFET gate / motor driver

// ---- Safety ---------------------------------------------------------------
const unsigned long WATCHDOG_MS = 500;
const int PULSE_MIN = 400, PULSE_MAX = 2600;  // same bounds as protocol.py
const int BASE_STOP_US = 1500;                // only used for the stop state

Servo baseServo;
Servo elevServo;

char line[48];
uint8_t lineLen = 0;
unsigned long lastCommandMs = 0;
bool stopped = true;

void stopAll() {
  baseServo.writeMicroseconds(BASE_STOP_US);
  analogWrite(PUMP_PIN, 0);
  stopped = true;
}

void handleLine(char *s) {
  if (s[0] == 'S' && s[1] == '\0') {
    stopAll();
    return;
  }
  long baseUs, elevUs, duty;
  if (sscanf(s, "C %ld %ld %ld", &baseUs, &elevUs, &duty) != 3) {
    Serial.println(F("ERR parse"));
    return;
  }
  if (baseUs < PULSE_MIN || baseUs > PULSE_MAX || elevUs < PULSE_MIN ||
      elevUs > PULSE_MAX || duty < 0 || duty > 255) {
    Serial.println(F("ERR range"));
    return;
  }
  baseServo.writeMicroseconds((int)baseUs);
  elevServo.writeMicroseconds((int)elevUs);
  analogWrite(PUMP_PIN, (int)duty);
  lastCommandMs = millis();
  stopped = false;
}

void setup() {
  pinMode(PUMP_PIN, OUTPUT);
  analogWrite(PUMP_PIN, 0);
  baseServo.attach(BASE_SERVO_PIN);
  elevServo.attach(ELEV_SERVO_PIN);
  stopAll();
  Serial.begin(115200);
  Serial.println(F("READY"));
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line[lineLen] = '\0';
      if (lineLen > 0) handleLine(line);
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    } else {
      lineLen = 0;  // overlong line: drop it
      Serial.println(F("ERR overflow"));
    }
  }

  // Watchdog: the Pi resends commands at ~20 Hz; silence means trouble.
  if (!stopped && millis() - lastCommandMs > WATCHDOG_MS) {
    stopAll();
  }
}
