// Turret servo control: reads commands from the Pi and drives the two servos.
// Protocol (ros2_ws/src/turret_serial/turret_serial/protocol.py), 115200 baud:
//
//     C <delta_elevation_deg> <base_speed>\n        e.g.  C 2.50 -0.300
//     F <ms>\n                                      e.g.  F 500
//     P <ms>\n                                      e.g.  P 10000   (P 0 = stop)
//
// delta_elevation_deg: added to the current pitch angle (+ = up), clamped to limits.
// base_speed: -1.0 (full right) .. 1.0 (full left), 0 = stop. Continuous yaw servo.
// F <ms>: shoot = open the valve for <ms> (capped at MAX_SHOT_MS), then close it.
//     Timed here with millis(), so aiming keeps running during the shot and the valve
//     closes even if the Pi stops talking. An F during a shot is ignored.
// Watchdog: no valid line for WATCHDOG_MS -> yaw stops (pitch holds), valve closes.
//
// Test by hand: Serial Monitor at 115200, line ending "Newline", type "C 5 0.5" or "F 300".
// P <ms>: run the air pump for <ms> (capped at MAX_PUMP_MS), restarting the timer if
//     it is already running. P 0 stops it.
// Air pump: runs for PUMP_STARTUP_MS after boot to pressurize, then stays off.
//     Non-blocking, so commands work meanwhile. Note: the Arduino reboots every
//     time the Pi opens the serial port, so starting the bridge runs it again.

#include <Servo.h>

// Pins
const int PITCH_PIN = 6;
const int YAW_PIN = 10;
const int PUMP_IN1 = 2;   // air pump: IN1 HIGH + IN2 LOW = on
const int PUMP_IN2 = 3;
const int VALVE_PIN = 4;  // HIGH = open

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
const unsigned long MAX_SHOT_MS = 1000;  // longest valve opening allowed
const unsigned long PUMP_STARTUP_MS = 20000;  // pump run time after boot
const unsigned long MAX_PUMP_MS = 60000;      // longest P command allowed

Servo pitchServo;
Servo yawServo;

float pitch = PITCH_START;
unsigned long lastCommandMs = 0;
bool stopped = true;

bool pumping = false;
unsigned long pumpStartMs = 0;
unsigned long pumpMs = 0;
bool shooting = false;
unsigned long shotStartMs = 0;
unsigned long shotMs = 0;

char line[LINE_MAX];
byte len = 0;

void setup() {
  pinMode(PUMP_IN1, OUTPUT);
  pinMode(PUMP_IN2, OUTPUT);
  pinMode(VALVE_PIN, OUTPUT);
  digitalWrite(PUMP_IN1, LOW);
  digitalWrite(PUMP_IN2, LOW);
  digitalWrite(VALVE_PIN, LOW);

  Serial.begin(BAUD);
  yawServo.attach(YAW_PIN);
  yawServo.writeMicroseconds(YAW_STOP);
  pitchServo.attach(PITCH_PIN);
  pitchServo.write(round(pitch));
  Serial.println(F("control ready"));

  // Pressurize: pump on now, loop() turns it off after PUMP_STARTUP_MS.
  startPump(PUMP_STARTUP_MS);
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

  // End of a pump run.
  if (pumping && millis() - pumpStartMs >= pumpMs) {
    stopPump();
  }

  // End of shot.
  if (shooting && millis() - shotStartMs >= shotMs) {
    closeValve();
    Serial.println(F("SHOT done"));
  }

  // Watchdog: the Pi stopped talking, stop spinning and stop shooting.
  if (!stopped && millis() - lastCommandMs > WATCHDOG_MS) {
    yawServo.writeMicroseconds(YAW_STOP);
    stopped = true;
    if (shooting) closeValve();
    Serial.println(F("WATCHDOG stop"));
  }
}

void startPump(unsigned long ms) {
  pumpMs = min(ms, MAX_PUMP_MS);
  pumpStartMs = millis();
  pumping = true;
  digitalWrite(PUMP_IN1, HIGH);
  digitalWrite(PUMP_IN2, LOW);
  Serial.print(F("PUMP on "));
  Serial.println(pumpMs);
}

void stopPump() {
  digitalWrite(PUMP_IN1, LOW);
  digitalWrite(PUMP_IN2, LOW);
  pumping = false;
  Serial.println(F("PUMP off"));
}

void handlePump(char *p) {
  char *end;
  long ms = strtol(p, &end, 10);
  if (end == p || ms < 0) { Serial.println(F("ERR bad pump ms")); return; }
  if (ms == 0) stopPump();
  else startPump((unsigned long)ms);
}

void closeValve() {
  digitalWrite(VALVE_PIN, LOW);
  shooting = false;
}

void handleFire(char *p) {
  char *end;
  long ms = strtol(p, &end, 10);
  if (end == p || ms <= 0) { Serial.println(F("ERR bad shot ms")); return; }
  if (shooting) { Serial.println(F("SHOT busy")); return; }
  shotMs = min((unsigned long)ms, MAX_SHOT_MS);
  shotStartMs = millis();
  shooting = true;
  digitalWrite(VALVE_PIN, HIGH);
  Serial.print(F("SHOT "));
  Serial.println(shotMs);
}

void handleLine(char *s) {
  Serial.print(F("IN "));
  Serial.println(s);

  if (s[0] == 'F' && s[1] == ' ') {
    handleFire(s + 2);
    return;
  }
  if (s[0] == 'P' && s[1] == ' ') {
    handlePump(s + 2);
    return;
  }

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
