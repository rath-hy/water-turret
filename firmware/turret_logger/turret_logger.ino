// Turret command logger: reads the serial protocol and prints what it parsed.
// No servos yet. Matches ros2_ws/src/turret_serial/turret_serial/protocol.py:
//
//     C <delta_elevation_deg> <base_speed>\n        e.g.  C 2.50 -0.300
//
// Test by hand: Serial Monitor at 115200 baud, line ending "Newline", type "C 2.5 -0.3".

const long BAUD = 115200;
const byte LINE_MAX = 32;

char line[LINE_MAX];
byte len = 0;

void setup() {
  Serial.begin(BAUD);
  Serial.println(F("turret_logger ready"));
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r') continue;           // ignore CR if the sender uses CRLF
    if (c == '\n') {
      line[len] = '\0';
      handleLine(line);
      len = 0;
    } else if (len < LINE_MAX - 1) {
      line[len++] = c;
    } else {
      Serial.println(F("ERR line too long"));
      len = 0;                         // drop it and start over
    }
  }
}

void handleLine(char *s) {
  // Arduino's sscanf has no %f, so parse with strtod.
  if (s[0] != 'C' || s[1] != ' ') {
    Serial.print(F("ERR unknown: "));
    Serial.println(s);
    return;
  }
  char *p = s + 2;
  char *end;
  double delta_elev = strtod(p, &end);
  if (end == p) { Serial.println(F("ERR bad delta_elevation")); return; }
  p = end;
  double base_speed = strtod(p, &end);
  if (end == p) { Serial.println(F("ERR bad base_speed")); return; }

  Serial.print(F("CMD delta_elev="));
  Serial.print(delta_elev, 2);
  Serial.print(F(" deg  base_speed="));
  Serial.println(base_speed, 3);
}
