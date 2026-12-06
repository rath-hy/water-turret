#include <Servo.h>

// ===== Pin assignments =====
const int PITCH_PIN = 6;
const int YAW_PIN   = 10;
const int PUMP_IN1  = 2;
const int PUMP_IN2  = 3;
const int VALVE_PIN = 4;

Servo pitchServo;
Servo yawServo;

// ===== Pitch angles =====
const int HORIZONTAL = 115;
const int PITCH_DOWN = 70;
const int PITCH_UP   = 160;

// ===== Continuous rotation yaw =====
const int YAW_STOP  = 1460;
const int YAW_RIGHT = 1560;
const int YAW_LEFT  = 1360;

// ===== Test settings =====
// Each yaw move is followed by an equal move the other way, so the turret
// ends where it started and hoses/wires don't wind up.
const int           SWEEP_CYCLES    = 5;
const unsigned long SWEEP_YAW_TIME  = 1000;   // ms per direction (~half turn if 2000 ms = 1 rev)
const int           SLAM_CYCLES     = 10;
const unsigned long SLAM_HOLD       = 400;    // ms between full-range jumps
const unsigned long JITTER_DURATION = 20000;  // ms of tracking-style motion
const unsigned long JITTER_PITCH_MS = 50;     // new pitch target every 50 ms
const unsigned long JITTER_YAW_MS   = 250;    // yaw flips direction every 250 ms

long minVcc = 99999;

// ---------------------------------------------------------------------------
// Reads the Arduino's own supply voltage (mV) using the internal 1.1 V
// reference. Works on ATmega328P boards (Uno, Nano). Accuracy is about +/-10%,
// so watch for DROPS rather than trusting the absolute number.
// ---------------------------------------------------------------------------
long readVcc() {
#if defined(__AVR_ATmega328P__)
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delay(2);
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  long result = ADC;
  return 1125300L / result;
#else
  return -1;
#endif
}

void sampleVcc() {
  long v = readVcc();
  if (v > 0 && v < minVcc) minVcc = v;
}

void startSection(const char *name) {
  minVcc = 99999;
  Serial.print(F("\n=== "));
  Serial.print(name);
  Serial.println(F(" ==="));
}

void endSection() {
  yawServo.writeMicroseconds(YAW_STOP);
  pitchServo.write(HORIZONTAL);
  Serial.print(F("Lowest Vcc during section: "));
  if (minVcc == 99999) Serial.println(F("n/a (board not supported)"));
  else { Serial.print(minVcc); Serial.println(F(" mV")); }
  delay(1500);
}

// Keep pump and valve OFF no matter what.
void pumpAndValveOff() {
  digitalWrite(PUMP_IN1, LOW);
  digitalWrite(PUMP_IN2, LOW);
  digitalWrite(VALVE_PIN, LOW);
}

// Moves both servos together for `duration` ms: yaw spins at yawUs while
// pitch sweeps smoothly from `fromAngle` to `toAngle`.
void sweepTogether(int yawUs, int fromAngle, int toAngle, unsigned long duration) {
  yawServo.writeMicroseconds(yawUs);
  unsigned long start = millis();
  while (millis() - start < duration) {
    unsigned long t = millis() - start;
    pitchServo.write(map(t, 0, duration, fromAngle, toAngle));
    sampleVcc();
    delay(10);
  }
  pitchServo.write(toAngle);
}

void setup() {
  Serial.begin(115200);

  pinMode(PUMP_IN1, OUTPUT);
  pinMode(PUMP_IN2, OUTPUT);
  pinMode(VALVE_PIN, OUTPUT);
  pumpAndValveOff();

  // If you see BOOT more than once while the test runs, the Arduino is
  // resetting -- almost always a power dip from the servos.
  Serial.println(F("\n##### BOOT #####"));
  Serial.print(F("Idle Vcc: "));
  Serial.print(readVcc());
  Serial.println(F(" mV"));

  yawServo.attach(YAW_PIN);
  yawServo.writeMicroseconds(YAW_STOP);
  pitchServo.attach(PITCH_PIN);
  pitchServo.write(HORIZONTAL);
  delay(3000);

  // ===== TEST 1: smooth simultaneous sweep =====
  startSection("TEST 1: yaw + pitch smooth sweep");
  pitchServo.write(PITCH_DOWN);
  delay(500);
  for (int i = 0; i < SWEEP_CYCLES; i++) {
    Serial.print(F("Sweep cycle ")); Serial.println(i + 1);
    sweepTogether(YAW_RIGHT, PITCH_DOWN, PITCH_UP, SWEEP_YAW_TIME);
    sweepTogether(YAW_LEFT,  PITCH_UP, PITCH_DOWN, SWEEP_YAW_TIME);
  }
  endSection();

  // ===== TEST 2: full-range jumps (worst-case current draw) =====
  startSection("TEST 2: simultaneous full-range jumps");
  for (int i = 0; i < SLAM_CYCLES; i++) {
    Serial.print(F("Jump cycle ")); Serial.println(i + 1);

    yawServo.writeMicroseconds(YAW_RIGHT);
    pitchServo.write(PITCH_UP);
    unsigned long s = millis();
    while (millis() - s < SLAM_HOLD) { sampleVcc(); }

    yawServo.writeMicroseconds(YAW_LEFT);
    pitchServo.write(PITCH_DOWN);
    s = millis();
    while (millis() - s < SLAM_HOLD) { sampleVcc(); }
  }
  endSection();

  // ===== TEST 3: tracking-style jitter =====
  startSection("TEST 3: tracking-style small fast moves");
  randomSeed(analogRead(A0));
  int pitch = HORIZONTAL;
  bool yawRight = true;
  unsigned long start = millis();
  unsigned long lastPitch = 0, lastYaw = 0, lastReport = 0;
  yawServo.writeMicroseconds(YAW_RIGHT);

  while (millis() - start < JITTER_DURATION) {
    unsigned long now = millis();

    if (now - lastPitch >= JITTER_PITCH_MS) {
      pitch = constrain(pitch + random(-10, 11), PITCH_DOWN, PITCH_UP);
      pitchServo.write(pitch);
      lastPitch = now;
    }
    if (now - lastYaw >= JITTER_YAW_MS) {
      yawRight = !yawRight;  // alternate so net rotation stays ~zero
      yawServo.writeMicroseconds(yawRight ? YAW_RIGHT : YAW_LEFT);
      lastYaw = now;
    }
    if (now - lastReport >= 2000) {
      Serial.print(F("  t=")); Serial.print((now - start) / 1000);
      Serial.print(F("s  pitch=")); Serial.print(pitch);
      Serial.print(F("  Vcc=")); Serial.println(readVcc());
      lastReport = now;
    }
    sampleVcc();
  }
  endSection();

  // ===== DONE =====
  yawServo.writeMicroseconds(YAW_STOP);
  pitchServo.write(HORIZONTAL);
  pumpAndValveOff();
  Serial.println(F("\nAll servo tests completed. Pump and valve stayed OFF."));
}

void loop() {
  // Re-assert pump/valve off forever, just in case.
  pumpAndValveOff();
}
