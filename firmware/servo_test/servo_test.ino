#include <Servo.h>

// Pin assignments
const int PITCH_PIN = 6;
const int YAW_PIN = 10;
const int PUMP_IN1 = 2;
const int PUMP_IN2 = 3;
const int VALVE_PIN = 4;

// Servo objects
Servo pitchServo;
Servo yawServo;

// Pitch angles
const int HORIZONTAL = 115;
const int PITCH_DOWN = 70;
const int PITCH_UP = 160;

// Continuous rotation servo settings
const int YAW_STOP = 1460;
const int YAW_RIGHT = 1560;
const int YAW_LEFT = 1360;

// Time for one revolution (requires calibration)
const unsigned long REV_TIME_RIGHT = 2000;
const unsigned long REV_TIME_LEFT = 2000;

void setup() {
    Serial.begin(115200);

    // Initialize pump and valve pins
    pinMode(PUMP_IN1, OUTPUT);
    pinMode(PUMP_IN2, OUTPUT);
    pinMode(VALVE_PIN, OUTPUT);

    digitalWrite(PUMP_IN1, LOW);
    digitalWrite(PUMP_IN2, LOW);
    digitalWrite(VALVE_PIN, LOW);

    // Initialize servos
    yawServo.attach(YAW_PIN);
    yawServo.writeMicroseconds(YAW_STOP);

    pitchServo.attach(PITCH_PIN);
    pitchServo.write(HORIZONTAL);

    delay(3000);

    // ===== TEST 1: YAW SERVO =====

    Serial.println("Rotating right 360 degrees");
    yawServo.writeMicroseconds(YAW_RIGHT);
    delay(REV_TIME_RIGHT);

    yawServo.writeMicroseconds(YAW_STOP);
    delay(2000);

    Serial.println("Rotating left 360 degrees");
    yawServo.writeMicroseconds(YAW_LEFT);
    delay(REV_TIME_LEFT);

    yawServo.writeMicroseconds(YAW_STOP);
    delay(2000);

    // ===== TEST 2: PITCH SERVO =====

    Serial.println("Tilting down 45 degrees");
    pitchServo.write(PITCH_DOWN);
    delay(2000);

    Serial.println("Tilting up 45 degrees");
    pitchServo.write(PITCH_UP);
    delay(2000);

    Serial.println("Returning to horizontal");
    pitchServo.write(HORIZONTAL);
    delay(2000);

    // ===== TEST 3: AIR PUMP =====

    Serial.println("Pump ON");
    digitalWrite(PUMP_IN1, HIGH);
    digitalWrite(PUMP_IN2, LOW);

    delay(30000);

    Serial.println("Pump OFF");
    digitalWrite(PUMP_IN1, LOW);
    digitalWrite(PUMP_IN2, LOW);

    delay(2000);

    // ===== TEST 4: SOLENOID VALVE =====

    for (int i = 0; i < 5; i++) {
        Serial.print("Valve cycle ");
        Serial.println(i + 1);

        digitalWrite(VALVE_PIN, HIGH);
        delay(1000);

        digitalWrite(VALVE_PIN, LOW);
        delay(1000);
    }

    // ===== TEST COMPLETE =====

    Serial.println("All tests completed.");
}

void loop() {
    // Empty so the test only runs once.
}
