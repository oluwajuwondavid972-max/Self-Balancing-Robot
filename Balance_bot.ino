
#include <Wire.h>
#include <PID_v1.h>
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

// ==========================================
// MPU6050
// ==========================================
MPU6050 mpu;

bool dmpReady = false;
uint8_t devStatus;
uint8_t mpuIntStatus;
uint16_t packetSize;
uint16_t fifoCount;
uint8_t fifoBuffer[64];

Quaternion q;
VectorFloat gravity;
float ypr[3];

volatile bool mpuInterrupt = false;

// ==========================================
// YOUR ACTUAL UPRIGHT ANGLE
// ==========================================
// Adjust this in +/-0.2 increments if the robot drifts.
const double BALANCE_ANGLE = 178.90;

// ==========================================
// PID SETTINGS
// ==========================================
// Ki is set to 0.0 to prevent runaway acceleration crashes.
double Kp = 8.5;
double Ki = 250.0;
double Kd = 0.8;
// parameters subject to change in the testing stage
// ==========================================
// PID VARIABLES
// ==========================================
double setpoint = 0.0;
double input = 0.0;
double output = 0.0;

PID pid(&input, &output, &setpoint, Kp, Ki, Kd, REVERSE);

// ==========================================
// MOTOR PINS & PWM LIMITS
// ==========================================
const int AIN1 = 3;
const int AIN2 = 5;
const int BIN1 = 6;
const int BIN2 = 9;

const int MAX_PWM = 255;
const int MIN_PWM_DEADBAND = 45;

// ==========================================
// MPU INTERRUPT
// ==========================================
void dmpDataReady() {
    mpuInterrupt = true;
}

// ==========================================
// STOP MOTORS
// ==========================================
void stopMotors() {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
}

// ==========================================
// MOTOR CONTROL
// ==========================================
void moveMotors(double speed) {

    // Safety cutoff: Stop spinning if the robot
    // falls beyond 35 degrees.
    if (abs(input) > 35.0) {
        stopMotors();
        return;
    }

    int mag = abs((int)speed);

    // Deadband thresholding.
    if (mag < 2) {
        stopMotors();
        return;
    }

    // Map small signals above motor deadband friction.
    int pwm = map(mag, 0, MAX_PWM, MIN_PWM_DEADBAND, MAX_PWM);
    pwm = constrain(pwm, 0, MAX_PWM);

    // FORWARD
    if (speed > 0) {
        digitalWrite(AIN1, LOW);
        analogWrite(AIN2, pwm);

        digitalWrite(BIN1, LOW);
        analogWrite(BIN2, pwm);
    }

    // BACKWARD
    else {
        analogWrite(AIN1, pwm);
        digitalWrite(AIN2, LOW);

        analogWrite(BIN1, pwm);
        digitalWrite(BIN2, LOW);
    }
}

// ==========================================
// SETUP
// ==========================================
void setup() {

    Serial.begin(115200);

    pinMode(AIN1, OUTPUT);
    pinMode(AIN2, OUTPUT);
    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);

    stopMotors();

    Wire.begin();
    Wire.setClock(400000);  // 400kHz fast I2C bus

    mpu.initialize();

    if (!mpu.testConnection()) {
        Serial.println(F("MPU6050 CONNECTION FAILED!"));

        while (1) {
            stopMotors();
        }
    }

    devStatus = mpu.dmpInitialize();

    // MPU Offsets
    mpu.setXGyroOffset(0);
    mpu.setYGyroOffset(0);
    mpu.setZGyroOffset(0);
    mpu.setZAccelOffset(0);

    if (devStatus == 0) {

        mpu.setDMPEnabled(true);

        attachInterrupt(
            digitalPinToInterrupt(2),
            dmpDataReady,
            RISING
        );

        mpuIntStatus = mpu.getIntStatus();
        packetSize = mpu.dmpGetFIFOPacketSize();

        dmpReady = true;

    } else {

        Serial.print(F("DMP FAILED: "));
        Serial.println(devStatus);

        while (1) {
            stopMotors();
        }
    }

    // Configure PID Library
    pid.SetOutputLimits(-MAX_PWM, MAX_PWM);
    pid.SetSampleTime(10);
    pid.SetMode(AUTOMATIC);

    Serial.println(F("SYSTEM READY"));
}

// ==========================================
// LOOP
// ==========================================
void loop() {

    if (!dmpReady) {
        return;
    }

    // Wait for new MPU data interrupt.
    if (!mpuInterrupt && fifoCount < packetSize) {
        return;
    }

    mpuInterrupt = false;

    mpuIntStatus = mpu.getIntStatus();
    fifoCount = mpu.getFIFOCount();

    // Handle FIFO overflow.
    if ((mpuIntStatus & 0x10) || fifoCount >= 1024) {
        mpu.resetFIFO();
        return;
    }

    // Non-blocking packet check.
    if (fifoCount < packetSize) {
        return;
    }

    // Read packet.
    mpu.getFIFOBytes(fifoBuffer, packetSize);

    // Compute orientation.
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

    // Pitch angle in degrees.
    double rawAngle = ypr[1] * 180.0 / M_PI;

    // Center angle around balance setpoint.
    input = rawAngle - BALANCE_ANGLE;

    // Handle -180 / +180 boundary wrap.
    if (input > 180.0) {
        input -= 360.0;
    }

    if (input < -180.0) {
        input += 360.0;
    }

    // Compute PID and drive motors.
    pid.Compute();
    moveMotors(output);

    // Non-blocking Serial Telemetry.
    // Prints once every 100ms.
    static unsigned long lastPrint = 0;

    if (millis() - lastPrint >= 100) {

        lastPrint = millis();

        Serial.print(F("Angle: "));
        Serial.print(input, 2);

        Serial.print(F(" | PWM Out: "));
        Serial.println(output, 2);
    }
}
