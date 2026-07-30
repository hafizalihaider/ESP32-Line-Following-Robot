#include <Arduino.h>

// =====================================================
// 5 SENSOR LINE FOLLOWER (ESP32 + TB6612FNG)
// LEFT MOTOR = B CHANNEL
// RIGHT MOTOR = A CHANNEL
// =====================================================

// ---------------- SENSOR PINS ----------------
#define S1 34
#define S2 35
#define S3 32
#define S4 33
#define S5 25

// ---------------- MOTOR PINS ----------------
#define AIN1 12
#define AIN2 13
#define PWMA 14   // RIGHT motor

#define BIN1 27
#define BIN2 26
#define PWMB 15   // LEFT motor

#define STBY 4

// ---------------- PWM ----------------
#define PWM_FREQ 1000
#define PWM_RES 8

// ---------------- SETTINGS ----------------
#define THRESHOLD 700

#define BASE_SPEED 200
#define FAST_SPEED 255
#define TURN_SPEED 210
#define MAX_SPEED 255

// ---------------- PID ----------------
float Kp = 22.0;
float Ki = 0.0;
float Kd = 12.0;

int prevError = 0;
int integral = 0;
int lastDir = 1;

// =====================================================
// SENSOR FUNCTION
// =====================================================
int isBlack(int v)
{
    return (v < THRESHOLD) ? 1 : 0;
}

// =====================================================
// MOTOR CONTROL
// =====================================================
void motor(int in1, int in2, int pwmPin, int speed)
{
    if (speed > MAX_SPEED) speed = MAX_SPEED;
    if (speed < -MAX_SPEED) speed = -MAX_SPEED;

    int pwm = abs(speed);

    if (speed > 0)
    {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
    }
    else if (speed < 0)
    {
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
    }
    else
    {
        digitalWrite(in1, LOW);
        digitalWrite(in2, LOW);
    }

    ledcWrite(pwmPin, pwm);
}

// =====================================================
// DRIVE (FIXED MOTOR MAPPING)
// LEFT = B motor, RIGHT = A motor
// =====================================================
void drive(int leftSpeed, int rightSpeed)
{
    motor(BIN1, BIN2, PWMB, leftSpeed);  // LEFT MOTOR
    motor(AIN1, AIN2, PWMA, rightSpeed); // RIGHT MOTOR
}

// =====================================================
// SENSOR READ
// =====================================================
void readSensors(int v[5])
{
    v[0] = analogRead(S1);
    v[1] = analogRead(S2);
    v[2] = analogRead(S3);
    v[3] = analogRead(S4);
    v[4] = analogRead(S5);
}

// =====================================================
// SETUP
// =====================================================
void setup()
{
    Serial.begin(115200);
    analogReadResolution(10);

    pinMode(AIN1, OUTPUT);
    pinMode(AIN2, OUTPUT);
    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);
    pinMode(STBY, OUTPUT);

    digitalWrite(STBY, HIGH);

    ledcAttach(PWMA, PWM_FREQ, PWM_RES);
    ledcAttach(PWMB, PWM_FREQ, PWM_RES);

    drive(0, 0);

    delay(1000);
}

// =====================================================
// MAIN LOOP
// =====================================================
void loop()
{
    int v[5];

    readSensors(v);

    int b1 = isBlack(v[0]);
    int b2 = isBlack(v[1]);
    int b3 = isBlack(v[2]);
    int b4 = isBlack(v[3]);
    int b5 = isBlack(v[4]);

    // direction memory
    if (b1 || b2) lastDir = -1;
    if (b4 || b5) lastDir = 1;

    int active = b1 + b2 + b3 + b4 + b5;

    // =================================================
    // LINE LOST
    // =================================================
    if (active == 0)
    {
        if (lastDir == -1)
            drive(-TURN_SPEED, TURN_SPEED);
        else
            drive(TURN_SPEED, -TURN_SPEED);

        return;
    }

    // =================================================
    // ERROR CALCULATION (CENTER = S3)
    // =================================================
    int error = (-4 * b1) + (-2 * b2) + (0 * b3) + (2 * b4) + (4 * b5);

    integral += error;
    if (integral > 100) integral = 100;
    if (integral < -100) integral = -100;

    int derivative = error - prevError;
    prevError = error;

    float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);

    if (correction > 200) correction = 200;
    if (correction < -200) correction = -200;

    int speed = (b3 && !b1 && !b2 && !b4 && !b5) ? FAST_SPEED : BASE_SPEED;

    int leftSpeed = speed + (int)correction;
    int rightSpeed = speed - (int)correction;

    if (leftSpeed > 255) leftSpeed = 255;
    if (rightSpeed > 255) rightSpeed = 255;
    if (leftSpeed < -255) leftSpeed = -255;
    if (rightSpeed < -255) rightSpeed = -255;

    drive(leftSpeed, rightSpeed);

    // DEBUG
    Serial.print(v[0]); Serial.print(" ");
    Serial.print(v[1]); Serial.print(" ");
    Serial.print(v[2]); Serial.print(" ");
    Serial.print(v[3]); Serial.print(" ");
    Serial.print(v[4]);
    Serial.print(" ERR=");
    Serial.println(error);

    delay(5);
}