#include "Adafruit_TCS34725.h"
#include <ESP32Servo.h>

// TCS34725 color sensor with 50ms integration time and 4x gain
Adafruit_TCS34725 tcs = Adafruit_TCS34725(
  TCS34725_INTEGRATIONTIME_50MS,
  TCS34725_GAIN_4X
);

unsigned long stopUntil = 0;
bool isStopped = false;

// Analog pins connected to the 5 IR reflectance sensors
int qtrPins[5] = {36, 34, 35, 32, 33};

// Positional weights assigned to each sensor for error calculation
// Negative = left of center, 0 = center, positive = right of center
int weight[5] = {-3, -1, 0, 1, 3};

// Calibration bounds for each sensor (raw ADC range)
int qtr_min[5] = {2500, 2500, 2500, 2500, 2500};
int qtr_max[5] = {3500, 3500, 3500, 3500, 3500};

// Motor driver direction control pins
#define IN1 25
#define IN2 26
#define IN3 27
#define IN4 14

// Motor driver PWM enable pins
#define ENA 16
#define ENB 17

// PWM configuration for motor speed control
#define PWM_FREQ 5000
#define PWM_RES  8    // 8-bit resolution gives a range of 0–255

// Servo objects for lift and grip mechanisms
Servo liftServo;
Servo gripServo;

const int liftPin = 19;
const int gripPin = 18;

// PD gains — Ki is unused (set to 0) to avoid integral windup at low speeds
float Kp = 50;
float Ki = 0;
float Kd = 30;

// Base motor speed applied to both wheels before PID correction
int baseSpeed = 140;

// PWM output limits to prevent stalling or oversaturation
int minPWM = 0;
int maxPWM = 220;

// Hardware trim offsets to compensate for physical motor imbalance
// Ensures the robot drives straight when the error is zero
int leftTrim  = 10;
int rightTrim = 20;

float lastError = 0;

void setup() {
  Serial.begin(115200);

  // Set all motor direction pins as outputs
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);

  // Attach PWM channels to motor enable pins
  ledcAttach(ENA, PWM_FREQ, PWM_RES);
  ledcAttach(ENB, PWM_FREQ, PWM_RES);

  // Set ADC attenuation to handle full 0–3.3V input range
  analogSetAttenuation(ADC_11db);

  Serial.println("Line follower started");

  // Attach servos to their respective pins
  liftServo.attach(liftPin);
  gripServo.attach(gripPin);

  // Set servos to their default starting positions
  liftServo.write(60);
  gripServo.write(60);
}

void loop() {
  long sum = 0, total = 0;

  Serial.print("Sensors: ");

  for (int i = 0; i < 5; i++) {
    int value = analogRead(qtrPins[i]);

    // Clamp raw ADC value to the valid operating range
    value = constrain(value, 900, 3500);

    // Normalize the reading relative to the calibrated min/max for this sensor
    // Results in 0 (off-line) to 1 (on-line), clamped to avoid negatives
    value = (value - qtr_min[i]) / (qtr_max[i] - qtr_min[i]);
    if (value < 0) value = 0;

    Serial.print(value);
    Serial.print(" ");

    // Accumulate weighted sum and total activation for position estimation
    sum   += value * weight[i];
    total += value;
  }

  // Compute the line position error as a weighted average across all sensors
  // A positive error means the line is to the right; negative means left
  float error = (total == 0) ? 0 : sum / (float)total;

  // PD controller — derivative term reduces overshoot on sharp turns
  float P = error;
  float D = error - lastError;
  lastError = error;

  float correction = Kp * P + Kd * D;

  // Apply correction asymmetrically: left slows/speeds up opposite to right
  // Trim offsets are added to account for motor hardware mismatch
  int leftSpeed  = baseSpeed - correction + leftTrim;
  int rightSpeed = baseSpeed + correction + rightTrim;

  leftSpeed  = constrain(leftSpeed,  minPWM, maxPWM);
  rightSpeed = constrain(rightSpeed, minPWM, maxPWM);

  Serial.print("| Err: ");   Serial.print(error);
  Serial.print(" | Corr: "); Serial.print(correction);
  Serial.print(" | L: ");    Serial.print(leftSpeed);
  Serial.print(" | R: ");    Serial.println(rightSpeed);

  moveForward(leftSpeed, rightSpeed);

  // Short delay for sensor settling and loop stability
  delay(10);
}

// Drives both motors forward at the given left and right PWM speeds
void moveForward(int left, int right) {
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);

  ledcWrite(ENA, left);
  ledcWrite(ENB, right);
}
