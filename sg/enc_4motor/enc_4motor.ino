#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// Number of motors in the system
#define MOTOR_COUNT 4

// Encoder pin configuration (A/B phases)
const int encoderAPins[MOTOR_COUNT] = {34, 27, 5, 23};  // Phase A pins
const int encoderBPins[MOTOR_COUNT] = {35, 16, 17, 22}; // Phase B pins

// TB6612 control pins (PCA9685 channels)
const int pwmPins[MOTOR_COUNT] = {13, 8, 2, 7};   // PWM control pins
const int in1Pins[MOTOR_COUNT] = {11, 10, 4, 5};  // IN1 direction control
const int in2Pins[MOTOR_COUNT] = {12, 9, 3, 6};   // IN2 direction control

// PID parameters (independent for each motor)
float Kp[MOTOR_COUNT] = {16.0, 16.0, 16.0, 16.0};  // Proportional gains
float Ki[MOTOR_COUNT] = {0.5, 0.5, 0.5, 0.5};      // Integral gains
float Kd[MOTOR_COUNT] = {0.1, 0.1, 0.1, 0.1};      // Derivative gains

float targetSpeeds[MOTOR_COUNT] = {100.0, 50.0, 100.0, 50.0}; // Initial target speeds
float enc_ppr[MOTOR_COUNT] = {500.0, 500.0, 13.0, 13.0};//Set according to the encoder parameters of your motor. 

// Global variables (independent for each motor)
volatile long encoderCounts[MOTOR_COUNT] = {0};    // Encoder pulse counts
float currentSpeeds[MOTOR_COUNT] = {0};            // Current speed measurements
unsigned long lastUpdateTimes[MOTOR_COUNT] = {0};   // Timestamps for control updates
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x7F); // PCA9685 at address 0x7F

// Encoder interrupt service routines
void IRAM_ATTR encoderISR0() { if (digitalRead(encoderBPins[0])) encoderCounts[0]--; else encoderCounts[0]++; }
void IRAM_ATTR encoderISR1() { if (digitalRead(encoderBPins[1])) encoderCounts[1]--; else encoderCounts[1]++; }
void IRAM_ATTR encoderISR2() { if (digitalRead(encoderBPins[2])) encoderCounts[2]--; else encoderCounts[2]++; }
void IRAM_ATTR encoderISR3() { if (digitalRead(encoderBPins[3])) encoderCounts[3]--; else encoderCounts[3]++; }

// Initialize PCA9685 PWM controller
void setupPCA9685() {
  pwm.begin();
  pwm.setPWMFreq(1000);  // Set PWM frequency to 1kHz
  // Initialize all motor control pins to 0
  for (int i = 0; i < MOTOR_COUNT; i++) {
    pwm.setPWM(in1Pins[i], 0, 0);
    pwm.setPWM(in2Pins[i], 0, 0);
    pwm.setPWM(pwmPins[i], 0, 0);
  }
}

// Calculate motor speed in pulses per second
float calculateSpeed(int motorIndex) {
  unsigned long currentTime = millis();
  float deltaTime = (currentTime - lastUpdateTimes[motorIndex]) / 1000.0;
  float speed = (encoderCounts[motorIndex] / enc_ppr[motorIndex]) / deltaTime; // 13 pulses per revolution
  encoderCounts[motorIndex] = 0;  // Reset counter
  lastUpdateTimes[motorIndex] = currentTime; // Update timestamp
  return speed;
}

// PID controller implementation
int computePID(int motorIndex, float target, float current) {
  static float integrals[MOTOR_COUNT] = {0};      // Integral terms
  static float prevErrors[MOTOR_COUNT] = {0};     // Previous errors
  float error = target - current;
  integrals[motorIndex] += error;                 // Accumulate integral
  float derivative = error - prevErrors[motorIndex]; // Calculate derivative
  prevErrors[motorIndex] = error;                 // Store current error
  // Compute and constrain PID output
  return constrain(Kp[motorIndex] * error + Ki[motorIndex] * integrals[motorIndex] + Kd[motorIndex] * derivative, -4095, 4095);
}

// Set motor speed and direction
void setMotorSpeed(int motorIndex, int speed) {
  bool dir = speed > 0;  // Direction (true = forward)*
  speed = abs(speed);    // Absolute value for PWM magnitude
  // Set direction control pins
  pwm.setPWM(in1Pins[motorIndex], 0, dir ? 4095 : 0);
  pwm.setPWM(in2Pins[motorIndex], 0, dir ? 0 : 4095);
  // Set PWM value (0-4095)
  pwm.setPWM(pwmPins[motorIndex], 0, speed);
}

int print_cnt = 0;  // Counter for debug printing

// Update control for specified motor
void updateMotor(int motorIndex) {
  // Execute control loop every 100ms
  if (millis() - lastUpdateTimes[motorIndex] >= 100) {
    currentSpeeds[motorIndex] = calculateSpeed(motorIndex);
    int pwmOutput = computePID(motorIndex, targetSpeeds[motorIndex], currentSpeeds[motorIndex]);
    setMotorSpeed(motorIndex, pwmOutput);
    
    // Print debug info every 10 cycles
    print_cnt++;
    if(print_cnt > 100) {
        print_cnt = 0;
        Serial.print("Motor");
        Serial.print(motorIndex);
        Serial.print(": Target=");
        Serial.print(targetSpeeds[motorIndex]);
        Serial.print(" | Current=");
        Serial.print(currentSpeeds[motorIndex]);
        Serial.print(" | PWM=");
        Serial.println(pwmOutput);
    }
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(32, 33);  // Initialize I2C with SDA=32, SCL=33

  // Attach encoder interrupts (rising edge detection)
  attachInterrupt(digitalPinToInterrupt(encoderAPins[0]), encoderISR0, RISING);
  attachInterrupt(digitalPinToInterrupt(encoderAPins[1]), encoderISR1, RISING);
  attachInterrupt(digitalPinToInterrupt(encoderAPins[2]), encoderISR2, RISING);
  attachInterrupt(digitalPinToInterrupt(encoderAPins[3]), encoderISR3, RISING);

  // Configure encoder pins as inputs
  for (int i = 0; i < MOTOR_COUNT; i++) {
    pinMode(encoderAPins[i], INPUT);
    pinMode(encoderBPins[i], INPUT);
  }

  setupPCA9685();  // Initialize PWM controller
  Serial.println("4-Motor Control Ready");
}

void loop() {
  // Control motors individually (example: uncomment as needed)
  updateMotor(0); // Control motor A
  //updateMotor(1); // Control motor B
  updateMotor(2); // Control motor C
  //updateMotor(3); // Control motor D

  // Uncomment for serial command interface:
  // Format: "M<motor_number>,<target_speed>"
  // Example: "M1,30.5" sets motor 1 target to 30.5
  /*
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    if (cmd.startsWith("M")) {
      int motorIndex = cmd.substring(1, 2).toInt() - 1; // Convert M1→0, M2→1, etc.
      float newSpeed = cmd.substring(3).toFloat();
      if (motorIndex >= 0 && motorIndex < MOTOR_COUNT) {
        targetSpeeds[motorIndex] = newSpeed;
        Serial.print("Set Motor");
        Serial.print(motorIndex + 1);
        Serial.print(" target speed to ");
        Serial.println(newSpeed);
      }
    }
  }
  */

  //delay(1); // Small delay to prevent loop() from running too fast
}