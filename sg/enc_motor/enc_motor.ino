#include <Wire.h>
#include <Adafruit_PWMServoDriver.h> // PCA9685 Library

// Hardware Definitions
#define ENCODER_A_PIN 34     // Encoder Phase A
#define ENCODER_B_PIN 35     // Encoder Phase B
#define PWM_FREQ 1000        // PCA9685 PWM Frequency (Hz)

// PID Parameters
float Kp = 16.0, Ki = 0.5, Kd = 0.1; // To be tuned experimentally
float targetSpeed = -25.0;    // Target speed (pulses per second)

// Global Variables
int print_cnt = 0;
volatile long encoderCount = 0; // Encoder pulse count
float currentSpeed = 0.0;      // Current speed
unsigned long lastTime = 0;    // Last calculation time
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x7F); // PCA9685 address with A0~A5 all high

// Initialize PCA9685
void setupPCA9685() {
  pwm.begin();
  pwm.setPWMFreq(PWM_FREQ);
  // Initialize TB6612 control pins (LED11~LED13)
  pwm.setPWM(11, 0, 0); // AIN1
  pwm.setPWM(12, 0, 0); // AIN2
  pwm.setPWM(13, 0, 0); // PWMA
}

// Encoder Interrupt Service Routine
void IRAM_ATTR encoderISR() {
  if (digitalRead(ENCODER_B_PIN)) encoderCount--;
  else encoderCount++;
}

// Calculate speed (pulses per second)
float calculateSpeed() {
  unsigned long currentTime = millis();
  float deltaTime = (currentTime - lastTime) / 1000.0; // Convert to seconds
  float speed = (encoderCount / 20.0) / deltaTime;    // Assuming 20 pulses per revolution
  encoderCount = 0;
  lastTime = currentTime;
  return speed;
}

// PID Controller
int computePID(float target, float current) {
  static float integral = 0, prevError = 0;
  float error = target - current;
  integral += error;
  float derivative = error - prevError;
  prevError = error;
  int output = Kp * error + Ki * integral + Kd * derivative;
  return constrain(output, -4095, 4095); // PCA9685 PWM range
}

// Set motor speed and direction
void setMotorSpeed(int speed) {
  bool dir = speed > 0;
  speed = abs(speed);
  pwm.setPWM(11, 0, dir ? 4095 : 0); // AIN1
  pwm.setPWM(12, 0, dir ? 0 : 4095); // AIN2
  pwm.setPWM(13, 0, speed);          // PWMA
}

void setup() {
  Serial.begin(115200);
  Wire.begin(32, 33); // SDA=IO32, SCL=IO33
  pinMode(ENCODER_A_PIN, INPUT);
  pinMode(ENCODER_B_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A_PIN), encoderISR, RISING); // Trigger on rising edge
  setupPCA9685();
}

void loop() {
  // Calculate speed every 100ms
  if (millis() - lastTime >= 100) {
    currentSpeed = calculateSpeed();
    int pwmOutput = computePID(targetSpeed, currentSpeed);
    setMotorSpeed(pwmOutput);
    print_cnt++;
    if(print_cnt>10)
    {
        print_cnt=0;
        Serial.print("Target: ");
        Serial.print(targetSpeed);
        Serial.print(" | Current: ");
        Serial.print(currentSpeed);
        Serial.print(" | PWM: ");
        Serial.println(pwmOutput);
    }
  }
}