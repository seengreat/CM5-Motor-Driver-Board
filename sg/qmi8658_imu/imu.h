/**
 * @file        QMI8658_IMU.h
 * @brief       IMU Attitude Calculation Header File
 * @license     MIT License
 * 
 * Using QMI8658 IMU Sensor with I2C Communication
 */

#ifndef QMI8658_IMU_H
#define QMI8658_IMU_H

#include <Arduino.h>
#include <Wire.h>

#define IMU_DELTA_T     0.012f          // Sampling Period
#define DEG2RAD         0.017453293f    // Degrees to Radians π/180 
#define RAD2DEG         57.29578f       // Radians to Degrees 180/π

// QMI8658 config
#define QMI8658_ADDR    0x6A            // QMI8658 I2C address
#define SDA_PIN         32              // ESP32 IO32 as SDA
#define SCL_PIN         33              // ESP32 IO33 as SCL

class QMI8658_IMU {
public:
    void begin();
    void getEulerianAngles(float acc[3], float gyro[3], float *rpy, float dt);
    void computeRotationMatrix();
    
private:
    float imuInvSqrt(float x);
    void calBaseAcc(float* acc);
    
    // Quaternion
    float q0 = 1.0f;
    float q1 = 0.0f;
    float q2 = 0.0f;
    float q3 = 0.0f;
    
    // Rotation Matrix
    float rMat[3][3];
    
    // PID 
    float Kp = 20.0f;       // Proportional Gain
    float Ki = 0.01f;       // Integral Gain
    
    // Integral Error Accumulation
    float exInt = 0.0f;
    float eyInt = 0.0f;
    float ezInt = 0.0f;
    
    bool isGravityCalibrated = false;
    float maxError = 0.0f;
    
    // I2C read and write
    uint8_t readByte(uint8_t reg);
    void writeByte(uint8_t reg, uint8_t data);
    void readBytes(uint8_t reg, uint8_t *data, uint8_t length);
};

#endif