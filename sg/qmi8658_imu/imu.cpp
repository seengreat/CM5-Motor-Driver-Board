/**
 * @file        QMI8658_IMU.cpp
 * @brief       IMU Attitude Calculation Implementation File
 * @license     MIT License
 */

#include "imu.h"
#include <math.h>
#include <Wire.h>

#define ACCZ_SAMPLE     80              // Acceleration Calibration Sampling Count

void QMI8658_IMU::begin() {
    Wire.begin(SDA_PIN, SCL_PIN, 400000); // init I2C，400kHz
    
    // reset QMI8658
    writeByte(0x60, 0x01);
    delay(10);
    
    // Configure Accelerometer and Gyroscope
    writeByte(0x02, 0x60); // Accelerometer 100Hz，±8g
    writeByte(0x03, 0x53); // Gyroscope 100Hz，±512dps
    writeByte(0x01, 0x01); // Enable Sensor
}

void QMI8658_IMU::getEulerianAngles(float acc[3], float gyro[3], float *rpy, float dt) {
    float normalise;
    float ex, ey, ez;
    float halfT = 0.5f * dt;
    float accBuf[3] = {0.f};
    float tempacc[3] = {acc[0], acc[1], acc[2]};
    static unsigned short int uiPostureInitWaitTimer = 200;
    
    if(uiPostureInitWaitTimer > 0) {
        uiPostureInitWaitTimer--;
        Kp = 20.0f;
    } else {
        Kp = 1.0f;
    }
    
    // When the accelerometer output is valid, use the accelerometer to compensate the gyroscope
    if((acc[0] != 0.0f) || (acc[1] != 0.0f) || (acc[2] != 0.0f)) {
        // Normalize Accelerometer Measurement Value
        normalise = imuInvSqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
        acc[0] *= normalise;
        acc[1] *= normalise;
        acc[2] *= normalise;
        
        // The difference between the direction read by the accelerometer and the direction of 
        // the gravitational accelerometer, calculated using vector cross product
        ex = (acc[1] * rMat[2][2] - acc[2] * rMat[2][1]);
        ey = (acc[2] * rMat[2][0] - acc[0] * rMat[2][2]);
        ez = (acc[0] * rMat[2][1] - acc[1] * rMat[2][0]);
        
        // Error Accumulation
        exInt += Ki * ex * dt;
        eyInt += Ki * ey * dt;
        ezInt += Ki * ez * dt;
        
        // Use cross product error for PI correction of gyroscope bias
        gyro[0] += Kp * ex + exInt;
        gyro[1] += Kp * ey + eyInt;
        gyro[2] += Kp * ez + ezInt;
    }
    
    // Quaternion Update
    float q0Last = q0;
    float q1Last = q1;
    float q2Last = q2;
    float q3Last = q3;
    
    q0 += (-q1Last * gyro[0] - q2Last * gyro[1] - q3Last * gyro[2]) * halfT;
    q1 += ( q0Last * gyro[0] + q2Last * gyro[2] - q3Last * gyro[1]) * halfT;
    q2 += ( q0Last * gyro[1] - q1Last * gyro[2] + q3Last * gyro[0]) * halfT;
    q3 += ( q0Last * gyro[2] + q1Last * gyro[1] - q2Last * gyro[0]) * halfT;
    
    // Normalize Quaternion
    normalise = imuInvSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= normalise;
    q1 *= normalise;
    q2 *= normalise;
    q3 *= normalise;
    
    computeRotationMatrix(); //Calculate Rotation Matrix
    
    // Calculate Euler Angles
    rpy[0] = asinf(rMat[2][0]) * RAD2DEG;               // pitch
    rpy[1] = atan2f(rMat[2][1], rMat[2][2]) * RAD2DEG;  // roll
    rpy[2] = -atan2f(rMat[1][0], rMat[0][0]) * RAD2DEG; // yaw
    
    if(!isGravityCalibrated) {
        accBuf[2] = tempacc[0]* rMat[2][0] + tempacc[1] * rMat[2][1] + tempacc[2] * rMat[2][2]; // accz
        calBaseAcc(accBuf);
    }
}

void QMI8658_IMU::computeRotationMatrix() {
    float q1q1 = q1 * q1;
    float q2q2 = q2 * q2;
    float q3q3 = q3 * q3;
    
    float q0q1 = q0 * q1;
    float q0q2 = q0 * q2;
    float q0q3 = q0 * q3;
    float q1q2 = q1 * q2;
    float q1q3 = q1 * q3;
    float q2q3 = q2 * q3;
    
    rMat[0][0] = 1.0f - 2.0f * q2q2 - 2.0f * q3q3;
    rMat[0][1] = 2.0f * (q1q2 + -q0q3);
    rMat[0][2] = 2.0f * (q1q3 - -q0q2);
    
    rMat[1][0] = 2.0f * (q1q2 - -q0q3);
    rMat[1][1] = 1.0f - 2.0f * q1q1 - 2.0f * q3q3;
    rMat[1][2] = 2.0f * (q2q3 + -q0q1);
    
    rMat[2][0] = 2.0f * (q1q3 + -q0q2);
    rMat[2][1] = 2.0f * (q2q3 - -q0q1);
    rMat[2][2] = 1.0f - 2.0f * q1q1 - 2.0f * q2q2;
}

void QMI8658_IMU::calBaseAcc(float* acc) {
    static unsigned short int cnt = 0;
    static float accZMin = 1.5;
    static float accZMax = 0.5;
    static float sumAcc[3] = {0.f};
    
    if(cnt == 0) {
        accZMin = acc[2];
        accZMax = acc[2];
        for(uint8_t i=0; i<3; i++) sumAcc[i] = 0.0f;
    }
    
    for(uint8_t i = 0; i < 3; i++) sumAcc[i] += acc[i];
    
    if(acc[2] < accZMin) accZMin = acc[2];
    if(acc[2] > accZMax) accZMax = acc[2];
    
    if(++cnt >= ACCZ_SAMPLE) {
        cnt = 0;
        maxError = accZMax - accZMin;
        if(maxError < 100.0f) {
            isGravityCalibrated = true;
        }
        for(uint8_t i=0; i<3; i++) sumAcc[i] = 0.f;
    }
}

float QMI8658_IMU::imuInvSqrt(float x) {
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long*)&y;
    i = 0x5f3759df - (i>>1);
    y = *(float*)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

uint8_t QMI8658_IMU::readByte(uint8_t reg) {
    Wire.beginTransmission(QMI8658_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom(QMI8658_ADDR, 1);
    return Wire.read();
}

void QMI8658_IMU::writeByte(uint8_t reg, uint8_t data) {
    Wire.beginTransmission(QMI8658_ADDR);
    Wire.write(reg);
    Wire.write(data);
    Wire.endTransmission();
}

void QMI8658_IMU::readBytes(uint8_t reg, uint8_t *data, uint8_t length) {
    Wire.beginTransmission(QMI8658_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom(QMI8658_ADDR, length);
    for(uint8_t i = 0; i < length; i++) {
        data[i] = Wire.read();
    }
}