#ifndef QMI8658_H
#define QMI8658_H

#include <Arduino.h>
#include <Wire.h>

#define QMI8658_ADDR            0x6A
#define ONE_G                   9.807f
#define M_PI                    3.14159265358979323846f
#define MAX_CALI_COUNT          100

#define QMI8658_DISABLE_ALL     0x0
#define QMI8658_ACC_ENABLE      0x1
#define QMI8658_GYR_ENABLE      0x2
#define QMI8658_ACCGYR_ENABLE   (QMI8658_ACC_ENABLE | QMI8658_GYR_ENABLE)

// 寄存器地址枚举
enum Qmi8658AReg {
    Register_ID = 0,
    Register_Revision,
    Register_Ctrl1,
    Register_Ctrl2,
    Register_Ctrl3,
    Register_Reserved,
    Register_Ctrl5,
    Register_Reserved1,
    Register_Ctrl7,
    Register_Ctrl8,
    Register_Ctrl9,
    Register_Cal1_L = 11,
    Register_Cal1_H,
    Register_Cal2_L,
    Register_Cal2_H,
    Register_Cal3_L,
    Register_Cal3_H,
    Register_Cal4_L,
    Register_Cal4_H,
    Register_FifoWmkTh = 19,
    Register_FifoCtrl = 20,
    Register_FifoCount = 21,
    Register_FifoStatus = 22,
    Register_FifoData = 23,
    Register_StatusInt = 45,
    Register_Status0,
    Register_Status1,
    Register_Timestamp_L = 48,
    Register_Timestamp_M,
    Register_Timestamp_H,
    Register_Tempearture_L = 51,
    Register_Tempearture_H,
    Register_Ax_L = 53,
    Register_Ax_H,
    Register_Ay_L,
    Register_Ay_H,
    Register_Az_L,
    Register_Az_H,
    Register_Gx_L = 59,
    Register_Gx_H,
    Register_Gy_L,
    Register_Gy_H,
    Register_Gz_L,
    Register_Gz_H,
    Register_COD_Status = 70,
    Register_Reset = 96
};

// 配置枚举
enum Ctrl9Command {
    Ctrl9_Cmd_Ack = 0x00,
    Ctrl9_Cmd_OnDemandCalivration = 0xA2
};

enum qmi8658_LpfConfig {
    Qmi8658Lpf_Disable,
    Qmi8658Lpf_Enable
};

enum qmi8658_StConfig {
    Qmi8658St_Disable,
    Qmi8658St_Enable
};

enum qmi8658_accrange {
    Qmi8658accrange_2g = 0x00,
    Qmi8658accrange_4g = 0x01,
    Qmi8658accrange_8g = 0x02,
    Qmi8658accrange_16g = 0x03
};

enum qmi8658_accodr {
    Qmi8658accodr_8000Hz = 0x00,
    Qmi8658accodr_500Hz = 0x04,
    Qmi8658accodr_LowPower_21Hz = 0x0d
};

enum qmi8658_gyrrange {
    Qmi8658gyrrange_16dps = 0,
    Qmi8658gyrrange_128dps = 3,
    Qmi8658gyrrange_1024dps = 6
};

enum qmi8658_gyrodr {
    Qmi8658gyrodr_8000Hz = 0x00,
    Qmi8658gyrodr_500Hz = 0x04
};

typedef struct {
    uint8_t ensensors;
    enum qmi8658_accrange accrange;
    enum qmi8658_accodr accodr;
    enum qmi8658_gyrrange gyrrange;
    enum qmi8658_gyrodr gyrodr;
    uint8_t syncsample;
} qmi8658_config;

typedef struct {
    qmi8658_config cfg;
    uint16_t ssvt_a;
    uint16_t ssvt_g;
    float imu[6];
} qmi8658_state;

class QMI8658 {
public:
    QMI8658(uint8_t sda = 32, uint8_t scl = 33);
    bool begin();
    void reset();
    bool checkWhoAmI();
    bool calibration();
    float getTemperature();
    void readXYZ(float *acc, float *gyro);
    void configAcc(enum qmi8658_accrange range, enum qmi8658_accodr odr, 
                  enum qmi8658_LpfConfig lpfEnable, enum qmi8658_StConfig stEnable);
    void configGyro(enum qmi8658_gyrrange range, enum qmi8658_gyrodr odr,
                   enum qmi8658_LpfConfig lpfEnable, enum qmi8658_StConfig stEnable);
    void enableSensors(uint8_t enableFlags);
    void configReg(uint8_t low_power = 0);

private:
    uint8_t _sda;
    uint8_t _scl;
    qmi8658_state _imu;
    uint8_t _imu_init = 0;
    
    bool writeByte(uint8_t reg, uint8_t data);
    uint8_t readByte(uint8_t reg);
    bool readBytes(uint8_t reg, uint8_t *data, uint8_t len);
    bool sendCtrl9Cmd(enum Ctrl9Command cmd);
};

#endif