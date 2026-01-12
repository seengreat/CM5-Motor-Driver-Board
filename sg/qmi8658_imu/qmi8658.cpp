#include "qmi8658.h"

QMI8658::QMI8658(uint8_t sda, uint8_t scl) : _sda(sda), _scl(scl) {
}

bool QMI8658::begin() {
    Wire.begin(_sda, _scl);
    delay(100);
    
    reset();
    
    if(!checkWhoAmI()) {
        return false;
    }
    
    if(!calibration()) {
        return false;
    }
    
    writeByte(Register_Ctrl1, 0x60);
    writeByte(Register_Ctrl7, 0x00);
    
    configReg(0);
    enableSensors(_imu.cfg.ensensors);
    
    return true;
}

void QMI8658::reset() {
    writeByte(Register_Reset, 0xB0);
    delay(150);
}

bool QMI8658::checkWhoAmI() {
    uint8_t id = readByte(Register_ID);
    if(id != 0x05) return false;
    Serial.print("ID: "); Serial.println(id, HEX);//
    uint8_t rev = readByte(Register_Revision);
    Serial.print("REV: "); Serial.println(rev, HEX);//
    return true;
}

bool QMI8658::calibration() {
    writeByte(Register_Ctrl7, 0x00);
    writeByte(Register_Ctrl9, 0xA2);
    delay(2000);
    return (readByte(Register_COD_Status) == 0x00);
}

float QMI8658::getTemperature() {
    uint8_t buf[2];
    readBytes(Register_Tempearture_L, buf, 2);
    int16_t temp = (buf[1] << 8) | buf[0];
    return temp / 256.0f;
}

void QMI8658::readXYZ(float *acc, float *gyro) {
    uint8_t buf[12];
    readBytes(Register_Ax_L, buf, 12);
    
    int16_t raw_acc[3] = {
        (buf[1] << 8) | buf[0],
        (buf[3] << 8) | buf[2],
        (buf[5] << 8) | buf[4]
    };
    
    int16_t raw_gyro[3] = {
        (buf[7] << 8) | buf[6],
        (buf[9] << 8) | buf[8],
        (buf[11] << 8) | buf[10]
    };
    
    for(int i=0; i<3; i++) {
        acc[i] = (raw_acc[i] * ONE_G) / _imu.ssvt_a;
        gyro[i] = (raw_gyro[i] * M_PI) / (_imu.ssvt_g * 180);
    }
}

void QMI8658::configAcc(enum qmi8658_accrange range, enum qmi8658_accodr odr,
                           enum qmi8658_LpfConfig lpfEnable, enum qmi8658_StConfig stEnable) {
    uint8_t ctl_data = (range << 4) | odr;
    if(stEnable == Qmi8658St_Enable) ctl_data |= 0x80;
    
    writeByte(Register_Ctrl2, ctl_data);
    
    uint8_t ctl5 = readByte(Register_Ctrl5) & 0xF0;
    if(lpfEnable == Qmi8658Lpf_Enable) {
        ctl5 |= 0x01;
    }
    writeByte(Register_Ctrl5, ctl5);
    
    switch(range) {
        case Qmi8658accrange_2g: _imu.ssvt_a = 16384; break;
        case Qmi8658accrange_4g: _imu.ssvt_a = 8192; break;
        case Qmi8658accrange_8g: _imu.ssvt_a = 4096; break;
        case Qmi8658accrange_16g: _imu.ssvt_a = 2048; break;
    }
}

void QMI8658::configGyro(enum qmi8658_gyrrange range, enum qmi8658_gyrodr odr,
                            enum qmi8658_LpfConfig lpfEnable, enum qmi8658_StConfig stEnable) {
    uint8_t ctl_data = (range << 4) | odr;
    if(stEnable == Qmi8658St_Enable) ctl_data |= 0x80;
    
    writeByte(Register_Ctrl3, ctl_data);
    
    uint8_t ctl5 = readByte(Register_Ctrl5) & 0x0F;
    if(lpfEnable == Qmi8658Lpf_Enable) {
        ctl5 |= 0x10;
    }
    writeByte(Register_Ctrl5, ctl5);
    
    switch(range) {
        case Qmi8658gyrrange_16dps: _imu.ssvt_g = 2048; break;
        case Qmi8658gyrrange_128dps: _imu.ssvt_g = 256; break;
        case Qmi8658gyrrange_1024dps: _imu.ssvt_g = 32; break;
    }
}

void QMI8658::enableSensors(uint8_t enableFlags) {
    writeByte(Register_Ctrl7, enableFlags);
    _imu.cfg.ensensors = enableFlags & 0x03;
    delay(2);
}

void QMI8658::configReg(uint8_t low_power) {
    enableSensors(QMI8658_DISABLE_ALL);
    
    if(low_power) {
        _imu.cfg.ensensors = QMI8658_ACC_ENABLE;
        _imu.cfg.accrange = Qmi8658accrange_8g;
        _imu.cfg.accodr = Qmi8658accodr_LowPower_21Hz;
        _imu.cfg.gyrrange = Qmi8658gyrrange_1024dps;
        _imu.cfg.gyrodr = Qmi8658gyrodr_500Hz;
    } else {
        _imu.cfg.ensensors = QMI8658_ACCGYR_ENABLE;
        _imu.cfg.accrange = Qmi8658accrange_16g;
        _imu.cfg.accodr = Qmi8658accodr_500Hz;
        _imu.cfg.gyrrange = Qmi8658gyrrange_128dps;
        _imu.cfg.gyrodr = Qmi8658gyrodr_500Hz;
    }
    
    if(_imu.cfg.ensensors & QMI8658_ACC_ENABLE) {
        configAcc(_imu.cfg.accrange, _imu.cfg.accodr, 
                 Qmi8658Lpf_Enable, Qmi8658St_Enable);
    }
    
    if(_imu.cfg.ensensors & QMI8658_GYR_ENABLE) {
        configGyro(_imu.cfg.gyrrange, _imu.cfg.gyrodr,
                  Qmi8658Lpf_Enable, Qmi8658St_Enable);
    }
}

bool QMI8658::writeByte(uint8_t reg, uint8_t data) {
    Wire.beginTransmission(QMI8658_ADDR);
    Wire.write(reg);
    Wire.write(data);
    return (Wire.endTransmission() == 0);
}

uint8_t QMI8658::readByte(uint8_t reg) {
    Wire.beginTransmission(QMI8658_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    
    Wire.requestFrom(QMI8658_ADDR, (uint8_t)1);
    return Wire.read();
}

bool QMI8658::readBytes(uint8_t reg, uint8_t *data, uint8_t len) {
    Wire.beginTransmission(QMI8658_ADDR);
    Wire.write(reg);
    if(Wire.endTransmission(false) != 0) return false;
    
    Wire.requestFrom(QMI8658_ADDR, len);
    for(uint8_t i=0; i<len; i++) {
        data[i] = Wire.read();
    }
    return true;
}

bool QMI8658::sendCtrl9Cmd(enum Ctrl9Command cmd) {
    writeByte(Register_Ctrl9, cmd);
    
    uint8_t status;
    uint16_t count = 0;
    do {
        delay(1);
        status = readByte(Register_StatusInt);
    } while((!(status & 0x80)) && (count++ < 100));
    
    if(count >= 100) return false;
    
    writeByte(Register_Ctrl9, Ctrl9_Cmd_Ack);
    return true;
}