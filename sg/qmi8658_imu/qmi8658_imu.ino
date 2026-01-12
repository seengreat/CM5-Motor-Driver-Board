/**
 * @file        qmi8658_imu.ino
 * @brief       QMI8658 IMU attitude calculation example
 * @license     MIT License
 * 
 * Use the QMI8658 sensor to obtain acceleration and gyroscope data
 * Calculate Euler angles (roll, pitch, yaw) through IMU algorithm
 */

#include "qmi8658.h"
#include "imu.h"

#define REPORT_BAUD     500000
#define DEBUG_BAUD      115200

// Sensor instance
QMI8658 qmi8658(32, 33);  // SDA=32, SCL=33
QMI8658_IMU imu;

bool reportMode = true;      // Default to debug output mode
float accel[3], gyro[3], euler[3];

void setup() {
  // Initialize hardware
  Serial.begin(DEBUG_BAUD);
  
  // Initialize QMI8658
  while(!qmi8658.begin()) {
    Serial.println("QMI8658 initialization failed, please check connections!");
    delay(500);
  }
  Serial.println("QMI8658 initialization successful");
  
  // Configure sensor parameters
  qmi8658.configAcc(Qmi8658accrange_8g, Qmi8658accodr_500Hz, 
                   Qmi8658Lpf_Enable, Qmi8658St_Enable);
  qmi8658.configGyro(Qmi8658gyrrange_128dps, Qmi8658gyrodr_500Hz,
                    Qmi8658Lpf_Enable, Qmi8658St_Enable);
  
  // Initialize IMU
  imu.begin();
}

void loop() {
  if(reportMode) 
  {
      Serial.end();
      Serial.begin(REPORT_BAUD);
      //Serial.println("Switch to anonymous ground station mode");
  } else {
      Serial.end();
      Serial.begin(DEBUG_BAUD);
      //Serial.println("Switch to debug output mode");
  }
  
  // Read sensor data
  qmi8658.readXYZ(accel, gyro);
  
  // Attitude calculation
  imu.getEulerianAngles(accel, gyro, euler, IMU_DELTA_T);
  
  // Data output
  if(reportMode) {
    sendToAnonymousGroundStation(); // Anonymous ground station protocol
  } 
  else{
    debugOutput(); // Serial debug output
  }
  delay(10); // Control loop frequency
}

/**
 * @brief Send data to anonymous ground station (compatible with ANO_TC protocol)
 */
void sendToAnonymousGroundStation() {
  // Prepare acceleration and gyroscope data (convert to short type)
  int16_t accData[3] = {
    (int16_t)(accel[0] * 1000), 
    (int16_t)(accel[1] * 1000), 
    (int16_t)(accel[2] * 1000)
  };
  int16_t gyroData[3] = {
    (int16_t)(gyro[0] * 1000), 
    (int16_t)(gyro[1] * 1000), 
    (int16_t)(gyro[2] * 1000)
  };
  
  // Send sensor raw data frame (function code 0x02)
  uint8_t buf[18];
  packSensorData(buf, accData, gyroData);
  sendAnonymousFrame(0x02, buf, 18);
  
  // Send attitude data frame (function code 0x01)
  int16_t rpyData[3] = {
    (int16_t)(euler[1] * 100), // Roll (swap Pitch/Roll order)
    (int16_t)(euler[0] * 100), // Pitch
    (int16_t)(euler[2] * 100)  // Yaw
  };
  packAttitudeData(buf, rpyData);
  sendAnonymousFrame(0x01, buf, 12);
}

/**
 * @brief Pack sensor data into buffer
 */
void packSensorData(uint8_t *buf, int16_t *acc, int16_t *gyro) {
  buf[0] = (acc[0] >> 8) & 0xFF; buf[1] = acc[0] & 0xFF;
  buf[2] = (acc[1] >> 8) & 0xFF; buf[3] = acc[1] & 0xFF;
  buf[4] = (acc[2] >> 8) & 0xFF; buf[5] = acc[2] & 0xFF;
  buf[6] = (gyro[0] >> 8) & 0xFF; buf[7] = gyro[0] & 0xFF;
  buf[8] = (gyro[1] >> 8) & 0xFF; buf[9] = gyro[1] & 0xFF;
  buf[10] = (gyro[2] >> 8) & 0xFF; buf[11] = gyro[2] & 0xFF;
  // Magnetometer data set to zero (12-17)
  memset(buf + 12, 0, 6);
}

/**
 * @brief Pack attitude data into buffer
 */
void packAttitudeData(uint8_t *buf, int16_t *rpy) {
  buf[0] = (rpy[0] >> 8) & 0xFF; buf[1] = rpy[0] & 0xFF; // Roll
  buf[2] = (rpy[1] >> 8) & 0xFF; buf[3] = rpy[1] & 0xFF; // Pitch
  buf[4] = (rpy[2] >> 8) & 0xFF; buf[5] = rpy[2] & 0xFF; // Yaw
  // Barometric altitude and status set to zero (6-11)
  memset(buf + 6, 0, 6);
}

/**
 * @brief Send anonymous protocol frame
 */
void sendAnonymousFrame(uint8_t func, uint8_t *data, uint8_t len) {
  uint8_t checksum = 0;
  uint8_t header[] = {0xAA, 0xAA, func, len};
  
  // Send frame header
  for(uint8_t i = 0; i < 4; i++) {
    Serial.write(header[i]);
    checksum += header[i];
  }
  
  // Send data
  for(uint8_t i = 0; i < len; i++) {
    Serial.write(data[i]);
    checksum += data[i];
  }
  
  // Send checksum
  Serial.write(checksum);
}

/**
 * @brief Debug information output
 */
void debugOutput() {
  static uint8_t counter = 0;
  
  if(++counter >= 20) { // Reduce output frequency
    counter = 0;
    Serial.printf("Acc: X=%.2f Y=%.2f Z=%.2f m/s²\n", accel[0], accel[1], accel[2]);
    Serial.printf("Gyro: X=%.2f Y=%.2f Z=%.2f rad/s\n", gyro[0], gyro[1], gyro[2]);
    Serial.printf("Attitude: Pitch=%.2f° Roll=%.2f° Yaw=%.2f°\n", 
                 euler[0], euler[1], euler[2]);
    Serial.printf("Temp: %.1f°C\n", qmi8658.getTemperature());
    Serial.println("-----------------------");
  }
}

// void loop() {
//   unsigned long currentTime = millis();
//   float deltaTime = (currentTime - lastTime) / 1000.0f;
  
//   if(deltaTime >= dt) {
//     lastTime = currentTime;
    
//     // Read sensor data
//     qmi8658.readXYZ(acc, gyro);
    
//     // Convert to standard units (accelerometer data is already in m/s², gyroscope data is already in rad/s)
//     // Note: QMI8658's readXYZ has already done unit conversion
    
//     // Attitude calculation
//     imu.getEulerianAngles(acc, gyro, rpy, dt);
    
//     // Print results
//     Serial.print("Acc: ");
//     Serial.print(acc[0]); Serial.print(", ");
//     Serial.print(acc[1]); Serial.print(", ");
//     Serial.print(acc[2]); Serial.print(" | ");
    
//     Serial.print("Gyro: ");
//     Serial.print(gyro[0]); Serial.print(", ");
//     Serial.print(gyro[1]); Serial.print(", ");
//     Serial.print(gyro[2]); Serial.print(" | ");
    
//     Serial.print("RPY: ");
//     Serial.print(rpy[0]); Serial.print(", ");  // Pitch
//     Serial.print(rpy[1]); Serial.print(", ");  // Roll
//     Serial.print(rpy[2]); Serial.println();    // Yaw
    
//     // Control output frequency
//     delay(10);
//   }
// }