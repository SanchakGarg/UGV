// I2C sensors on the shared bus (GPIO14 SDA / GPIO16 SCL): BNO055 IMU and INA226 power monitor.
// They run on their own task on core 0, so a slow or missing sensor never stalls motor control.
#pragma once
#include <Arduino.h>
#include <vector>

namespace sensors {

struct Imu {
  bool ok = false;
  uint8_t addr = 0;
  float q[4] = {1, 0, 0, 0};  // w x y z
  float e[3] = {0, 0, 0};     // heading, roll, pitch (deg)
  float g[3] = {0, 0, 0};     // gyro (deg/s)
  float a[3] = {0, 0, 0};     // accel (m/s^2)
  float l[3] = {0, 0, 0};     // linear accel, gravity removed (m/s^2)
  float m[3] = {0, 0, 0};     // magnetometer (uT)
  int8_t temp = 0;
  uint8_t cal[4] = {0, 0, 0, 0};  // system, gyro, accel, mag (0..3)
  bool calStored = false;         // calibration offsets saved in flash
  uint32_t hz = 0;
};

struct Power {
  bool ok = false;
  uint8_t addr = 0;
  float v = 0, a = 0, w = 0;  // bus volts, amps, watts
  float shuntMv = 0;
  double wh = 0, ah = 0;  // used since boot
};

void begin();
void applyConfig();  // re-detect / re-init after a settings change
void get(Imu& imu, Power& pwr);

void requestScan();
bool scanTake(std::vector<uint8_t>& found);  // true once when a requested scan has finished

void requestCalSave();   // store the BNO055 calibration offsets in flash
void requestCalClear();  // forget them
void requestImuReset();

}  // namespace sensors
