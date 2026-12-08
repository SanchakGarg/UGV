#include "sensors.h"

#include <Preferences.h>
#include <Wire.h>

#include "script.h"

#include "config.h"
#include "log.h"
#include "pins.h"

namespace sensors {

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static Imu imuS;
static Power pwrS;
static volatile bool wantScan = false, scanReady = false, wantCalSave = false, wantCalClear = false,
                     wantImuReset = false, wantReinit = false;
static std::vector<uint8_t> scanResult;

// ---------------------------------------------------------------- I2C helpers
static bool wr8(uint8_t a, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(a);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

static bool rd(uint8_t a, uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(a);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)a, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static bool present(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

// A sensor that isn't found after this many tries is left alone until something asks to look again (a sensors
// setting change, an I2C scan, `imu reset`). A missing device used to be probed forever, and every failed read
// makes the Arduino core print an error on the USB console.
constexpr uint8_t SEARCH_TRIES = 3;

// ---------------------------------------------------------------- BNO055
namespace bno {
constexpr uint8_t CHIP_ID = 0x00, PAGE_ID = 0x07, DATA = 0x08, UNIT_SEL = 0x3B, OPR_MODE = 0x3D, PWR_MODE = 0x3E,
                  SYS_TRIGGER = 0x3F, AXIS_MAP = 0x41, AXIS_SIGN = 0x42, OFFSETS = 0x55;
constexpr uint8_t MODE_CONFIG = 0x00, MODE_NDOF = 0x0C;
constexpr size_t OFS_LEN = 22;
}  // namespace bno

// BNO055 axis remap (datasheet 3.4) from the mounting: the chip turned `rot` degrees counterclockwise about Z (seen
// from above), and upside down (turned over about X) when z < 0. AXIS_MAP_CONFIG picks the chip axis for each output
// axis (0 = X, 1 = Y, 2 = Z; bits 1-0 X, 3-2 Y, 5-4 Z); AXIS_MAP_SIGN negates it (bit 2 X, bit 1 Y, bit 0 Z).
// rot 0, z up gives 0x24 / 0x00, the chip's default.
static void axisRemap(uint16_t rot, int8_t z, uint8_t& mapCfg, uint8_t& mapSign) {
  struct Ax {
    uint8_t a;
    bool neg;
  } x, y, zz = {2, z < 0};
  switch ((rot / 90) % 4) {
    case 1: x = {1, true}, y = {0, false}; break;   // board X = -chip Y, board Y = chip X
    case 2: x = {0, true}, y = {1, true}; break;    // board X = -chip X, board Y = -chip Y
    case 3: x = {1, false}, y = {0, true}; break;   // board X = chip Y,  board Y = -chip X
    default: x = {0, false}, y = {1, false}; break;
  }
  if (z < 0) {  // upside down: chip Y and Z point the other way
    if (x.a == 1) x.neg = !x.neg;
    if (y.a == 1) y.neg = !y.neg;
  }
  mapCfg = x.a | (y.a << 2) | (zz.a << 4);
  mapSign = (x.neg << 2) | (y.neg << 1) | zz.neg;
}

static uint8_t imuAddr = 0;
static uint32_t imuNextTry = 0;
static uint8_t imuTries = 0;

static bool loadCal(uint8_t* ofs) {
  Preferences pr;
  if (!pr.begin("tink", true)) return false;
  size_t n = pr.getBytes("imucal", ofs, bno::OFS_LEN);
  pr.end();
  return n == bno::OFS_LEN;
}

static bool imuInit() {
  uint8_t id = 0, addr = 0;
  for (uint8_t a : {0x28, 0x29})
    if (present(a) && rd(a, bno::CHIP_ID, &id, 1) && id == 0xA0) {  // address probe first: silent when absent
      addr = a;
      break;
    }
  if (!addr) return false;

  wr8(addr, bno::OPR_MODE, bno::MODE_CONFIG);
  delay(25);
  wr8(addr, bno::SYS_TRIGGER, 0x20);  // reset: the board leaves the BNO055's RST pin open
  delay(700);
  uint32_t t0 = millis();
  while (!(rd(addr, bno::CHIP_ID, &id, 1) && id == 0xA0)) {
    if (millis() - t0 > 1000) return false;
    delay(20);
  }
  delay(50);
  wr8(addr, bno::PWR_MODE, 0x00);
  delay(10);
  wr8(addr, bno::PAGE_ID, 0);
  wr8(addr, bno::SYS_TRIGGER, 0x00);
  wr8(addr, bno::UNIT_SEL, 0x00);  // m/s^2, deg/s, degrees, Celsius, Windows orientation
  uint8_t mapCfg, mapSign;
  axisRemap(cfg.imuRot, cfg.imuZ, mapCfg, mapSign);
  wr8(addr, bno::AXIS_MAP, mapCfg);
  wr8(addr, bno::AXIS_SIGN, mapSign);

  uint8_t ofs[bno::OFS_LEN];
  bool stored = loadCal(ofs);
  if (stored) {
    Wire.beginTransmission(addr);
    Wire.write(bno::OFFSETS);
    Wire.write(ofs, bno::OFS_LEN);
    Wire.endTransmission();
  }
  delay(10);
  wr8(addr, bno::OPR_MODE, bno::MODE_NDOF);
  delay(25);

  imuAddr = addr;
  portENTER_CRITICAL(&mux);
  imuS.ok = true;
  imuS.addr = addr;
  imuS.calStored = stored;
  portEXIT_CRITICAL(&mux);
  logi("BNO055 found at 0x%02X%s", addr, stored ? ", calibration restored" : "");
  return true;
}

static void imuLost() {
  if (imuS.ok) logw("BNO055 stopped answering");
  portENTER_CRITICAL(&mux);
  imuS.ok = false;
  imuS.hz = 0;
  portEXIT_CRITICAL(&mux);
  imuAddr = 0;
  imuNextTry = millis() + 3000;
  imuTries = 0;  // it was there: look for it again, SEARCH_TRIES times
}

static inline int16_t s16(const uint8_t* b) { return (int16_t)(b[0] | (b[1] << 8)); }

static uint32_t imuCount = 0, imuCountT0 = 0;
static uint8_t imuFails = 0;

static void imuRead() {
  // One burst read of the whole data block: ACC MAG GYR EUL QUA LIA GRV TEMP CALIB (0x08..0x35)
  uint8_t b[46];
  if (!rd(imuAddr, bno::DATA, b, sizeof b)) {
    if (++imuFails > 10) imuLost();
    return;
  }
  imuFails = 0;
  Imu n;
  for (int i = 0; i < 3; i++) {
    n.a[i] = s16(b + 0 + 2 * i) / 100.0f;
    n.m[i] = s16(b + 6 + 2 * i) / 16.0f;
    n.g[i] = s16(b + 12 + 2 * i) / 16.0f;
    n.e[i] = s16(b + 18 + 2 * i) / 16.0f;
    n.l[i] = s16(b + 32 + 2 * i) / 100.0f;
  }
  for (int i = 0; i < 4; i++) n.q[i] = s16(b + 24 + 2 * i) / 16384.0f;
  n.temp = (int8_t)b[44];
  uint8_t c = b[45];
  n.cal[0] = (c >> 6) & 3;
  n.cal[1] = (c >> 4) & 3;
  n.cal[2] = (c >> 2) & 3;
  n.cal[3] = c & 3;

  imuCount++;
  uint32_t now = millis();
  portENTER_CRITICAL(&mux);
  n.ok = true;
  n.addr = imuAddr;
  n.calStored = imuS.calStored;
  n.hz = imuS.hz;
  if (now - imuCountT0 >= 1000) {
    n.hz = imuCount;
    imuCount = 0;
    imuCountT0 = now;
  }
  imuS = n;
  portEXIT_CRITICAL(&mux);
}

static void imuCalSave() {
  if (!imuAddr) {
    logw("No IMU: nothing to save");
    return;
  }
  uint8_t ofs[bno::OFS_LEN];
  wr8(imuAddr, bno::OPR_MODE, bno::MODE_CONFIG);
  delay(25);
  bool ok = rd(imuAddr, bno::OFFSETS, ofs, bno::OFS_LEN);
  wr8(imuAddr, bno::OPR_MODE, bno::MODE_NDOF);
  delay(20);
  if (!ok) {
    logw("Could not read the IMU calibration");
    return;
  }
  Preferences pr;
  pr.begin("tink", false);
  pr.putBytes("imucal", ofs, bno::OFS_LEN);
  pr.end();
  portENTER_CRITICAL(&mux);
  imuS.calStored = true;
  portEXIT_CRITICAL(&mux);
  logi("IMU calibration saved");
}

static void imuCalClear() {
  Preferences pr;
  pr.begin("tink", false);
  pr.remove("imucal");
  pr.end();
  portENTER_CRITICAL(&mux);
  imuS.calStored = false;
  portEXIT_CRITICAL(&mux);
  logi("IMU calibration forgotten");
}

// ---------------------------------------------------------------- INA226
static uint8_t inaAddr = 0;
static uint32_t inaNextTry = 0, inaLastMs = 0;
static uint8_t inaFails = 0;
static uint8_t inaTries = 0;

static bool inaIsAt(uint8_t a) {
  uint8_t b[2];
  return present(a) && rd(a, 0xFE, b, 2) && b[0] == 0x54 && b[1] == 0x49;  // manufacturer ID "TI"
}

static bool inaInit() {
  uint8_t addr = 0;
  if (inaIsAt(cfg.inaAddr)) addr = cfg.inaAddr;
  else
    for (uint8_t a = 0x40; a <= 0x4F && !addr; a++)
      if (inaIsAt(a)) addr = a;
  if (!addr) return false;
  // 16-sample average, 1.1 ms conversions, shunt + bus continuous (~35 ms per result)
  Wire.beginTransmission(addr);
  Wire.write(0x00);
  Wire.write(0x45);
  Wire.write(0x27);
  if (Wire.endTransmission() != 0) return false;
  inaAddr = addr;
  inaLastMs = millis();
  portENTER_CRITICAL(&mux);
  pwrS.ok = true;
  pwrS.addr = addr;
  portEXIT_CRITICAL(&mux);
  logi("INA226 found at 0x%02X", addr);
  return true;
}

static void inaRead() {
  uint8_t sh[2], bus[2];
  if (!rd(inaAddr, 0x01, sh, 2) || !rd(inaAddr, 0x02, bus, 2)) {
    if (++inaFails > 10) {
      logw("INA226 stopped answering");
      inaAddr = 0;
      inaNextTry = millis() + 2000;
      inaTries = 0;
      portENTER_CRITICAL(&mux);
      pwrS.ok = false;
      portEXIT_CRITICAL(&mux);
    }
    return;
  }
  inaFails = 0;
  float shuntV = (int16_t)((sh[0] << 8) | sh[1]) * 2.5e-6f;
  float v = ((bus[0] << 8) | bus[1]) * 1.25e-3f;
  float a = shuntV / cfg.shuntOhm;
  uint32_t now = millis();
  double hours = (now - inaLastMs) / 3600000.0;
  inaLastMs = now;
  portENTER_CRITICAL(&mux);
  pwrS.v = v;
  pwrS.a = a;
  pwrS.w = v * a;
  pwrS.shuntMv = shuntV * 1000.0f;
  pwrS.wh += v * a * hours;
  pwrS.ah += a * hours;
  portEXIT_CRITICAL(&mux);
}

// ---------------------------------------------------------------- task
static void task(void*) {
  Wire.begin(pins::I2C_SDA, pins::I2C_SCL, 400000);
  Wire.setTimeOut(20);
  uint32_t nextImu = 0, nextIna = 0;
  for (;;) {
    uint32_t now = millis();

    if (wantReinit) {
      wantReinit = false;
      imuAddr = 0;
      inaAddr = 0;
      imuNextTry = inaNextTry = 0;
      imuTries = inaTries = 0;
      portENTER_CRITICAL(&mux);
      imuS.ok = false;
      pwrS.ok = false;
      portEXIT_CRITICAL(&mux);
    }
    if (wantImuReset) {
      wantImuReset = false;
      imuAddr = 0;
      imuNextTry = 0;
      imuTries = 0;
    }
    if (wantCalSave) {
      wantCalSave = false;
      imuCalSave();
    }
    if (wantCalClear) {
      wantCalClear = false;
      imuCalClear();
    }
    if (wantScan) {
      wantScan = false;
      std::vector<uint8_t> f;
      for (uint8_t a = 1; a < 127; a++)
        if (present(a)) f.push_back(a);
      portENTER_CRITICAL(&mux);
      scanResult = f;
      portEXIT_CRITICAL(&mux);
      scanReady = true;
      imuTries = inaTries = 0;  // a scan is a good moment to look for missing sensors again
      imuNextTry = inaNextTry = 0;
    }

    if (cfg.imuEn) {
      if (!imuAddr && imuTries < SEARCH_TRIES && now >= imuNextTry) {
        if (imuInit()) imuTries = 0;
        else if (++imuTries < SEARCH_TRIES) imuNextTry = now + 3000;
        else logw("BNO055 not found at 0x28/0x29: not looking again (I2C scan or `imu reset` looks again)");
      } else if (imuAddr && now >= nextImu) {
        nextImu = now + 20;  // 50 Hz
        imuRead();
      }
    } else if (imuAddr) {
      imuAddr = 0;
      portENTER_CRITICAL(&mux);
      imuS.ok = false;
      portEXIT_CRITICAL(&mux);
    }

    script::sensorsTick();  // the sensors code block shares this task, and with it the I2C bus

    if (cfg.pwrEn) {
      if (!inaAddr && inaTries < SEARCH_TRIES && now >= inaNextTry) {
        if (inaInit()) inaTries = 0;
        else if (++inaTries < SEARCH_TRIES) inaNextTry = now + 2000;
        else logw("INA226 not found at 0x40-0x4F: not looking again (I2C scan or a power setting change looks again)");
      } else if (inaAddr && now >= nextIna) {
        nextIna = now + 50;  // 20 Hz
        inaRead();
      }
    } else if (inaAddr) {
      inaAddr = 0;
      portENTER_CRITICAL(&mux);
      pwrS.ok = false;
      portEXIT_CRITICAL(&mux);
    }

    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void begin() { xTaskCreatePinnedToCore(task, "sensors", 12288, nullptr, 2, nullptr, 0); }

void applyConfig() { wantReinit = true; }

void get(Imu& imu, Power& pwr) {
  portENTER_CRITICAL(&mux);
  imu = imuS;
  pwr = pwrS;
  portEXIT_CRITICAL(&mux);
}

void requestScan() {
  scanReady = false;
  wantScan = true;
}

bool scanTake(std::vector<uint8_t>& found) {
  if (!scanReady) return false;
  scanReady = false;
  portENTER_CRITICAL(&mux);
  found = scanResult;
  portEXIT_CRITICAL(&mux);
  return true;
}

void requestCalSave() { wantCalSave = true; }
void requestCalClear() { wantCalClear = true; }
void requestImuReset() { wantImuReset = true; }

}  // namespace sensors
