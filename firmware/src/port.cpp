#include "port.h"

#include <Wire.h>

#include "comms.h"
#include "driver/twai.h"
#include "log.h"
#include "motors.h"
#include "pins.h"
#include "sensors.h"

namespace port {

static PortMode active = PortMode::Off;
static IoMode ioActive = IoMode::Off;
static bool ioOut = false;
static uint32_t rxN = 0, txN = 0, errN = 0;
static char state[48] = "off";

// ---------------------------------------------------------------- UART
static char uartBuf[512];
static size_t uartLen = 0;

// ---------------------------------------------------------------- CAN
static constexpr int CAN_RING = 32;
static CanFrame canRing[CAN_RING];
static uint32_t canSeq = 0;
static uint32_t canNextTel = 0, canNextRecover = 0;
static uint8_t canTelStep = 0;
static bool canInstalled = false;

static void canLog(const twai_message_t& m, bool tx) {
  CanFrame& f = canRing[++canSeq % CAN_RING];
  f.seq = canSeq;
  f.id = m.identifier;
  f.ext = m.extd;
  f.rtr = m.rtr;
  f.len = m.data_length_code > 8 ? 8 : m.data_length_code;
  memcpy(f.d, m.data, f.len);
  f.tx = tx;
}

// ---------------------------------------------------------------- I2C slave
struct I2cMsg {
  uint8_t len;
  uint8_t b[16];
};
static QueueHandle_t i2cQ = nullptr;
static volatile uint8_t i2cStatus[20];

static void onI2cReceive(int n) {
  I2cMsg m;
  m.len = 0;
  while (Wire1.available()) {
    uint8_t c = Wire1.read();
    if (m.len < sizeof m.b) m.b[m.len++] = c;
  }
  if (m.len && i2cQ) xQueueSend(i2cQ, &m, 0);
}

static void onI2cRequest() {
  uint8_t b[sizeof i2cStatus];
  for (size_t i = 0; i < sizeof b; i++) b[i] = i2cStatus[i];
  Wire1.write(b, sizeof b);
}

// ---------------------------------------------------------------- shared helpers
static inline int16_t le16(const uint8_t* b) { return (int16_t)(b[0] | (b[1] << 8)); }
static inline void put16(uint8_t* b, int v) {
  b[0] = v & 0xFF;
  b[1] = (v >> 8) & 0xFF;
}
static inline int16_t clampI16(float v) { return v > 32767 ? 32767 : (v < -32768 ? -32768 : (int16_t)lroundf(v)); }

// Binary command shared by CAN and I2C: op + little-endian int16 payload (-1000..1000 = -100..100 %).
static void binCommand(Src src, uint8_t op, const uint8_t* p, uint8_t n) {
  if (op == 4) {  // command byte
    if (n < 1) return;
    switch (p[0]) {
      case 0: motors::stop(); break;
      case 1:
        if (comms::motionAllowed(src)) {
          comms::noteMotion(src);
          motors::arm();
        }
        break;
      case 2: motors::disarm(); break;
      case 3: motors::estop(String("Stop from ") + comms::srcName(src)); break;
    }
    return;
  }
  if (!comms::motionAllowed(src)) return;
  comms::noteMotion(src);
  if (op == 1 && n >= 4) motors::setDrive(le16(p) / 1000.0f, le16(p + 2) / 1000.0f);
  else if (op == 2 && n >= 4) motors::setTank(le16(p) / 1000.0f, le16(p + 2) / 1000.0f);
  else if (op == 3 && n >= 8) {
    float d[4];
    for (int i = 0; i < 4; i++) d[i] = le16(p + 2 * i) / 1000.0f;
    motors::setRaw(d);
  }
}

static uint8_t statusFlags(const sensors::Imu& imu, const sensors::Power& pw) {
  return (motors::armed() ? 1 : 0) | (motors::estopped() ? 2 : 0) | (motors::failsafe() ? 4 : 0) |
         (imu.ok ? 8 : 0) | (pw.ok ? 16 : 0);
}

static void updateI2cStatus() {
  sensors::Imu imu;
  sensors::Power pw;
  sensors::get(imu, pw);
  motors::Tel t;
  motors::tel(t);
  uint8_t b[20] = {0};
  b[0] = statusFlags(imu, pw);
  put16(b + 2, (int)(pw.v * 1000));
  put16(b + 4, clampI16(pw.a * 100));
  put16(b + 6, (int)(imu.e[0] * 100));
  put16(b + 8, clampI16(imu.e[1] * 100));
  put16(b + 10, clampI16(imu.e[2] * 100));
  for (int i = 0; i < 4; i++) put16(b + 12 + 2 * i, clampI16(t.amps[i] * 100));
  for (size_t i = 0; i < sizeof b; i++) i2cStatus[i] = b[i];
}

// ---------------------------------------------------------------- mode switching
static void teardown() {
  switch (active) {
    case PortMode::Uart: Serial1.end(); break;
    case PortMode::Can:
      if (canInstalled) {
        twai_stop();
        twai_driver_uninstall();
        canInstalled = false;
      }
      break;
    case PortMode::I2c: Wire1.end(); break;
    default: break;
  }
  pinMode(pins::PORT_A, INPUT);
  pinMode(pins::PORT_B, INPUT);
  active = PortMode::Off;
  strcpy(state, "off");
}

static bool canTiming(uint16_t kbps, twai_timing_config_t& t) {
  switch (kbps) {
    case 25: t = TWAI_TIMING_CONFIG_25KBITS(); return true;
    case 50: t = TWAI_TIMING_CONFIG_50KBITS(); return true;
    case 100: t = TWAI_TIMING_CONFIG_100KBITS(); return true;
    case 125: t = TWAI_TIMING_CONFIG_125KBITS(); return true;
    case 250: t = TWAI_TIMING_CONFIG_250KBITS(); return true;
    case 500: t = TWAI_TIMING_CONFIG_500KBITS(); return true;
    case 800: t = TWAI_TIMING_CONFIG_800KBITS(); return true;
    case 1000: t = TWAI_TIMING_CONFIG_1MBITS(); return true;
  }
  return false;
}

static void setup(PortMode m) {
  rxN = txN = errN = 0;
  switch (m) {
    case PortMode::Uart:
      Serial1.setRxBufferSize(1024);
      Serial1.setTxBufferSize(4096);
      Serial1.begin(cfg.uartBaud, SERIAL_8N1, pins::PORT_B, pins::PORT_A);
      pinMode(pins::PORT_B, INPUT_PULLUP);  // idle-high if nothing is plugged in
      uartLen = 0;
      snprintf(state, sizeof state, "UART %lu baud", (unsigned long)cfg.uartBaud);
      break;
    case PortMode::Can: {
      twai_general_config_t g =
          TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)pins::PORT_A, (gpio_num_t)pins::PORT_B, TWAI_MODE_NORMAL);
      g.rx_queue_len = 32;
      g.tx_queue_len = 16;
      twai_timing_config_t t;
      if (!canTiming(cfg.canKbps, t)) t = TWAI_TIMING_CONFIG_500KBITS();
      twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
      if (twai_driver_install(&g, &t, &f) != ESP_OK || twai_start() != ESP_OK) {
        snprintf(state, sizeof state, "CAN failed to start");
        loge("CAN: driver failed to start");
        twai_driver_uninstall();
        active = PortMode::Can;
        return;
      }
      canInstalled = true;
      snprintf(state, sizeof state, "CAN %u kbit/s", cfg.canKbps);
      break;
    }
    case PortMode::I2c:
      if (!i2cQ) i2cQ = xQueueCreate(8, sizeof(I2cMsg));
      Wire1.onReceive(onI2cReceive);
      Wire1.onRequest(onI2cRequest);
      if (!Wire1.begin((uint8_t)cfg.i2cAddr, (int)pins::PORT_A, (int)pins::PORT_B, 100000)) {
        snprintf(state, sizeof state, "I2C slave failed to start");
        loge("I2C slave: failed to start");
      } else snprintf(state, sizeof state, "I2C slave at 0x%02X", cfg.i2cAddr);
      break;
    default: strcpy(state, "off"); break;
  }
  active = m;
}

static void applyIo() {
  ioActive = cfg.io35;
  switch (ioActive) {
    case IoMode::In: pinMode(pins::EXP_IO, INPUT_PULLUP); break;
    case IoMode::Out:
      pinMode(pins::EXP_IO, OUTPUT);
      digitalWrite(pins::EXP_IO, ioOut);
      break;
    default: pinMode(pins::EXP_IO, INPUT); break;
  }
}

void begin() {
  setup(cfg.portMode);
  applyIo();
  logi("Expansion port: %s", state);
}

void applyConfig() {
  teardown();
  setup(cfg.portMode);
  applyIo();
  logi("Expansion port: %s", state);
}

// ---------------------------------------------------------------- loop
static void canTelemetry(uint32_t now) {
  if (!cfg.canTelHz) return;
  // four frames per period, sent one at a time so the TX queue never fills
  uint32_t period = 1000 / cfg.canTelHz / 4;
  if (!period) period = 1;
  if ((int32_t)(now - canNextTel) < 0) return;
  canNextTel = now + period;

  sensors::Imu imu;
  sensors::Power pw;
  sensors::get(imu, pw);
  motors::Tel t;
  motors::tel(t);
  twai_message_t m = {};
  m.identifier = cfg.canTelId + canTelStep;
  m.data_length_code = 8;
  uint8_t* b = m.data;
  switch (canTelStep) {
    case 0:
      b[0] = statusFlags(imu, pw);
      put16(b + 2, (int)(pw.v * 1000));
      put16(b + 4, clampI16(pw.a * 100));
      put16(b + 6, (int)(millis() / 1000));
      break;
    case 1:
      for (int i = 0; i < 4; i++) put16(b + 2 * i, clampI16(t.amps[i] * 100));
      break;
    case 2:
      for (int i = 0; i < 4; i++) put16(b + 2 * i, clampI16(t.duty[i] * 1000));
      break;
    case 3:
      put16(b, (int)(imu.e[0] * 100));
      put16(b + 2, clampI16(imu.e[1] * 100));
      put16(b + 4, clampI16(imu.e[2] * 100));
      b[6] = (imu.cal[0] << 6) | (imu.cal[1] << 4) | (imu.cal[2] << 2) | imu.cal[3];
      break;
  }
  canTelStep = (canTelStep + 1) & 3;
  if (twai_transmit(&m, 0) == ESP_OK) txN++;
  else errN++;
}

static void canLoop(uint32_t now) {
  if (!canInstalled) return;
  twai_status_info_t s;
  if (twai_get_status_info(&s) == ESP_OK) {
    if (s.state == TWAI_STATE_BUS_OFF && now >= canNextRecover) {
      canNextRecover = now + 1000;
      twai_initiate_recovery();
      snprintf(state, sizeof state, "CAN bus-off, recovering");
    } else if (s.state == TWAI_STATE_STOPPED) {
      twai_start();
    } else if (s.state == TWAI_STATE_RUNNING) {
      if (s.tx_error_counter > 96 || s.rx_error_counter > 96)
        snprintf(state, sizeof state, "CAN %u kbit/s, errors (no transceiver?)", cfg.canKbps);
      else snprintf(state, sizeof state, "CAN %u kbit/s", cfg.canKbps);
      canTelemetry(now);
    }
  }
  twai_message_t m;
  for (int k = 0; k < 8 && twai_receive(&m, 0) == ESP_OK; k++) {
    rxN++;
    canLog(m, false);
    if (m.extd || m.rtr) continue;
    uint32_t base = cfg.canCmdId;
    if (m.identifier >= base + 1 && m.identifier <= base + 4) {
      // base+1 drive, base+2 tank, base+3 raw, base+4 command byte
      binCommand(SRC_CAN, (uint8_t)(m.identifier - base), m.data, m.data_length_code);
    }
  }
}

static void uartLoop() {
  int n = 0;
  while (Serial1.available() && n++ < 256) {
    char c = Serial1.read();
    rxN++;
    if (c == '\r') continue;
    if (c == '\n') {
      uartBuf[uartLen] = 0;
      if (uartLen) comms::lineIn(SRC_UART, uartBuf);
      uartLen = 0;
    } else if (uartLen < sizeof uartBuf - 1) uartBuf[uartLen++] = c;
    else {
      uartLen = 0;  // overlong line: drop it
      errN++;
    }
  }
}

static uint32_t nextI2cStatus = 0;

static void i2cLoop(uint32_t now) {
  I2cMsg m;
  while (i2cQ && xQueueReceive(i2cQ, &m, 0) == pdTRUE) {
    rxN++;
    if (m.len >= 1) binCommand(SRC_I2C, m.b[0], m.b + 1, m.len - 1);
  }
  if (now >= nextI2cStatus) {
    nextI2cStatus = now + 50;
    updateI2cStatus();
  }
}

void loop() {
  uint32_t now = millis();
  switch (active) {
    case PortMode::Uart: uartLoop(); break;
    case PortMode::Can: canLoop(now); break;
    case PortMode::I2c: i2cLoop(now); break;
    default: break;
  }
}

PortMode mode() { return active; }
const char* stateText() { return state; }
uint32_t rxCount() { return rxN; }
uint32_t txCount() { return txN; }
uint32_t errCount() { return errN; }

bool uartReady() { return active == PortMode::Uart; }

size_t uartWrite(const char* s, size_t n) {
  if (active != PortMode::Uart) return 0;
  if ((size_t)Serial1.availableForWrite() < n) {
    errN++;
    return 0;  // never block the control loop on a slow UART
  }
  txN += n;
  return Serial1.write((const uint8_t*)s, n);
}

bool canSend(uint32_t id, bool ext, const uint8_t* d, uint8_t len, String& why) {
  if (active != PortMode::Can || !canInstalled) {
    why = "The expansion port is not in CAN mode";
    return false;
  }
  if (len > 8) len = 8;
  twai_message_t m = {};
  m.identifier = id & (ext ? 0x1FFFFFFF : 0x7FF);
  m.extd = ext;
  m.data_length_code = len;
  memcpy(m.data, d, len);
  if (twai_transmit(&m, pdMS_TO_TICKS(5)) != ESP_OK) {
    errN++;
    why = "CAN transmit failed (bus-off or no transceiver?)";
    return false;
  }
  txN++;
  canLog(m, true);
  return true;
}

int canSince(uint32_t after, CanFrame* out, int max) {
  int n = 0;
  uint32_t first = after + 1;
  if (canSeq >= (uint32_t)CAN_RING && first < canSeq - CAN_RING + 1) first = canSeq - CAN_RING + 1;
  for (uint32_t s = first; s <= canSeq && n < max; s++) out[n++] = canRing[s % CAN_RING];
  return n;
}

int ioRead() {
  if (ioActive == IoMode::Off) return -1;
  if (ioActive == IoMode::Out) return ioOut;
  return digitalRead(pins::EXP_IO);
}

bool ioWrite(bool v) {
  if (ioActive != IoMode::Out) return false;
  ioOut = v;
  digitalWrite(pins::EXP_IO, v);
  return true;
}

}  // namespace port
