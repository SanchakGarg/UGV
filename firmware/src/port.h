// Expansion port J6. GPIO17/18 can be a UART, a CAN bus (TWAI, needs an external transceiver such as an
// SN65HVD230) or an I2C slave, so another computer can drive the rover. GPIO35 is a spare digital pin.
#pragma once
#include <Arduino.h>

#include "config.h"

namespace port {

struct CanFrame {
  uint32_t seq;
  uint32_t id;
  bool ext;
  bool rtr;
  uint8_t len;
  uint8_t d[8];
  bool tx;  // sent by us
};

void begin();
void applyConfig();  // switches the J6 mode and GPIO35 mode
void loop();

PortMode mode();
const char* stateText();  // human-readable state, e.g. "UART 115200 baud", "CAN bus-off"
uint32_t rxCount();
uint32_t txCount();
uint32_t errCount();

// UART output (used by the comms layer for replies and telemetry)
bool uartReady();
size_t uartWrite(const char* s, size_t n);

bool canSend(uint32_t id, bool ext, const uint8_t* d, uint8_t len, String& why);
int canSince(uint32_t after, CanFrame* out, int max);  // monitor ring buffer

int ioRead();  // -1 when GPIO35 is off
bool ioWrite(bool v);

}  // namespace port
