// One protocol on every link: newline-delimited JSON (or the text CLI) over WebSocket, USB serial, the J6 UART
// and HTTP. CAN and I2C carry a compact binary form of the same commands (see README).
#pragma once
#include <Arduino.h>

enum Src : uint8_t { SRC_NONE, SRC_WEB, SRC_USB, SRC_UART, SRC_CAN, SRC_I2C, SRC_HTTP, SRC_BUTTON, SRC_SCRIPT };

namespace comms {

void begin();
void loop();

// Thread-safe: may be called from the web server task or the I2C slave task.
void enqueue(Src src, uint32_t client, const char* data, size_t len);
void wsEvent(uint32_t client, bool connected);

// Main-loop only: a complete line from USB serial or the J6 UART.
void lineIn(Src src, const char* line);

// Motion permission: "control source" in the settings decides who may drive.
bool motionAllowed(Src s);
void noteMotion(Src s);
const char* srcName(Src s);

String lastTelemetry();  // the latest telemetry JSON (thread-safe copy)

// What the computer on USB / UART (the Jetson's teleop_web.py) last reported, for the code blocks. Thread-safe.
struct HostSnap {
  bool fresh;     // it reported within the last 3 s
  bool rec;       // recording
  char nav[12];   // navigation state: "off", "mapping", "driving", ... ("" if it doesn't say)
  float navD;     // metres to the goal, NAN if none
};
HostSnap hostSnap();

}  // namespace comms
