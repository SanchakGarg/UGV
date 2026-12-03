// HTTP + WebSocket server: serves the embedded web interface and carries the JSON protocol on /ws.
#pragma once
#include <Arduino.h>

namespace web {

void begin();
void loop();
bool send(uint32_t client, const String& s);  // false if the client is gone or its queue is full
size_t clientCount();

}  // namespace web
