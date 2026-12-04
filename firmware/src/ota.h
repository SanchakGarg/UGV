// Firmware updates over Wi-Fi: a .bin uploaded to POST /api/ota (the web interface's System page or curl), or
// espota (`pio run -e glyph_ota -t upload`). Either one disarms the motors first and restarts into the new firmware.
#pragma once
#include <Arduino.h>

class AsyncWebServer;

namespace ota {

void begin(AsyncWebServer& server);  // after net::begin()
void loop();

}  // namespace ota
