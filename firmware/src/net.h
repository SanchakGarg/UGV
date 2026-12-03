// Wi-Fi: join a saved network (HomeHub by default); if none is reachable, host our own network ("Tink").
#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>

namespace net {

void begin();
void loop();
void applyConfig(uint32_t changed);

void startAp(const char* why);  // host the setup network now (BOOT button, CLI, web)
void connectTo(const String& ssid, const String& pass);  // remember and join (the web "Connect" button)
void forget(const String& ssid);

void scanStart();
bool scanTake(JsonDocument& out);  // true once when a requested scan has finished: out = {"t":"wifi_scan",...}

bool apActive();
bool online();  // joined a network
void status(JsonObject o);
String ip();

}  // namespace net
