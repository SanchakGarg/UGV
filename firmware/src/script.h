// Code blocks: two small Lua scripts written on the web page and run on the rover, without reflashing.
//
//   lights  : draws the NeoPixels when the light effect is "custom", and declares controls (sliders, colours,
//             switches, buttons) that appear on the Lights page. Runs in the main loop (core 1).
//   sensors : reads extra sensors on the I2C bus or the free GPIOs and publishes values that show up on the
//             Status page, in telemetry and in the lights script. It may stop the rover, never drive it.
//             Runs in the sensors task (core 0), which owns the I2C bus.
//
// Each script has its own Lua state with a memory cap and a time budget per call. An error or an endless loop
// stops that script only; motor control runs on its own task and is never touched. Scripts are stored in
// LittleFS (/lights.lua, /sensors.lua) and start at boot if they were running.
#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>

#include "leds.h"

namespace script {

enum Which : uint8_t { LIGHTS = 0, SENSORS = 1 };
enum State : uint8_t { ST_STOP = 0, ST_RUN, ST_ERR };

void begin();                          // mount the filesystem, start scripts marked to run
void noteState(const leds::State& s);  // main loop: the rover state scripts see as `rover`

// Lights (main loop). Returns false when no lights script is running (the caller draws a fallback).
bool lightsFrame(float t);
void lightsService();  // main loop: starts / stops the lights script on request

// Sensors (sensors task, between the built-in sensor reads)
void sensorsTick();

// Commands (main loop)
bool which(const char* name, Which& out);
const char* whichName(Which w);
// One piece of an upload. part 0 starts a new upload; on `last` the script is checked, saved and started.
bool put(Which w, int part, bool last, const char* src, String& msg);
bool load(Which w, String& src);  // the saved source ("" if none)
void run(Which w);
void stop(Which w);
State state(Which w);
String error(Which w);

// Controls declared by the lights script
bool setUi(const char* id, JsonVariantConst v, String& why);

uint32_t uiVersion();             // changes whenever declarations (controls or sensors) change
void uiDoc(JsonDocument& d);      // {"t":"script_ui", "ui":[...], "sensors":[...]}
void telemetry(JsonObject o);     // compact state + sensor values for the telemetry message
String statusText();              // for the text CLI

}  // namespace script
