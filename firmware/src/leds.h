// Two NeoPixel (WS2812B) strips on J8: DATA1 = GPIO36 (front in "drive" mode), DATA2 = GPIO37 (rear).
#pragma once
#include <Arduino.h>

namespace leds {

struct State {
  bool armed, estop, failsafe, apMode, online, bootWindow, clients;
  float left, right;  // applied duty per side, -1..1
};

void begin();
void applyConfig();
void loop(const State& s);

// For the lights script: pixels per strip, and set one pixel (0..1 per channel; brightness and gamma applied).
int count(int s);
void scriptPixel(int s, int i, float r, float g, float b);

}  // namespace leds
