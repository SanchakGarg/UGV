#include "leds.h"

#include <Adafruit_NeoPixel.h>

#include "config.h"
#include "pins.h"

namespace leds {

static Adafruit_NeoPixel strip[2] = {Adafruit_NeoPixel(0, pins::NEO_1, NEO_GRB + NEO_KHZ800),
                                     Adafruit_NeoPixel(0, pins::NEO_2, NEO_GRB + NEO_KHZ800)};
static uint32_t nextFrame = 0;
static float lastL = 0, lastR = 0;

struct RGB {
  float r, g, b;
};

static RGB hex(uint32_t c) { return {((c >> 16) & 255) / 255.0f, ((c >> 8) & 255) / 255.0f, (c & 255) / 255.0f}; }
static RGB scale(RGB c, float k) { return {c.r * k, c.g * k, c.b * k}; }

static void px(int s, int i, RGB c) {
  float br = cfg.ledBr / 255.0f;
  auto q = [&](float v) {
    v *= br;
    v = v < 0 ? 0 : (v > 1 ? 1 : v);
    return (uint8_t)(v * v * 255.0f + 0.5f);  // rough gamma
  };
  strip[s].setPixelColor(i, q(c.r), q(c.g), q(c.b));
}

static RGB hue(float h) {
  h = fmodf(h, 1.0f) * 6.0f;
  float x = 1 - fabsf(fmodf(h, 2.0f) - 1);
  switch ((int)h) {
    case 0: return {1, x, 0};
    case 1: return {x, 1, 0};
    case 2: return {0, 1, x};
    case 3: return {0, x, 1};
    case 4: return {x, 0, 1};
    default: return {1, 0, x};
  }
}

void begin() {
  for (int s = 0; s < 2; s++) {
    strip[s].updateLength(cfg.ledN[s]);
    strip[s].begin();
    strip[s].clear();
    strip[s].show();
  }
}

void applyConfig() {
  for (int s = 0; s < 2; s++) {
    strip[s].clear();
    strip[s].show();
    strip[s].updateLength(cfg.ledN[s]);
    strip[s].begin();
  }
}

static float breathe(float t, float period) { return 0.25f + 0.75f * (0.5f - 0.5f * cosf(t * 6.2832f / period)); }

static void statusFx(int s, int n, float t, const State& st) {
  RGB c;
  float k = 1;
  if (st.estop) {
    c = {1, 0.02f, 0.02f};
    k = fmodf(t, 0.5f) < 0.25f ? 1 : 0.15f;
  } else if (st.bootWindow) {
    c = {1, 1, 1};
    k = 0.6f;
  } else if (st.armed && st.failsafe) {
    c = {1, 0.55f, 0};
    k = fmodf(t, 0.6f) < 0.3f ? 1 : 0.2f;
  } else if (st.armed) {
    c = {0.1f, 1, 0.45f};
    k = 0.5f + 0.5f * fmaxf(fabsf(st.left), fabsf(st.right));
  } else if (st.apMode) {
    c = {0.6f, 0.2f, 1};
    k = breathe(t, 2.4f);
  } else if (st.online) {
    c = {0.1f, 0.45f, 1};
    k = breathe(t, 3.0f) * (st.clients ? 1 : 0.5f);
  } else {
    c = {1, 1, 1};
    k = breathe(t, 3.0f) * 0.3f;
  }
  for (int i = 0; i < n; i++) px(s, i, scale(c, k));
}

static void driveFx(int s, int n, float t, const State& st) {
  // strip 1 = front (headlights), strip 2 = rear (tail lights)
  float fwd = (st.left + st.right) / 2, turn = st.left - st.right;
  bool braking = fabsf(fwd) < fabsf((lastL + lastR) / 2) - 0.002f || (st.armed && fabsf(fwd) < 0.02f);
  bool blink = fmodf(t, 0.7f) < 0.35f;
  for (int i = 0; i < n; i++) {
    RGB c;
    bool leftEnd = i < n / 4, rightEnd = i >= n - n / 4;
    if (s == 0) c = scale({1, 0.95f, 0.85f}, st.armed ? 1.0f : 0.35f);
    else {
      c = scale({1, 0, 0}, braking ? 1.0f : 0.35f);
      if (fwd < -0.05f && !leftEnd && !rightEnd) c = {1, 1, 1};  // reversing light
    }
    // indicator on the side we turn towards (rear strip is mirrored when seen from behind: same index)
    if (turn > 0.25f && rightEnd) c = blink ? RGB{1, 0.5f, 0} : RGB{0, 0, 0};
    if (turn < -0.25f && leftEnd) c = blink ? RGB{1, 0.5f, 0} : RGB{0, 0, 0};
    if (st.estop) c = (blink ? RGB{1, 0, 0} : RGB{0, 0, 0});
    px(s, i, c);
  }
}

void loop(const State& st) {
  uint32_t now = millis();
  if ((int32_t)(now - nextFrame) < 0) return;
  nextFrame = now + 25;  // 40 fps
  float t = now / 1000.0f;
  RGB col = hex(cfg.ledColor);

  for (int s = 0; s < 2; s++) {
    int n = strip[s].numPixels();
    if (!n) continue;
    switch (cfg.ledFx) {
      case LedFx::Off: strip[s].clear(); break;
      case LedFx::Solid:
        for (int i = 0; i < n; i++) px(s, i, col);
        break;
      case LedFx::Rainbow:
        for (int i = 0; i < n; i++) px(s, i, hue(t * 0.2f + (float)i / n));
        break;
      case LedFx::Scanner: {
        float pos = (0.5f - 0.5f * cosf(t * 2.5f)) * (n - 1);
        for (int i = 0; i < n; i++) {
          float d = fabsf(i - pos);
          px(s, i, scale(col, d < 3 ? 1 - d / 3 : 0));
        }
        break;
      }
      case LedFx::Drive: driveFx(s, n, t, st); break;
      case LedFx::Status:
      default: statusFx(s, n, t, st); break;
    }
    strip[s].show();
  }
  lastL = st.left;
  lastR = st.right;
}

}  // namespace leds
