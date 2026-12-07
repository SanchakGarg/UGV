#include "leds.h"

#include <Adafruit_NeoPixel.h>

#include <esp_random.h>

#include "config.h"
#include "pins.h"
#include "script.h"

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

// ---------------------------------------------------------------------------------------------------- eyes
// The two headlights act as a pair of eyes. Each eye is a short row of pixels (4 on the rover): a soft bright
// "pupil" sits on a dim iris and slides along the row to look left and right; the eyelid closes the row towards
// its middle. A mood picked from the rover's state sets where the eyes look, how open and bright they are and
// how often they blink; springs and filters move every value there smoothly, so the moods blend into each other.
//
// Layout: with pixels on both strips, strip 1 is one eye and strip 2 the other. With pixels on one strip only,
// its first half is one eye and its second half the other (4 + 4 chained on one data line).
namespace eyes {

enum Mood : uint8_t { WAKE, IDLE, DROWSY, SLEEP, ALERT, DRIVE, LOST, ALARM };

static constexpr float DROWSY_AFTER = 45;   // s without anything happening: eyelids get heavy
static constexpr float SLEEP_AFTER = 120;   // s: eyes close, a slow glow breathes in the middle

// Gaze is in the rover's frame: -1 = fully to its left, +1 = fully to its right.
static float gaze = 0, gazeVel = 0, gazeTarget = 0;
static float lid[2] = {0, 0};             // openness per eye (0 = shut), starts shut so the eyes wake up
static float width = 0.6f;               // pupil width in pixels (sigma)
static float level = 0;                  // overall brightness 0..1
static RGB col = {0, 0, 0};
static float blinkT = -1, blinkLen = 0.16f;  // time into the running blink, -1 = none
static int blinksQueued = 0;
static float nextBlink = 2, nextLook = 1;   // times (s) of the next spontaneous blink and glance
static float surprise = 0, brace = 0;       // short reactions to hard acceleration / hard braking
static float greet = 0;                     // happy squint when someone opens the interface
static float quietSince = 0;                // last time anything happened (for drowsy / sleep)
static float lastFwd = 0, fwdRate = 0, lastT = -1;
static Mood lastMood = WAKE;
static float wakeAt = -1;  // when the wake-up animation started
static bool lastClients = false, lastArmed = false, lastAp = false;

static float frand(float a, float b) { return a + (b - a) * (esp_random() / 4294967295.0f); }
static float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
static float approach(float v, float target, float rate, float dt) { return v + (target - v) * (1 - expf(-rate * dt)); }
static RGB mix(RGB a, RGB b, float k) { return {a.r + (b.r - a.r) * k, a.g + (b.g - a.g) * k, a.b + (b.b - a.b) * k}; }

static void blink(int n = 1, float len = 0.16f) {
  if (blinkT < 0) blinkT = 0;
  blinkLen = len;
  blinksQueued = max(blinksQueued, n - 1);
}

// How far the running blink has shut the eyes, 0..1: fast close, slower open.
static float blinkShut(float dt) {
  if (blinkT < 0) return 0;
  blinkT += dt;
  float b = blinkT / blinkLen;
  if (b >= 1) {
    blinkT = blinksQueued-- > 0 ? 0 : -1;
    if (blinksQueued < 0) blinksQueued = 0;
    return 0;
  }
  return b < 0.4f ? b / 0.4f : 1 - (b - 0.4f) / 0.6f;
}

static Mood pickMood(const State& st, float t, bool moving) {
  if (st.estop) return ALARM;
  if (st.armed && st.failsafe) return LOST;
  if (st.bootWindow) return WAKE;
  if (moving) return DRIVE;
  if (st.armed) return ALERT;
  float quiet = t - quietSince;
  return quiet > SLEEP_AFTER ? SLEEP : quiet > DROWSY_AFTER ? DROWSY : IDLE;
}

// Logical pixel (eye e: 0 = rover's left, 1 = right; position u: 0 = its left end .. 1 = right end) -> strip, index.
static void mapPixel(int e, int j, int m, int& s, int& i) {
  int n0 = strip[0].numPixels(), n1 = strip[1].numPixels();
  int pe = cfg.eyeRev ? 1 - e : e;          // physical eye: first or second in the wiring
  int pj = cfg.eyeRev ? m - 1 - j : j;      // reversed chain also runs each eye the other way
  if (cfg.eyeMirror && pe == 1) pj = m - 1 - pj;
  if (n0 && n1) {
    s = pe;
    i = pj;
  } else {
    s = n0 ? 0 : 1;
    i = pe * m + pj;
  }
}

// Gamma on the animation, brightness setting as the linear peak: px() squares the brightness too, which leaves
// only ~14 steps at the default setting, too few for a smooth blink.
static void pxEye(int s, int i, RGB c) {
  float br = cfg.ledBr;
  auto q = [&](float v) {
    v = clampf(v, 0, 1);
    return (uint8_t)(v * v * br + 0.5f);
  };
  strip[s].setPixelColor(i, q(c.r), q(c.g), q(c.b));
}

static int eyePixels() {
  int n0 = strip[0].numPixels(), n1 = strip[1].numPixels();
  if (n0 && n1) return min(n0, n1);
  return (n0 ? n0 : n1) / 2;
}

static void frame(float t, const State& st) {
  float dt = lastT < 0 ? 0.025f : clampf(t - lastT, 0.001f, 0.1f);
  lastT = t;

  float fwd = (st.left + st.right) / 2, turn = (st.left - st.right) / 2;  // turn > 0 = turning right
  bool moving = fabsf(fwd) > 0.04f || fabsf(turn) > 0.06f;
  fwdRate = approach(fwdRate, (fabsf(fwd) - fabsf(lastFwd)) / dt, 20, dt);
  lastFwd = fwd;

  // Anything happening keeps the eyes awake; waking from a doze comes with a startled blink.
  bool event = moving || st.armed != lastArmed || st.clients != lastClients || st.apMode != lastAp || st.estop;
  if (event) {
    if (lastMood == SLEEP || lastMood == DROWSY) {
      surprise = 1;
      blink(2, 0.12f);
    }
    quietSince = t;
  }
  if (st.clients && !lastClients) {
    greet = 1;
    blink(2, 0.14f);
  }
  lastArmed = st.armed;
  lastClients = st.clients;
  lastAp = st.apMode;

  Mood mood = pickMood(st, t, moving);
  if (mood != lastMood && (mood == ALERT || mood == ALARM)) blink(1, 0.12f);
  lastMood = mood;

  // Targets for this mood
  RGB tcol = hex(cfg.ledColor);
  float tOpen = 1, tWidth = 0.6f, tLevel = 0.7f, squintL = 0, squintR = 0;
  float lookEvery[2] = {1.5f, 4.0f}, lookRange = 0.7f, blinkEvery[2] = {2.5f, 6.0f}, gazeK = 260;
  bool wander = true;

  switch (mood) {
    case WAKE: {  // shut, flutter open, glance left and right
      if (wakeAt < 0) wakeAt = t;
      float a = t - wakeAt;
      tOpen = a < 0.35f ? 0 : a < 0.6f ? 0.45f : a < 0.75f ? 0.1f : 1;
      gazeTarget = a < 1.0f ? 0 : a < 1.35f ? -0.8f : a < 1.7f ? 0.8f : 0;
      tLevel = 0.75f;
      wander = false;
      blinkT = -1;
      nextBlink = t + 2;
      break;
    }
    case IDLE:
      tLevel = 0.55f * (0.88f + 0.12f * sinf(t * 1.6f));
      if (!st.online && !st.apMode) lookEvery[0] = 0.6f, lookEvery[1] = 1.6f, lookRange = 0.95f;  // searching
      break;
    case DROWSY:
      tOpen = 0.45f + 0.1f * sinf(t * 0.7f);
      if (fmodf(t, 11.0f) > 9.6f) tOpen = 0.12f;  // nods off, then catches itself
      tLevel = 0.35f;
      lookEvery[0] = 5, lookEvery[1] = 10, lookRange = 0.35f;
      blinkEvery[0] = 3, blinkEvery[1] = 7;
      gazeK = 40;
      break;
    case SLEEP:
      tOpen = 0.25f + 0.15f * (0.5f - 0.5f * cosf(t * 6.2832f / 5));  // shut to a slit that breathes slowly
      tLevel = 0.45f;
      gazeTarget = 0;
      wander = false;
      blinkT = -1;
      nextBlink = t + 1;
      break;
    case ALERT:
      tLevel = 0.85f;
      tWidth = 0.5f;
      lookEvery[0] = 0.8f, lookEvery[1] = 2.5f, lookRange = 0.55f;
      break;
    case DRIVE: {
      float speed = fabsf(fwd);
      wander = false;
      gazeK = 120;
      tLevel = 0.75f + 0.25f * speed;
      tWidth = 0.65f - 0.25f * speed;  // focuses as it speeds up
      gazeTarget = clampf(turn * 2.2f, -1, 1);
      if (turn > 0.08f) squintR = 0.3f * clampf(turn * 3, 0, 1);  // squints on the inside of the turn
      if (turn < -0.08f) squintL = 0.3f * clampf(-turn * 3, 0, 1);
      if (fwd < -0.04f) {  // reversing: wide, cautious glances over each shoulder
        gazeTarget = clampf(gazeTarget + 0.75f * sinf(t * 2.4f), -1, 1);
        tWidth = 0.75f;
        tOpen = 0.85f;
        tLevel = 0.6f;
      }
      blinkEvery[0] = 4, blinkEvery[1] = 9;
      break;
    }
    case LOST:  // armed but the commands stopped: confused, darting eyes, amber
      tcol = {1, 0.5f, 0};
      tLevel = 0.8f;
      squintL = 0.35f;
      lookEvery[0] = 0.25f, lookEvery[1] = 0.6f, lookRange = 0.95f;
      break;
    case ALARM:  // emergency stop: red, narrowed, pulsing
      tcol = {1, 0.02f, 0.02f};
      tOpen = 0.7f;
      tWidth = 0.9f;
      tLevel = 0.45f + 0.55f * (0.5f + 0.5f * sinf(t * 7.5f));
      gazeTarget = 0;
      wander = false;
      break;
  }

  // Reactions on top of the mood
  if (mood == DRIVE) {
    if (fwdRate > 1.2f) surprise = fmaxf(surprise, clampf(fwdRate / 3, 0, 1));
    if (fwdRate < -1.2f) brace = fmaxf(brace, clampf(-fwdRate / 3, 0, 1));
  }
  surprise = fmaxf(0, surprise - dt * 2.5f);
  brace = fmaxf(0, brace - dt * 2.0f);
  greet = fmaxf(0, greet - dt * 0.8f);
  tOpen = clampf(tOpen + 0.3f * surprise - 0.35f * brace - 0.3f * greet, 0, 1);
  tWidth += 0.35f * surprise - 0.15f * brace;
  tLevel = clampf(tLevel + 0.3f * surprise + 0.2f * brace + 0.25f * greet, 0, 1);

  // Spontaneous glances and blinks
  if (wander && t >= nextLook) {
    float r = frand(-1, 1);
    gazeTarget = lookRange * r * fabsf(r) * 1.3f;  // mostly small glances, sometimes a big one
    gazeTarget = clampf(gazeTarget, -lookRange, lookRange);
    if (frand(0, 1) < 0.3f) gazeTarget = 0;     // back to straight ahead
    nextLook = t + frand(lookEvery[0], lookEvery[1]);
  }
  if (mood != WAKE && mood != SLEEP && t >= nextBlink) {
    blink(frand(0, 1) < 0.2f ? 2 : 1, mood == DROWSY ? 0.45f : 0.16f);
    nextBlink = t + frand(blinkEvery[0], blinkEvery[1]);
  }

  // Move everything towards its target
  float k = gazeK, c = 2 * sqrtf(k);  // critically damped: quick saccade, no overshoot
  gazeVel += (k * (gazeTarget - gaze) - c * gazeVel) * dt;
  gaze = clampf(gaze + gazeVel * dt, -1.2f, 1.2f);
  float shut = blinkShut(dt);
  float lidRate = mood == SLEEP || mood == DROWSY ? 3 : 14;
  lid[0] = approach(lid[0], tOpen * (1 - squintL), lidRate, dt);
  lid[1] = approach(lid[1], tOpen * (1 - squintR), lidRate, dt);
  width = approach(width, tWidth, 6, dt);
  level = approach(level, tLevel, 8, dt);
  col = mix(col, tcol, 1 - expf(-5 * dt));

  // Draw
  int m = eyePixels();
  for (int s = 0; s < 2; s++) strip[s].clear();
  if (m < 1) return;
  float mid = (m - 1) / 2.0f;
  float scaleU = m / 4.0f;  // keep the look the same on longer rows
  for (int e = 0; e < 2; e++) {
    float open = lid[e] * (1 - shut);
    float half = open * (mid + 0.8f);                         // eyelid closes the row towards its middle
    float centre = mid + clampf(gaze, -1, 1) * mid * 0.9f;    // pupil position
    float sig = fmaxf(0.25f, width * scaleU);
    float lidK = clampf(open * 3, 0, 1);                      // shut eyes go dark, a slit still glows
    for (int j = 0; j < m; j++) {
      float x = (float)j;
      float pupil = expf(-(x - centre) * (x - centre) / (2 * sig * sig));
      float v = 0.18f + 0.82f * pupil;
      float mask = clampf((half - fabsf(x - mid)) / 0.8f + 0.5f, 0, 1);
      if (mood == ALARM) {  // frown: brighter towards the nose
        float nose = e == 0 ? x / fmaxf(1, m - 1) : 1 - x / fmaxf(1, m - 1);
        v *= 0.55f + 0.7f * nose;
      }
      int si, pi;
      mapPixel(e, j, m, si, pi);
      if (pi < (int)strip[si].numPixels()) pxEye(si, pi, scale(col, v * mask * lidK * level));
    }
  }
}

}  // namespace eyes

int count(int s) { return s == 0 || s == 1 ? strip[s].numPixels() : 0; }

void scriptPixel(int s, int i, float r, float g, float b) { px(s, i, {r, g, b}); }

void loop(const State& st) {
  uint32_t now = millis();
  if ((int32_t)(now - nextFrame) < 0) return;
  nextFrame = now + 25;  // 40 fps
  float t = now / 1000.0f;
  RGB col = hex(cfg.ledColor);

  if (cfg.ledFx == LedFx::Custom) {
    // The lights script draws on a cleared frame. Without a running script, show the status colours instead.
    for (int s = 0; s < 2; s++) strip[s].clear();
    if (!script::lightsFrame(t))
      for (int s = 0; s < 2; s++) statusFx(s, strip[s].numPixels(), t, st);
    for (int s = 0; s < 2; s++) strip[s].show();
    lastL = st.left;
    lastR = st.right;
    return;
  }

  if (cfg.ledFx == LedFx::Eyes) {
    eyes::frame(t, st);
    for (int s = 0; s < 2; s++) strip[s].show();
    lastL = st.left;
    lastR = st.right;
    return;
  }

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
