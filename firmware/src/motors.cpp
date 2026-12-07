#include "motors.h"

#include "config.h"
#include "log.h"
#include "pins.h"

namespace motors {

static constexpr uint8_t RES_BITS = 10;
static constexpr uint32_t DUTY_MAX = (1u << RES_BITS) - 1;
static constexpr uint32_t SENSE_PERIOD_US = 2000;  // 500 Hz current sampling
static constexpr float OPEN_DUTY = 0.25f;          // duty above which no current means "open"
static constexpr float OPEN_AMPS = 0.10f;
static constexpr uint32_t OPEN_MS = 500;
static constexpr uint32_t TRIP_MS = 150;
static constexpr float PROBE_DUTY = 0.25f;
static constexpr uint32_t PROBE_MS = 300;

static float target[4], duty[4], ampsF[4], isVF[4], offsetV[4];
static uint8_t st[4];
static uint32_t openSince[4], overSince[4];
static uint32_t lastCmdMs = 0, lastUs = 0, lastSenseUs = 0;
static bool isArmed = false, isEstop = false, inFailsafe = false;
static String estopWhy;

#ifdef TINK_PROXIMESH_MESH
static volatile bool meshHold = false, meshTimed = false;
static volatile uint32_t meshUntil = 0;
#endif

// The control step runs in its own task (see task()); everything else calls in from the main loop.
// One recursive mutex guards the state above, so public functions can call each other.
static SemaphoreHandle_t lock;
struct Guard {
  Guard() { xSemaphoreTakeRecursive(lock, portMAX_DELAY); }
  ~Guard() { xSemaphoreGiveRecursive(lock); }
};

// timing of the control task, reported once a second
static uint32_t tCount = 0, tMaxUs = 0, tGapUs = 0, tT0 = 0, tLast = 0;
static Timing tOut;

// probe state
static int probeM = -1;
static uint32_t probeT0 = 0;
static float probePeak = 0;
static bool probeWasArmed = false;
static bool probeDone = false;
static int probeDoneM = -1;
static bool probeDoneOk = false;
static float probeDoneAmps = 0;

static inline uint8_t chL(int i) { return i * 2; }
static inline uint8_t chR(int i) { return i * 2 + 1; }

static void writeEn(bool on) { digitalWrite(pins::MOTOR_EN, on ? HIGH : LOW); }

static void out(int i, float d) {
  if (cfg.inv[i]) d = -d;
  uint32_t v = (uint32_t)(fabsf(d) * DUTY_MAX + 0.5f);
  if (v > DUTY_MAX) v = DUTY_MAX;
  if (d > 0) {
    ledcWrite(chR(i), 0);
    ledcWrite(chL(i), v);
  } else {
    ledcWrite(chL(i), 0);
    ledcWrite(chR(i), v);
  }
}

static float clamp1(float v) { return v > 1 ? 1 : (v < -1 ? -1 : (isnan(v) ? 0 : v)); }

void begin() {
  lock = xSemaphoreCreateRecursiveMutex();
  pinMode(pins::MOTOR_EN, OUTPUT);
  writeEn(false);
  for (int i = 0; i < 4; i++) {
    ledcSetup(chL(i), cfg.pwmFreq, RES_BITS);
    ledcSetup(chR(i), cfg.pwmFreq, RES_BITS);
    ledcAttachPin(pins::MOTOR_LPWM[i], chL(i));
    ledcAttachPin(pins::MOTOR_RPWM[i], chR(i));
    ledcWrite(chL(i), 0);
    ledcWrite(chR(i), 0);
    analogSetPinAttenuation(pins::MOTOR_IS[i], ADC_11db);
    target[i] = duty[i] = ampsF[i] = isVF[i] = offsetV[i] = 0;
    st[i] = cfg.motEn[i] ? ST_IDLE : ST_OFF;
  }
  analogReadResolution(12);
  lastUs = micros();
}

void applyConfig() {
  Guard g;
  for (int i = 0; i < 8; i++) ledcChangeFrequency(i, cfg.pwmFreq, RES_BITS);
}

static const char* lockWhy = nullptr;

bool arm() {
  Guard g;
  if (lockWhy) return false;
  if (isEstop) logi("Emergency stop cleared");
  isEstop = false;
  estopWhy = "";
  for (int i = 0; i < 4; i++) target[i] = duty[i] = 0;
  lastCmdMs = millis();
  if (!isArmed) logi("Motors armed");
  isArmed = true;
  writeEn(true);
  return true;
}

static void cutOutputs() {
  for (int i = 0; i < 4; i++) {
    target[i] = duty[i] = 0;
    out(i, 0);
  }
}

void disarm() {
  Guard g;
  if (isArmed) logi("Motors disarmed");
  isArmed = false;
  probeM = -1;
  writeEn(false);
  cutOutputs();
}

void lockOut(const char* why) {
  Guard g;
  if (why) disarm();
  lockWhy = why;
}

void estop(const String& reason) {
  Guard g;
  bool was = isEstop;
  isEstop = true;
  estopWhy = reason;
  isArmed = false;
  probeM = -1;
  writeEn(false);
  cutOutputs();
  if (!was) logw("Emergency stop: %s", reason.c_str());
}

void stop() {
  Guard g;
  for (int i = 0; i < 4; i++) target[i] = 0;
  lastCmdMs = millis();
}

void setTank(float l, float r) {
  Guard g;
  l = clamp1(l);
  r = clamp1(r);
  for (int i = 0; i < 4; i++) target[i] = posRight(cfg.pos[i]) ? r : l;
  lastCmdMs = millis();
}

void setDrive(float y, float x) {
  y = clamp1(y);
  x = clamp1(x) * cfg.turnGain;
  float l = y + x, r = y - x;
  float m = fmaxf(fabsf(l), fabsf(r));
  if (m > 1) {
    l /= m;
    r /= m;
  }
  setTank(l, r);
}

void setRaw(const float d[4]) {
  Guard g;
  for (int i = 0; i < 4; i++) target[i] = clamp1(d[i]);
  lastCmdMs = millis();
}

bool armed() {
  Guard g;
  return isArmed;
}
bool estopped() {
  Guard g;
  return isEstop;
}
String estopReason() {
  Guard g;
  return estopWhy;
}
bool failsafe() {
  Guard g;
  return inFailsafe;
}

float totalAmps() {
  Guard g;
  float a = 0;
  for (int i = 0; i < 4; i++) a += ampsF[i];
  return a;
}

void tel(Tel& t) {
  Guard g;
  for (int i = 0; i < 4; i++) {
    t.target[i] = target[i];
    t.duty[i] = duty[i];
    t.amps[i] = ampsF[i];
    t.isV[i] = isVF[i];
    t.st[i] = st[i];
  }
  t.armed = isArmed;
  t.estop = isEstop;
  t.failsafe = inFailsafe;
}

bool probeStart(int m, String& why) {
  Guard g;
  if (m < 0 || m > 3) {
    why = "Motor number must be 1-4";
    return false;
  }
  if (lockWhy) {
    why = lockWhy;
    return false;
  }
  if (isEstop) {
    why = "Clear the emergency stop first (arm)";
    return false;
  }
#ifdef TINK_PROXIMESH_MESH
  if (meshHold) {
    why = "Held by the mesh";
    return false;
  }
#endif
  if (probeM >= 0) {
    why = "A probe is already running";
    return false;
  }
  for (int i = 0; i < 4; i++)
    if (fabsf(duty[i]) > 0.01f) {
      why = "Stop the motors before probing";
      return false;
    }
  probeWasArmed = isArmed;
  probeM = m;
  probeT0 = millis();
  probePeak = 0;
  writeEn(true);
  logi("Probing M%d: short pulse at %d%% duty", m + 1, (int)(PROBE_DUTY * 100));
  return true;
}

bool probeTake(int& m, bool& ok, float& amps) {
  Guard g;
  if (!probeDone) return false;
  probeDone = false;
  m = probeDoneM;
  ok = probeDoneOk;
  amps = probeDoneAmps;
  return true;
}

static void finishProbe() {
  out(probeM, 0);
  duty[probeM] = 0;
  if (!probeWasArmed) writeEn(false);
  probeDoneM = probeM;
  probeDoneAmps = probePeak;
  probeDoneOk = probePeak >= OPEN_AMPS;
  probeDone = true;
  logi("Probe M%d: %s (%.2f A peak)", probeM + 1, probeDoneOk ? "motor connected" : "no current", probePeak);
  probeM = -1;
}

static void sense(uint32_t nowMs) {
  for (int i = 0; i < 4; i++) {
    float v = analogReadMilliVolts(pins::MOTOR_IS[i]) / 1000.0f;
    isVF[i] += 0.25f * (v - isVF[i]);
    bool driving = isArmed || probeM == i;
    // With the drivers asleep IS is ~0: track the ADC offset there.
    if (!driving && !isArmed) {
      offsetV[i] += 0.02f * (isVF[i] - offsetV[i]);
      if (offsetV[i] > 0.15f) offsetV[i] = 0.15f;
    }
    float a = (isVF[i] - offsetV[i]) * cfg.ampsPerVolt;
    ampsF[i] = a > 0 ? a : 0;

    // status
    uint8_t s;
    if (!cfg.motEn[i]) s = ST_OFF;
    else if (probeM == i) s = ST_PROBE;
    else if (driving && isVF[i] >= cfg.faultVolts) s = ST_FAULT;
    else if (isArmed && fabsf(duty[i]) >= OPEN_DUTY && ampsF[i] < OPEN_AMPS) {
      if (!openSince[i]) openSince[i] = nowMs;
      s = (nowMs - openSince[i] > OPEN_MS) ? ST_OPEN : ST_RUN;
    } else s = fabsf(duty[i]) > 0.02f ? ST_RUN : ST_IDLE;
    if (!(isArmed && fabsf(duty[i]) >= OPEN_DUTY && ampsF[i] < OPEN_AMPS)) openSince[i] = 0;
    st[i] = s;

    // over-current trip
    if (isArmed && ampsF[i] > cfg.tripAmps) {
      if (!overSince[i]) overSince[i] = nowMs;
      if (nowMs - overSince[i] > TRIP_MS) {
        char b[64];
        snprintf(b, sizeof b, "M%d over current (%.1f A)", i + 1, ampsF[i]);
        estop(b);
      }
    } else overSince[i] = 0;

    if (probeM == i && nowMs - probeT0 > 100 && ampsF[i] > probePeak) probePeak = ampsF[i];
  }
}

static void step() {
  Guard g;
  uint32_t nowUs = micros();
  uint32_t nowMs = millis();
  float dt = (nowUs - lastUs) / 1e6f;
  lastUs = nowUs;
  if (dt > 0.05f) dt = 0.05f;
#ifdef TINK_PROXIMESH_MESH
  const bool meshHeld = meshHold || (meshTimed && (int32_t)(nowMs - meshUntil) >= 0);
#endif

  if (nowUs - lastSenseUs >= SENSE_PERIOD_US) {
    lastSenseUs = nowUs;
    sense(nowMs);
  }

#ifdef TINK_PROXIMESH_MESH
  if (meshHeld && probeM >= 0) {  // a hold ends a running probe
    out(probeM, 0);
    duty[probeM] = 0;
    if (!probeWasArmed) writeEn(false);
    probeM = -1;
  }
#endif
  if (probeM >= 0) {
    for (int i = 0; i < 4; i++)
      if (i != probeM) out(i, 0);
    duty[probeM] = PROBE_DUTY;
    out(probeM, PROBE_DUTY);
    if (nowMs - probeT0 >= PROBE_MS) finishProbe();
    return;
  }

  inFailsafe = isArmed && (nowMs - lastCmdMs > cfg.cmdTimeoutMs);
  if (inFailsafe)
    for (int i = 0; i < 4; i++) target[i] = 0;
#ifdef TINK_PROXIMESH_MESH
  if (meshHeld)  // same stop path as the failsafe: targets to zero, the ramp brings the duty down
    for (int i = 0; i < 4; i++) target[i] = 0;
#endif

  float step = cfg.ramp * dt;
  for (int i = 0; i < 4; i++) {
    // Command (-1..1) to duty: below the deadband is zero, anything else maps onto min duty..max duty, so the
    // smallest command still overcomes the motor's friction.
    float c = (isArmed && cfg.motEn[i]) ? target[i] : 0, mag = fabsf(c), t = 0;
    if (mag >= cfg.deadband) {
      float lo = fminf(cfg.minDuty, cfg.maxDuty);
      t = copysignf(lo + mag * (cfg.maxDuty - lo), c);
    }
    if (!isArmed) duty[i] = 0;
    else if (duty[i] < t) duty[i] = fminf(duty[i] + step, t);
    else if (duty[i] > t) duty[i] = fmaxf(duty[i] - step, t);
    out(i, duty[i]);
  }
}

// 1 kHz on core 1, above the main loop and the Wi-Fi event task: Wi-Fi calls, flash writes or a slow client can stall the main loop,
// but not the ramp, the failsafe or the over-current trip.
static void task(void*) {
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(1));
    uint32_t t0 = micros();
    if (tLast && t0 - tLast > tGapUs) tGapUs = t0 - tLast;
    tLast = t0;
    step();
    uint32_t us = micros() - t0;
    if (us > tMaxUs) tMaxUs = us;
    tCount++;
    if (t0 - tT0 >= 1000000) {
      Guard g;
      tOut = {(uint16_t)tCount, (uint16_t)min(tMaxUs, 65535u), (uint16_t)min(tGapUs, 65535u)};
      tCount = tMaxUs = tGapUs = 0;
      tT0 = t0;
    }
  }
}

// Priority 20: above everything else that may run on core 1 (loopTask 1, arduino_events 19).
// Only the IPC task (24, a few µs at a time) is above it there.
void start() { xTaskCreatePinnedToCore(task, "motors", 4096, nullptr, 20, nullptr, 1); }

Timing timing() {
  Guard g;
  return tOut;
}

#ifdef TINK_PROXIMESH_MESH
void meshGate(bool hold, bool timed, uint32_t until) {
  meshUntil = until;  // deadline first, so the control task never pairs a new flag with an old deadline
  meshTimed = timed;
  meshHold = hold;
}
#endif

}  // namespace motors
