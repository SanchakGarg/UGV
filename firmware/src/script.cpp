#include "script.h"

#include <LittleFS.h>
#include <Preferences.h>
#include <Wire.h>
#include <esp_system.h>

#include "comms.h"
#include "config.h"
#include "log.h"
#include "lua.hpp"
#include "motors.h"
#include "pins.h"
#include "sensors.h"

namespace script {

static constexpr size_t MAX_SRC = 16 * 1024;
static constexpr size_t MEM_LIMIT = 48 * 1024;  // per Lua state
static constexpr int MAX_UI = 12;
static constexpr int MAX_SENSORS = 16;

// ---------------------------------------------------------------- shared store
// Declarations and values both scripts, telemetry and the web page see. Guarded by `lock`.
enum UiType : uint8_t { UI_SLIDER, UI_COLOR, UI_TOGGLE, UI_BUTTON };
static const char* UI_TYPE_NAMES[] = {"slider", "color", "toggle", "button"};

struct UiDef {
  char id[16];
  char label[28];
  uint8_t type;
  float min, max, step, v;  // colour: v holds 0xRRGGBB
  uint32_t presses;         // button: count of presses from the page
  uint32_t seen;            // button: presses already handed to the script
};

struct SensorDef {
  char id[16];
  char label[28];
  char unit[10];
  float min, max, warnLo, warnHi, v;  // NAN = not set
  uint8_t dp;
};

static SemaphoreHandle_t lock;
struct Lock {
  Lock() { xSemaphoreTake(lock, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(lock); }
};

static UiDef ui[MAX_UI];
static int nUi = 0;
static SensorDef sens[MAX_SENSORS];
static int nSens = 0;
static uint32_t version = 1;

static portMUX_TYPE snapMux = portMUX_INITIALIZER_UNLOCKED;
static leds::State snap = {};

// ---------------------------------------------------------------- runtimes
struct Mem {
  size_t used = 0, limit = MEM_LIMIT;
};

struct Rt {
  const char* name;
  const char* path;
  const char* key;  // Preferences key: run at boot
  lua_State* L = nullptr;
  Mem mem;
  volatile uint8_t st = ST_STOP;
  volatile uint8_t req = 0;  // 1 = (re)start, 2 = stop; handled by the task that owns the state
  String err;                // guarded by `lock`
  uint32_t startUs = 0, budgetUs = 0;
  uint32_t lastUs = 0;  // duration of the last call
  uint32_t nextRead = 0;
  uint32_t printWindow = 0;
  uint8_t prints = 0;
  uint32_t hostWindow = 0;  // host.send(): at most a few a second
  uint8_t hostSends = 0;
  String upload;
  int nextPart = 0;
  Rt(const char* n, const char* p, const char* k) : name(n), path(p), key(k) {}
};

static Rt rt[2] = {{"lights", "/lights.lua", "scr_l"}, {"sensors", "/sensors.lua", "scr_s"}};
static bool fsOk = false;

static Rt* rtOf(lua_State* L) { return *(Rt**)lua_getextraspace(L); }

static void* alloc(void* ud, void* ptr, size_t osize, size_t nsize) {
  Mem* m = (Mem*)ud;
  if (!ptr) osize = 0;
  if (nsize == 0) {
    free(ptr);
    m->used -= osize;
    return nullptr;
  }
  if (m->used - osize + nsize > m->limit) return nullptr;
  void* p = realloc(ptr, nsize);
  if (p) m->used = m->used - osize + nsize;
  return p;
}

static void hook(lua_State* L, lua_Debug*) {
  Rt* r = rtOf(L);
  if (micros() - r->startUs > r->budgetUs)
    luaL_error(L, "took longer than %d ms and was stopped (an endless loop?)", (int)(r->budgetUs / 1000));
}

static void setErr(Rt& r, const String& e) {
  {
    Lock g;
    r.err = e;
  }
  r.st = e.length() ? ST_ERR : r.st;
}

static void closeRt(Rt& r) {
  if (r.L) lua_close(r.L);
  r.L = nullptr;
  r.mem.used = 0;
}

// Calls the function below the nargs arguments on top of the stack, inside the time budget.
static bool call(Rt& r, int nargs, uint32_t budgetMs) {
  r.startUs = micros();
  r.budgetUs = budgetMs * 1000;
  int rc = lua_pcall(r.L, nargs, 0, 0);
  r.lastUs = micros() - r.startUs;
  if (rc == LUA_OK) return true;
  String e = lua_isstring(r.L, -1) ? lua_tostring(r.L, -1) : "error";
  if (rc == LUA_ERRMEM) e = String(r.name) + ": out of memory (scripts get " + (MEM_LIMIT / 1024) + " kB)";
  lua_pop(r.L, 1);
  loge("%s script stopped: %s", r.name, e.c_str());
  closeRt(r);
  setErr(r, e);
  return false;
}

// Calls global `fn` if the script defines it. Returns false if it failed (the script is then stopped).
static bool callGlobal(Rt& r, const char* fn, int nargs, uint32_t budgetMs) {
  lua_getglobal(r.L, fn);
  if (!lua_isfunction(r.L, -1)) {
    lua_pop(r.L, 1 + nargs);
    return true;
  }
  if (nargs) lua_insert(r.L, -(nargs + 1));
  return call(r, nargs, budgetMs);
}

// ---------------------------------------------------------------- helpers
static float optNum(lua_State* L, int t, const char* k, float def) {
  if (!lua_istable(L, t)) return def;
  lua_getfield(L, t, k);
  float v = lua_isnumber(L, -1) ? (float)lua_tonumber(L, -1) : def;
  lua_pop(L, 1);
  return v;
}

static void copyStr(char* dst, size_t n, const char* s) {
  strncpy(dst, s ? s : "", n - 1);
  dst[n - 1] = 0;
}

static bool validId(const char* s) {
  if (!s || !*s || strlen(s) > 15) return false;
  for (const char* p = s; *p; p++)
    if (!isalnum((unsigned char)*p) && *p != '_') return false;
  return true;
}

static uint32_t parseHex(const char* s) {
  if (s && *s == '#') s++;
  return s ? strtoul(s, nullptr, 16) & 0xFFFFFF : 0;
}

static int pushRgb(lua_State* L, uint32_t c) {
  lua_pushinteger(L, (c >> 16) & 255);
  lua_pushinteger(L, (c >> 8) & 255);
  lua_pushinteger(L, c & 255);
  return 3;
}

// ---------------------------------------------------------------- common API
static int l_millis(lua_State* L) {
  lua_pushinteger(L, (lua_Integer)(millis() & 0x7FFFFFFF));
  return 1;
}

static int l_print(lua_State* L) {
  Rt* r = rtOf(L);
  uint32_t now = millis();
  if (now - r->printWindow > 1000) {
    r->printWindow = now;
    if (r->prints > 5) logw("%s: %d more prints were dropped (at most 5 a second)", r->name, r->prints - 5);
    r->prints = 0;
  }
  if (++r->prints > 5) return 0;
  String line;
  int n = lua_gettop(L);
  for (int i = 1; i <= n; i++) {
    if (i > 1) line += "  ";
    line += luaL_tolstring(L, i, nullptr);
    lua_pop(L, 1);
  }
  logi("[%s] %s", r->name, line.c_str());
  return 0;
}

static int l_stop(lua_State* L) {
  motors::stop();
  return 0;
}

static int l_estop(lua_State* L) {
  Rt* r = rtOf(L);
  const char* why = luaL_optstring(L, 1, "stopped by a script");
  motors::estop(String(r->name) + " script: " + why);
  return 0;
}

// ---------------------------------------------------------------- the Jetson (teleop_web.py on USB / UART)
// host.send(kind, value [, x, y]) -> true if passed on. kind "nav": value "start", "stop", "toggle", "home",
// "clear" or "goto" (x metres ahead, y metres left); kind "rec": "start", "stop" or "toggle". The board relays it
// as host_cmd, exactly like the buttons on the web page. A refusal (no Jetson) goes to the log.
static int l_hostSend(lua_State* L) {
  Rt* r = rtOf(L);
  const char* k = luaL_checkstring(L, 1);
  const char* v = luaL_optstring(L, 2, "toggle");
  luaL_argcheck(L, !strcmp(k, "nav") || !strcmp(k, "rec"), 1, "must be \"nav\" or \"rec\"");
  uint32_t now = millis();
  if (now - r->hostWindow > 1000) {
    r->hostWindow = now;
    r->hostSends = 0;
  }
  if (++r->hostSends > 4) {  // a script calling it every frame by mistake
    lua_pushboolean(L, false);
    return 1;
  }
  JsonDocument d;
  d["t"] = k;
  d["v"] = v;
  if (lua_isnumber(L, 3)) d["x"] = (float)lua_tonumber(L, 3);
  if (lua_isnumber(L, 4)) d["y"] = (float)lua_tonumber(L, 4);
  String js;
  serializeJson(d, js);
  comms::enqueue(SRC_SCRIPT, 0, js.c_str(), js.length());
  lua_pushboolean(L, true);
  return 1;
}

// host.online() -> true while the Jetson reports in
static int l_hostOnline(lua_State* L) {
  lua_pushboolean(L, comms::hostSnap().fresh);
  return 1;
}

// host.nav() -> state ("off", "starting", "mapping", "planning", "driving", "blocked", "lost", "waiting",
// "arrived"), metres to the goal (or nil); nil when no Jetson
static int l_hostNav(lua_State* L) {
  comms::HostSnap h = comms::hostSnap();
  if (!h.fresh) {
    lua_pushnil(L);
    return 1;
  }
  lua_pushstring(L, h.nav[0] ? h.nav : "off");
  if (isnan(h.navD)) lua_pushnil(L);
  else lua_pushnumber(L, h.navD);
  return 2;
}

// host.rec() -> true while recording; nil when no Jetson
static int l_hostRec(lua_State* L) {
  comms::HostSnap h = comms::hostSnap();
  if (h.fresh) lua_pushboolean(L, h.rec);
  else lua_pushnil(L);
  return 1;
}

static void setNum(lua_State* L, const char* k, float v) {
  lua_pushnumber(L, v);
  lua_setfield(L, -2, k);
}
static void setBool(lua_State* L, const char* k, bool v) {
  lua_pushboolean(L, v);
  lua_setfield(L, -2, k);
}
static void setNil(lua_State* L, const char* k) {
  lua_pushnil(L);
  lua_setfield(L, -2, k);
}

// Refreshes the global `rover` table and leaves it on the stack.
static void pushRover(lua_State* L) {
  leds::State s;
  portENTER_CRITICAL(&snapMux);
  s = snap;
  portEXIT_CRITICAL(&snapMux);
  sensors::Imu imu;
  sensors::Power pw;
  sensors::get(imu, pw);

  lua_getglobal(L, "rover");
  setBool(L, "armed", s.armed);
  setBool(L, "estop", s.estop);
  setBool(L, "failsafe", s.failsafe);
  setBool(L, "online", s.online);
  setBool(L, "hotspot", s.apMode);
  setNum(L, "left", s.left);
  setNum(L, "right", s.right);
  setNum(L, "throttle", (s.left + s.right) / 2);
  setNum(L, "turn", (s.left - s.right) / 2);
  if (pw.ok) {
    float span = cfg.battMax - cfg.battMin;
    setNum(L, "volts", pw.v);
    setNum(L, "amps", pw.a);
    setNum(L, "battery", span > 0.1f ? constrain((pw.v - cfg.battMin) / span * 100, 0.0f, 100.0f) : 0);
  } else {
    setNil(L, "volts");
    setNil(L, "amps");
    setNil(L, "battery");
  }
  if (imu.ok) {
    setNum(L, "heading", imu.e[0]);
    setNum(L, "roll", imu.e[1]);
    setNum(L, "pitch", imu.e[2]);
  } else {
    setNil(L, "heading");
    setNil(L, "roll");
    setNil(L, "pitch");
  }
  lua_getfield(L, -1, "s");
  {
    Lock g;
    for (int i = 0; i < nSens; i++) {
      if (isnan(sens[i].v)) lua_pushnil(L);
      else lua_pushnumber(L, sens[i].v);
      lua_setfield(L, -2, sens[i].id);
    }
  }
  lua_pop(L, 1);
}

// ---------------------------------------------------------------- lights API
static int stripArg(lua_State* L, int i) {
  int s = (int)luaL_checkinteger(L, i);
  luaL_argcheck(L, s == 1 || s == 2, i, "strip is 1 or 2");
  return s - 1;
}
static float chan(lua_State* L, int i) { return constrain((float)luaL_optnumber(L, i, 0), 0.0f, 255.0f) / 255.0f; }

static int l_ledCount(lua_State* L) {
  lua_pushinteger(L, leds::count(stripArg(L, 1)));
  return 1;
}
static int l_ledSet(lua_State* L) {
  int s = stripArg(L, 1);
  int i = (int)luaL_checkinteger(L, 2);
  if (i >= 1 && i <= leds::count(s)) leds::scriptPixel(s, i - 1, chan(L, 3), chan(L, 4), chan(L, 5));
  return 0;
}
static int l_ledFill(lua_State* L) {
  int s = stripArg(L, 1);
  float r = chan(L, 2), g = chan(L, 3), b = chan(L, 4);
  for (int i = 0, n = leds::count(s); i < n; i++) leds::scriptPixel(s, i, r, g, b);
  return 0;
}
static int l_ledClear(lua_State* L) {
  for (int s = 0; s < 2; s++)
    if (lua_isnoneornil(L, 1) || stripArg(L, 1) == s)
      for (int i = 0, n = leds::count(s); i < n; i++) leds::scriptPixel(s, i, 0, 0, 0);
  return 0;
}
static int l_ledHsv(lua_State* L) {
  float h = (float)luaL_checknumber(L, 1), s = (float)luaL_optnumber(L, 2, 1), v = (float)luaL_optnumber(L, 3, 1);
  h = fmodf(h, 1.0f);
  if (h < 0) h += 1;
  s = constrain(s, 0.0f, 1.0f);
  v = constrain(v, 0.0f, 1.0f);
  float hh = h * 6, f = hh - floorf(hh), p = v * (1 - s), q = v * (1 - s * f), t = v * (1 - s * (1 - f));
  float r, g, b;
  switch ((int)hh % 6) {
    case 0: r = v, g = t, b = p; break;
    case 1: r = q, g = v, b = p; break;
    case 2: r = p, g = v, b = t; break;
    case 3: r = p, g = q, b = v; break;
    case 4: r = t, g = p, b = v; break;
    default: r = v, g = p, b = q; break;
  }
  lua_pushinteger(L, lroundf(r * 255));
  lua_pushinteger(L, lroundf(g * 255));
  lua_pushinteger(L, lroundf(b * 255));
  return 3;
}
static int l_ledHex(lua_State* L) { return pushRgb(L, parseHex(luaL_checkstring(L, 1))); }

// ui.slider(id, label, min, max, default [, step]) etc. Values survive a restart of the script.
static UiDef oldUi[MAX_UI];
static int nOldUi = 0;

static int addUi(lua_State* L, uint8_t type) {
  const char* id = luaL_checkstring(L, 1);
  luaL_argcheck(L, validId(id), 1, "use up to 15 letters, digits or _");
  const char* label = luaL_optstring(L, 2, id);
  UiDef d = {};
  copyStr(d.id, sizeof d.id, id);
  copyStr(d.label, sizeof d.label, label);
  d.type = type;
  switch (type) {
    case UI_SLIDER:
      d.min = (float)luaL_optnumber(L, 3, 0);
      d.max = (float)luaL_optnumber(L, 4, 1);
      if (d.max <= d.min) d.max = d.min + 1;
      d.v = constrain((float)luaL_optnumber(L, 5, d.min), d.min, d.max);
      d.step = (float)luaL_optnumber(L, 6, (d.max - d.min) / 100);
      break;
    case UI_COLOR: d.v = (float)parseHex(luaL_optstring(L, 3, "#ffffff")); break;
    case UI_TOGGLE: d.v = lua_toboolean(L, 3) ? 1 : 0; break;
    case UI_BUTTON: break;
  }
  Lock g;
  for (int i = 0; i < nUi; i++)
    if (!strcmp(ui[i].id, id)) return luaL_error(L, "ui control '%s' declared twice", id);
  if (nUi >= MAX_UI) return luaL_error(L, "at most %d ui controls", MAX_UI);
  for (int i = 0; i < nOldUi; i++)
    if (!strcmp(oldUi[i].id, id) && oldUi[i].type == type) {
      d.v = type == UI_SLIDER ? constrain(oldUi[i].v, d.min, d.max) : oldUi[i].v;
      d.presses = d.seen = oldUi[i].presses;
    }
  ui[nUi++] = d;
  version++;
  return 0;
}
static int l_uiSlider(lua_State* L) { return addUi(L, UI_SLIDER); }
static int l_uiColor(lua_State* L) { return addUi(L, UI_COLOR); }
static int l_uiToggle(lua_State* L) { return addUi(L, UI_TOGGLE); }
static int l_uiButton(lua_State* L) { return addUi(L, UI_BUTTON); }

static UiDef* findUi(const char* id) {
  for (int i = 0; i < nUi; i++)
    if (!strcmp(ui[i].id, id)) return &ui[i];
  return nullptr;
}

static int l_uiGet(lua_State* L) {
  const char* id = luaL_checkstring(L, 1);
  UiDef d;
  {
    Lock g;
    UiDef* p = findUi(id);
    if (!p) return luaL_error(L, "no ui control '%s' (declare it with ui.slider/color/toggle/button)", id);
    d = *p;
  }
  switch (d.type) {
    case UI_COLOR: return pushRgb(L, (uint32_t)d.v);
    case UI_TOGGLE: lua_pushboolean(L, d.v != 0); return 1;
    case UI_BUTTON: lua_pushboolean(L, d.presses != d.seen); return 1;
    default: lua_pushnumber(L, d.v); return 1;
  }
}

static int l_uiPressed(lua_State* L) {
  const char* id = luaL_checkstring(L, 1);
  Lock g;
  UiDef* p = findUi(id);
  if (!p) return luaL_error(L, "no ui control '%s'", id);
  bool hit = p->presses != p->seen;
  p->seen = p->presses;
  lua_pushboolean(L, hit);
  return 1;
}

// ---------------------------------------------------------------- sensors API
static int l_sensorAdd(lua_State* L) {
  const char* id = luaL_checkstring(L, 1);
  luaL_argcheck(L, validId(id), 1, "use up to 15 letters, digits or _");
  SensorDef d = {};
  copyStr(d.id, sizeof d.id, id);
  copyStr(d.label, sizeof d.label, luaL_optstring(L, 2, id));
  copyStr(d.unit, sizeof d.unit, luaL_optstring(L, 3, ""));
  d.min = optNum(L, 4, "min", NAN);
  d.max = optNum(L, 4, "max", NAN);
  d.warnLo = optNum(L, 4, "warn_below", NAN);
  d.warnHi = optNum(L, 4, "warn_above", NAN);
  d.dp = (uint8_t)constrain((int)optNum(L, 4, "decimals", 1), 0, 4);
  d.v = NAN;
  Lock g;
  for (int i = 0; i < nSens; i++)
    if (!strcmp(sens[i].id, id)) return luaL_error(L, "sensor '%s' added twice", id);
  if (nSens >= MAX_SENSORS) return luaL_error(L, "at most %d sensors", MAX_SENSORS);
  sens[nSens++] = d;
  version++;
  return 0;
}

static int l_sensorSet(lua_State* L) {
  const char* id = luaL_checkstring(L, 1);
  float v = lua_isnil(L, 2) ? NAN : (float)luaL_checknumber(L, 2);
  Lock g;
  for (int i = 0; i < nSens; i++)
    if (!strcmp(sens[i].id, id)) {
      sens[i].v = v;
      return 0;
    }
  return luaL_error(L, "no sensor '%s' (add it first with sensor.add)", id);
}

static int l_sensorGet(lua_State* L) {
  const char* id = luaL_checkstring(L, 1);
  Lock g;
  for (int i = 0; i < nSens; i++)
    if (!strcmp(sens[i].id, id)) {
      if (isnan(sens[i].v)) lua_pushnil(L);
      else lua_pushnumber(L, sens[i].v);
      return 1;
    }
  lua_pushnil(L);
  return 1;
}

static int addrArg(lua_State* L, int i) {
  int a = (int)luaL_checkinteger(L, i);
  luaL_argcheck(L, a >= 0x08 && a <= 0x77, i, "I2C address 0x08..0x77");
  return a;
}

// i2c.read(addr, reg, n) -> n bytes, or nil if the device did not answer. reg = nil reads without a register.
static int l_i2cRead(lua_State* L) {
  int a = addrArg(L, 1);
  int n = (int)luaL_optinteger(L, 3, 1);
  luaL_argcheck(L, n >= 1 && n <= 32, 3, "1..32 bytes");
  if (!lua_isnoneornil(L, 2)) {
    Wire.beginTransmission(a);
    Wire.write((uint8_t)luaL_checkinteger(L, 2));
    if (Wire.endTransmission(false) != 0) {
      lua_pushnil(L);
      return 1;
    }
  }
  if (Wire.requestFrom(a, n) != n) {
    lua_pushnil(L);
    return 1;
  }
  luaL_checkstack(L, n, "too many bytes");
  for (int i = 0; i < n; i++) lua_pushinteger(L, Wire.read());
  return n;
}

// i2c.write(addr, byte, byte, ...) -> true if the device acknowledged. The first byte is usually the register.
static int l_i2cWrite(lua_State* L) {
  int a = addrArg(L, 1);
  int n = lua_gettop(L);
  Wire.beginTransmission(a);
  for (int i = 2; i <= n; i++) Wire.write((uint8_t)luaL_checkinteger(L, i));
  lua_pushboolean(L, Wire.endTransmission() == 0);
  return 1;
}

static int l_i2cProbe(lua_State* L) {
  Wire.beginTransmission(addrArg(L, 1));
  lua_pushboolean(L, Wire.endTransmission() == 0);
  return 1;
}

// Only pins nothing else uses: GPIO35 while the GPIO35 setting is off, GPIO17/18 while the J6 port is off.
static int pinArg(lua_State* L, int i) {
  int p = (int)luaL_checkinteger(L, i);
  bool ok = (p == pins::EXP_IO && cfg.io35 == IoMode::Off) ||
            ((p == pins::PORT_A || p == pins::PORT_B) && cfg.portMode == PortMode::Off);
  if (!ok)
    luaL_error(L, "GPIO%d is not free for scripts (use 35 with the GPIO35 setting off, or 17/18 with the J6 port off)",
               p);
  return p;
}

static int l_gpioMode(lua_State* L) {
  int p = pinArg(L, 1);
  const char* m = luaL_checkstring(L, 2);
  if (!strcmp(m, "out")) pinMode(p, OUTPUT);
  else if (!strcmp(m, "in")) pinMode(p, INPUT);
  else if (!strcmp(m, "in_pullup")) pinMode(p, INPUT_PULLUP);
  else if (!strcmp(m, "in_pulldown")) pinMode(p, INPUT_PULLDOWN);
  else return luaL_error(L, "mode is \"in\", \"in_pullup\", \"in_pulldown\" or \"out\"");
  return 0;
}
static int l_gpioRead(lua_State* L) {
  lua_pushinteger(L, digitalRead(pinArg(L, 1)));
  return 1;
}
static int l_gpioWrite(lua_State* L) {
  int p = pinArg(L, 1);
  digitalWrite(p, lua_isboolean(L, 2) ? lua_toboolean(L, 2) : luaL_checkinteger(L, 2) != 0);
  return 0;
}

// ---------------------------------------------------------------- start / stop
static void openLib(lua_State* L, const char* name, lua_CFunction f) {
  luaL_requiref(L, name, f, 1);
  lua_pop(L, 1);
}

static void newLib(lua_State* L, const char* name, const luaL_Reg* fns) {
  luaL_newlib(L, fns);  // NOLINT: macro
  lua_setglobal(L, name);
}

static lua_State* newState(Rt& r) {
  r.mem = Mem();
  lua_State* L = lua_newstate(alloc, &r.mem);
  if (!L) return nullptr;
  *(Rt**)lua_getextraspace(L) = &r;
  openLib(L, LUA_GNAME, luaopen_base);
  openLib(L, LUA_TABLIBNAME, luaopen_table);
  openLib(L, LUA_STRLIBNAME, luaopen_string);
  openLib(L, LUA_MATHLIBNAME, luaopen_math);
  openLib(L, LUA_UTF8LIBNAME, luaopen_utf8);
  openLib(L, LUA_COLIBNAME, luaopen_coroutine);
  for (const char* k : {"dofile", "loadfile"}) {
    lua_pushnil(L);
    lua_setglobal(L, k);
  }
  lua_register(L, "print", l_print);
  lua_register(L, "millis", l_millis);

  lua_newtable(L);  // rover
  lua_newtable(L);
  lua_setfield(L, -2, "s");
  lua_pushcfunction(L, l_stop);
  lua_setfield(L, -2, "stop");
  lua_pushcfunction(L, l_estop);
  lua_setfield(L, -2, "estop");
  lua_setglobal(L, "rover");
  static const luaL_Reg host[] = {{"send", l_hostSend}, {"online", l_hostOnline}, {"nav", l_hostNav},
                                  {"rec", l_hostRec},   {nullptr, nullptr}};
  newLib(L, "host", host);

  if (&r == &rt[LIGHTS]) {
    static const luaL_Reg led[] = {{"count", l_ledCount}, {"set", l_ledSet}, {"fill", l_ledFill},
                                   {"clear", l_ledClear}, {"hsv", l_ledHsv}, {"hex", l_ledHex},
                                   {nullptr, nullptr}};
    static const luaL_Reg uiL[] = {{"slider", l_uiSlider}, {"color", l_uiColor}, {"toggle", l_uiToggle},
                                   {"button", l_uiButton}, {"get", l_uiGet},     {"pressed", l_uiPressed},
                                   {nullptr, nullptr}};
    newLib(L, "led", led);
    newLib(L, "ui", uiL);
  } else {
    static const luaL_Reg sensor[] = {{"add", l_sensorAdd}, {"set", l_sensorSet}, {"get", l_sensorGet},
                                      {nullptr, nullptr}};
    static const luaL_Reg i2c[] = {{"read", l_i2cRead}, {"write", l_i2cWrite}, {"probe", l_i2cProbe},
                                   {nullptr, nullptr}};
    static const luaL_Reg gpio[] = {{"mode", l_gpioMode}, {"read", l_gpioRead}, {"write", l_gpioWrite},
                                    {nullptr, nullptr}};
    newLib(L, "sensor", sensor);
    newLib(L, "i2c", i2c);
    newLib(L, "gpio", gpio);
  }
  lua_sethook(L, hook, LUA_MASKCOUNT, 500);
  return L;
}

static void clearDecls(Rt& r) {
  Lock g;
  if (&r == &rt[LIGHTS]) {
    memcpy(oldUi, ui, sizeof ui);
    nOldUi = nUi;
    nUi = 0;
  } else {
    nSens = 0;
  }
  version++;
}

static bool readFile(const char* path, String& out) {
  out = "";
  if (!fsOk || !LittleFS.exists(path)) return false;
  File f = LittleFS.open(path, "r");
  if (!f) return false;
  out = f.readString();
  f.close();
  return true;
}

// Owned by the task that runs the script.
static void startRt(Rt& r) {
  closeRt(r);
  clearDecls(r);
  setErr(r, "");
  r.st = ST_STOP;
  String src;
  if (!readFile(r.path, src) || !src.length()) {
    setErr(r, "No script saved yet.");
    return;
  }
  r.L = newState(r);
  if (!r.L) {
    setErr(r, "Not enough memory to start Lua.");
    return;
  }
  if (luaL_loadbuffer(r.L, src.c_str(), src.length(), &r == &rt[LIGHTS] ? "=lights" : "=sensors") != LUA_OK) {
    String e = lua_tostring(r.L, -1);
    closeRt(r);
    setErr(r, e);
    return;
  }
  if (!call(r, 0, 200)) return;
  if (&r == &rt[SENSORS]) {
    pushRover(r.L);
    lua_pop(r.L, 1);
    if (!callGlobal(r, "setup", 0, 500)) return;
  }
  r.st = ST_RUN;
  r.nextRead = 0;
  logi("%s script running (%u bytes of Lua memory)", r.name, (unsigned)r.mem.used);
}

static void stopRt(Rt& r) {
  closeRt(r);
  clearDecls(r);
  setErr(r, "");
  r.st = ST_STOP;
}

static void service(Rt& r) {
  uint8_t q = r.req;
  if (!q) return;
  r.req = 0;
  if (q == 1) startRt(r);
  else stopRt(r);
}

static void setAutorun(Rt& r, bool on) {
  Preferences pr;
  pr.begin("tink", false);
  pr.putBool(r.key, on);
  pr.end();
}

// ---------------------------------------------------------------- public
void begin() {
  lock = xSemaphoreCreateMutex();
  fsOk = LittleFS.begin(true);
  if (!fsOk) loge("Script storage (LittleFS) could not be mounted");
  // After a crash, do not start scripts: a script that crashes the board must not lock it in a reboot loop.
  esp_reset_reason_t why = esp_reset_reason();
  bool crashed = why == ESP_RST_PANIC || why == ESP_RST_INT_WDT || why == ESP_RST_TASK_WDT || why == ESP_RST_WDT;
  Preferences pr;
  bool ok = pr.begin("tink", true);
  for (auto& r : rt) {
    bool on = ok && pr.getBool(r.key, false);
    if (on && crashed) {
      logw("%s script not started: the board restarted after a crash. Press Run to start it.", r.name);
      setErr(r, "Not started after a crash restart. Press Run to start it again.");
    } else if (on) r.req = 1;
  }
  if (ok) pr.end();
}

void noteState(const leds::State& s) {
  portENTER_CRITICAL(&snapMux);
  snap = s;
  portEXIT_CRITICAL(&snapMux);
}

void lightsService() { service(rt[LIGHTS]); }

bool lightsFrame(float t) {
  Rt& r = rt[LIGHTS];
  if (r.st != ST_RUN || !r.L) return false;
  lua_getglobal(r.L, "frame");
  if (!lua_isfunction(r.L, -1)) {
    lua_pop(r.L, 1);
    return false;
  }
  lua_pushnumber(r.L, t);
  pushRover(r.L);
  return call(r, 2, 4);
}

void sensorsTick() {
  Rt& r = rt[SENSORS];
  service(r);
  if (r.st != ST_RUN || !r.L) return;
  uint32_t now = millis();
  if ((int32_t)(now - r.nextRead) < 0) return;
  lua_getglobal(r.L, "interval");
  int every = lua_isnumber(r.L, -1) ? (int)lua_tointeger(r.L, -1) : 100;
  lua_pop(r.L, 1);
  r.nextRead = now + constrain(every, 10, 60000);
  pushRover(r.L);
  lua_pop(r.L, 1);
  callGlobal(r, "read", 0, 20);
}

bool which(const char* name, Which& out) {
  if (!name) return false;
  if (!strcmp(name, "lights")) out = LIGHTS;
  else if (!strcmp(name, "sensors")) out = SENSORS;
  else return false;
  return true;
}

const char* whichName(Which w) { return rt[w].name; }

bool put(Which w, int part, bool last, const char* src, String& msg) {
  Rt& r = rt[w];
  if (part == 0) {
    r.upload = "";
    r.nextPart = 0;
  }
  if (part != r.nextPart) {
    msg = "Upload pieces arrived out of order. Save again.";
    r.upload = "";
    r.nextPart = 0;
    return false;
  }
  r.upload += src ? src : "";
  r.nextPart++;
  if (r.upload.length() > MAX_SRC) {
    msg = String("Scripts can be at most ") + (MAX_SRC / 1024) + " kB.";
    r.upload = "";
    r.nextPart = 0;
    return false;
  }
  if (!last) return true;

  String code = r.upload;
  r.upload = "";
  r.nextPart = 0;
  // Syntax check before anything is replaced.
  Mem m;
  m.limit = 80 * 1024;
  lua_State* L = lua_newstate(alloc, &m);
  if (!L) {
    msg = "Not enough memory to check the script.";
    return false;
  }
  bool ok = luaL_loadbuffer(L, code.c_str(), code.length(), w == LIGHTS ? "=lights" : "=sensors") == LUA_OK;
  if (!ok) msg = lua_tostring(L, -1);
  lua_close(L);
  if (!ok) return false;

  if (!fsOk) {
    msg = "Script storage is not available.";
    return false;
  }
  File f = LittleFS.open(r.path, "w");
  if (!f || f.print(code) != code.length()) {
    if (f) f.close();
    msg = "Could not save the script.";
    return false;
  }
  f.close();
  run(w);
  msg = String(r.name) + " script saved and started";
  return true;
}

bool load(Which w, String& src) { return readFile(rt[w].path, src); }

void run(Which w) {
  setAutorun(rt[w], true);
  rt[w].req = 1;
  if (w == LIGHTS) lightsService();
}

void stop(Which w) {
  setAutorun(rt[w], false);
  rt[w].req = 2;
  if (w == LIGHTS) lightsService();
}

State state(Which w) { return (State)rt[w].st; }

String error(Which w) {
  Lock g;
  return rt[w].err;
}

bool setUi(const char* id, JsonVariantConst v, String& why) {
  Lock g;
  UiDef* p = id ? findUi(id) : nullptr;
  if (!p) {
    why = "No such control. The lights script may have changed.";
    return false;
  }
  switch (p->type) {
    case UI_SLIDER:
      if (!v.is<float>()) return why = "Expected a number", false;
      p->v = constrain(v.as<float>(), p->min, p->max);
      break;
    case UI_COLOR:
      if (!v.is<const char*>()) return why = "Expected a colour like #ff8800", false;
      p->v = (float)parseHex(v.as<const char*>());
      break;
    case UI_TOGGLE: p->v = v.as<bool>() ? 1 : 0; break;
    case UI_BUTTON: p->presses++; break;
  }
  return true;
}

uint32_t uiVersion() {
  Lock g;
  return version;
}

static void putNum(JsonObject o, const char* k, float v) {
  if (!isnan(v)) o[k] = v;
}

void uiDoc(JsonDocument& d) {
  d["t"] = "script_ui";
  Lock g;
  d["ver"] = version;
  JsonArray u = d["ui"].to<JsonArray>();
  for (int i = 0; i < nUi; i++) {
    JsonObject o = u.add<JsonObject>();
    o["id"] = ui[i].id;
    o["label"] = ui[i].label;
    o["type"] = UI_TYPE_NAMES[ui[i].type];
    if (ui[i].type == UI_SLIDER) {
      o["min"] = ui[i].min;
      o["max"] = ui[i].max;
      o["step"] = ui[i].step;
      o["v"] = ui[i].v;
    } else if (ui[i].type == UI_COLOR) {
      char b[8];
      snprintf(b, sizeof b, "#%06lx", (unsigned long)ui[i].v);
      o["v"] = b;
    } else if (ui[i].type == UI_TOGGLE) {
      o["v"] = ui[i].v != 0;
    }
  }
  JsonArray s = d["sensors"].to<JsonArray>();
  for (int i = 0; i < nSens; i++) {
    JsonObject o = s.add<JsonObject>();
    o["id"] = sens[i].id;
    o["label"] = sens[i].label;
    o["unit"] = sens[i].unit;
    o["dp"] = sens[i].dp;
    putNum(o, "min", sens[i].min);
    putNum(o, "max", sens[i].max);
    putNum(o, "lo", sens[i].warnLo);
    putNum(o, "hi", sens[i].warnHi);
  }
}

static const char* ST_NAMES[] = {"stop", "run", "err"};

void telemetry(JsonObject o) {
  for (int w = 0; w < 2; w++) {
    JsonObject s = o[w == LIGHTS ? "l" : "s"].to<JsonObject>();
    s["st"] = ST_NAMES[rt[w].st];
    s["us"] = rt[w].lastUs;
    s["mem"] = (uint32_t)rt[w].mem.used;
  }
  Lock g;
  o["ver"] = version;
  for (int w = 0; w < 2; w++)
    if (rt[w].err.length()) o[w == LIGHTS ? "l" : "s"]["err"] = rt[w].err;
  JsonArray v = o["v"].to<JsonArray>();
  for (int i = 0; i < nSens; i++) {
    if (isnan(sens[i].v)) v.add(nullptr);
    else v.add(roundf(sens[i].v * 1000) / 1000);
  }
}

String statusText() {
  String s;
  for (int w = 0; w < 2; w++) {
    s += String(rt[w].name) + " script: " + ST_NAMES[rt[w].st];
    String e = error((Which)w);
    if (e.length()) s += " (" + e + ")";
    s += "\n";
  }
  Lock g;
  for (int i = 0; i < nSens; i++) {
    s += String("  ") + sens[i].label + ": ";
    s += isnan(sens[i].v) ? String("--") : String(sens[i].v, (unsigned)sens[i].dp);
    if (sens[i].unit[0]) s += String(" ") + sens[i].unit;
    s += "\n";
  }
  return s;
}

}  // namespace script
