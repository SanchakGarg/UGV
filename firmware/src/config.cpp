#include "config.h"

#include <Preferences.h>

Config cfg;

static const char* NS = "tink";
static const char* KEY = "cfg";

static const char* PORT_NAMES[] = {"off", "uart", "can", "i2c"};
static const char* IO_NAMES[] = {"off", "in", "out"};
static const char* FX_NAMES[] = {"off", "status", "solid", "rainbow", "scanner", "drive", "eyes", "custom"};
static const char* SRC_NAMES[] = {"any", "web", "usb", "uart", "can", "i2c"};

const char* portModeName(PortMode m) { return PORT_NAMES[(int)m]; }
const char* ioModeName(IoMode m) { return IO_NAMES[(int)m]; }
const char* ledFxName(LedFx f) { return FX_NAMES[(int)f]; }

bool portModeFromName(const char* s, PortMode& out) {
  if (!s) return false;
  for (int i = 0; i < 4; i++)
    if (!strcasecmp(s, PORT_NAMES[i])) {
      out = (PortMode)i;
      return true;
    }
  return false;
}

static void setDefaults() {
  cfg = Config();
  cfg.nets.push_back({"HomeHub", "duckie-hub"});
  TINK_BENCH_IDENTITY();  // bench environment only: the rover's names never come back, not even after a reset
}

static String colorHex(uint32_t c) {
  char b[8];
  snprintf(b, sizeof b, "#%06lx", (unsigned long)(c & 0xFFFFFF));
  return b;
}

void cfgToJson(JsonObject o, bool secrets) {
  o["name"] = cfg.name;

  JsonObject w = o["wifi"].to<JsonObject>();
  JsonArray nets = w["nets"].to<JsonArray>();
  for (auto& n : cfg.nets) {
    JsonObject j = nets.add<JsonObject>();
    j["ssid"] = n.ssid;
    if (secrets) j["pass"] = n.pass;
    else j["lock"] = n.pass.length() > 0;
  }
  w["ap_ssid"] = cfg.apSsid;
  if (secrets) w["ap_pass"] = cfg.apPass;
  else w["ap_lock"] = cfg.apPass.length() > 0;
  w["timeout"] = cfg.staTimeoutS;

  JsonObject c = o["ctrl"].to<JsonObject>();
  c["src"] = cfg.ctrlSrc;
  c["timeout"] = cfg.cmdTimeoutMs;
  c["max"] = cfg.maxDuty;
  c["ramp"] = cfg.ramp;
  c["turn"] = cfg.turnGain;

  JsonObject m = o["mot"].to<JsonObject>();
  m["freq"] = cfg.pwmFreq;
  JsonArray inv = m["inv"].to<JsonArray>();
  JsonArray pos = m["pos"].to<JsonArray>();
  JsonArray en = m["en"].to<JsonArray>();
  for (int i = 0; i < 4; i++) {
    inv.add(cfg.inv[i]);
    pos.add(cfg.pos[i]);
    en.add(cfg.motEn[i]);
  }
  m["apv"] = cfg.ampsPerVolt;
  m["trip"] = cfg.tripAmps;
  m["fault_v"] = cfg.faultVolts;
  m["deadband"] = cfg.deadband;
  m["min_duty"] = cfg.minDuty;

  JsonObject p = o["port"].to<JsonObject>();
  p["mode"] = portModeName(cfg.portMode);
  p["baud"] = cfg.uartBaud;
  p["can_kbps"] = cfg.canKbps;
  p["i2c_addr"] = cfg.i2cAddr;
  p["can_cmd"] = cfg.canCmdId;
  p["can_tel"] = cfg.canTelId;
  p["tel_hz"] = cfg.canTelHz;
  o["io35"] = ioModeName(cfg.io35);

  JsonObject imu = o["imu"].to<JsonObject>();
  imu["en"] = cfg.imuEn;
  imu["rot"] = cfg.imuRot;
  imu["z"] = cfg.imuZ;

  JsonObject pw = o["pwr"].to<JsonObject>();
  pw["en"] = cfg.pwrEn;
  pw["addr"] = cfg.inaAddr;
  pw["shunt"] = cfg.shuntOhm;
  pw["vmin"] = cfg.battMin;
  pw["vmax"] = cfg.battMax;

  JsonObject l = o["led"].to<JsonObject>();
  JsonArray ln = l["n"].to<JsonArray>();
  ln.add(cfg.ledN[0]);
  ln.add(cfg.ledN[1]);
  l["br"] = cfg.ledBr;
  l["fx"] = ledFxName(cfg.ledFx);
  l["color"] = colorHex(cfg.ledColor);
  l["eyeRev"] = cfg.eyeRev;
  l["eyeMirror"] = cfg.eyeMirror;
}

// Small helpers: copy a value if the key is present, clamp it, and remember whether it changed.
template <typename T>
static bool takeNum(JsonVariantConst v, T& dst, double lo, double hi) {
  if (v.isNull() || !(v.is<double>() || v.is<long>() || v.is<bool>())) return false;
  double d = v.as<double>();
  if (d < lo) d = lo;
  if (d > hi) d = hi;
  T nv = (T)d;
  if (nv == dst) return false;
  dst = nv;
  return true;
}

static bool takeBool(JsonVariantConst v, bool& dst) {
  if (v.isNull()) return false;
  bool nv = v.as<bool>();
  if (nv == dst) return false;
  dst = nv;
  return true;
}

static bool takeStr(JsonVariantConst v, String& dst, size_t maxLen) {
  if (!v.is<const char*>()) return false;
  String nv = v.as<const char*>();
  if (nv.length() > maxLen) nv = nv.substring(0, maxLen);
  if (nv == dst) return false;
  dst = nv;
  return true;
}

static bool isSource(const String& s) {
  for (auto n : SRC_NAMES)
    if (s == n) return true;
  return false;
}

uint32_t cfgPatch(JsonObjectConst p, bool secrets) {
  uint32_t ch = 0;

  String name = cfg.name;
  if (takeStr(p["name"], name, 24)) {
    name.toLowerCase();
    String clean;
    for (char c : name)
      if (isalnum((unsigned char)c) || c == '-') clean += c;
    if (clean.length() && clean != cfg.name) {
      cfg.name = clean;
      ch |= CH_NAME;
    }
  }

  JsonObjectConst w = p["wifi"];
  if (!w.isNull()) {
    if (secrets && w["nets"].is<JsonArrayConst>()) {
      cfg.nets.clear();
      for (JsonObjectConst n : w["nets"].as<JsonArrayConst>()) {
        const char* s = n["ssid"] | "";
        if (*s) cfg.nets.push_back({s, n["pass"] | ""});
      }
      ch |= CH_WIFI;
    }
    if (takeStr(w["ap_ssid"], cfg.apSsid, 32)) ch |= CH_WIFI;
    String ap = cfg.apPass;
    if (takeStr(w["ap_pass"], ap, 63)) {
      if (ap.length() == 0 || ap.length() >= 8) {  // WPA2 needs 8+ characters
        cfg.apPass = ap;
        ch |= CH_WIFI;
      }
    }
    if (takeNum(w["timeout"], cfg.staTimeoutS, 4, 60)) ch |= CH_WIFI;
  }

  JsonObjectConst c = p["ctrl"];
  if (!c.isNull()) {
    String src = cfg.ctrlSrc;
    if (takeStr(c["src"], src, 8) && isSource(src)) {
      cfg.ctrlSrc = src;
      ch |= CH_CTRL;
    }
    if (takeNum(c["timeout"], cfg.cmdTimeoutMs, 100, 5000)) ch |= CH_CTRL;
    if (takeNum(c["max"], cfg.maxDuty, 0.05, 1.0)) ch |= CH_CTRL;
    if (takeNum(c["ramp"], cfg.ramp, 0.2, 50.0)) ch |= CH_CTRL;
    if (takeNum(c["turn"], cfg.turnGain, 0.1, 1.0)) ch |= CH_CTRL;
  }

  JsonObjectConst m = p["mot"];
  if (!m.isNull()) {
    if (takeNum(m["freq"], cfg.pwmFreq, 1000, 25000)) ch |= CH_MOTOR;
    for (int i = 0; i < 4; i++) {
      if (takeBool(m["inv"][i], cfg.inv[i])) ch |= CH_MOTOR;
      if (takeNum(m["pos"][i], cfg.pos[i], 0, 3)) ch |= CH_MOTOR;
      if (takeBool(m["en"][i], cfg.motEn[i])) ch |= CH_MOTOR;
    }
    if (takeNum(m["apv"], cfg.ampsPerVolt, 0.1, 500.0)) ch |= CH_MOTOR;
    if (takeNum(m["trip"], cfg.tripAmps, 0.5, 60.0)) ch |= CH_MOTOR;
    if (takeNum(m["fault_v"], cfg.faultVolts, 0.3, 3.1)) ch |= CH_MOTOR;
    if (takeNum(m["deadband"], cfg.deadband, 0.0, 0.3)) ch |= CH_MOTOR;
    if (takeNum(m["min_duty"], cfg.minDuty, 0.0, 0.6)) ch |= CH_MOTOR;
    // Older settings (and clients) only know the side: keep the motor's end, M1/M2 front and M3/M4 rear.
    if (m["pos"].isNull() && m["side"].is<JsonArrayConst>())
      for (int i = 0; i < 4; i++) {
        JsonVariantConst s = m["side"][i];
        if (s.isNull()) continue;
        uint8_t np = (i < 2 ? 0 : 2) | (s.as<int>() ? 1 : 0);
        if (np != cfg.pos[i]) {
          cfg.pos[i] = np;
          ch |= CH_MOTOR;
        }
      }
  }

  JsonObjectConst pt = p["port"];
  if (!pt.isNull()) {
    PortMode pm;
    if (portModeFromName(pt["mode"].as<const char*>(), pm) && pm != cfg.portMode) {
      cfg.portMode = pm;
      ch |= CH_PORT;
    }
    if (takeNum(pt["baud"], cfg.uartBaud, 1200, 2000000)) ch |= CH_PORT;
    if (pt["can_kbps"].is<int>()) {
      uint16_t k = pt["can_kbps"].as<int>();
      static const uint16_t ok[] = {25, 50, 100, 125, 250, 500, 800, 1000};
      for (auto v : ok)
        if (v == k && k != cfg.canKbps) {
          cfg.canKbps = k;
          ch |= CH_PORT;
        }
    }
    if (takeNum(pt["i2c_addr"], cfg.i2cAddr, 0x08, 0x77)) ch |= CH_PORT;
    if (takeNum(pt["can_cmd"], cfg.canCmdId, 0, 0x7F0)) ch |= CH_PORT;
    if (takeNum(pt["can_tel"], cfg.canTelId, 0, 0x7F0)) ch |= CH_PORT;
    if (takeNum(pt["tel_hz"], cfg.canTelHz, 0, 50)) ch |= CH_PORT;
  }
  if (p["io35"].is<const char*>()) {
    const char* s = p["io35"];
    for (int i = 0; i < 3; i++)
      if (!strcmp(s, IO_NAMES[i]) && cfg.io35 != (IoMode)i) {
        cfg.io35 = (IoMode)i;
        ch |= CH_IO;
      }
  }

  JsonObjectConst imu = p["imu"];
  if (!imu.isNull()) {
    if (takeBool(imu["en"], cfg.imuEn)) ch |= CH_IMU;
    if (imu["rot"].is<int>()) {  // any angle, snapped to the nearest 90 degrees
      int r = ((imu["rot"].as<int>() % 360) + 360) % 360;
      uint16_t nr = ((r + 45) / 90 % 4) * 90;
      if (nr != cfg.imuRot) {
        cfg.imuRot = nr;
        ch |= CH_IMU;
      }
    }
    if (imu["z"].is<int>()) {
      int8_t nz = imu["z"].as<int>() < 0 ? -1 : 1;
      if (nz != cfg.imuZ) {
        cfg.imuZ = nz;
        ch |= CH_IMU;
      }
    }
  }

  JsonObjectConst pw = p["pwr"];
  if (!pw.isNull()) {
    if (takeBool(pw["en"], cfg.pwrEn)) ch |= CH_PWR;
    if (takeNum(pw["addr"], cfg.inaAddr, 0x40, 0x4F)) ch |= CH_PWR;
    if (takeNum(pw["shunt"], cfg.shuntOhm, 0.0001, 10.0)) ch |= CH_PWR;
    if (takeNum(pw["vmin"], cfg.battMin, 0.0, 60.0)) ch |= CH_PWR;
    if (takeNum(pw["vmax"], cfg.battMax, 0.0, 60.0)) ch |= CH_PWR;
  }

  JsonObjectConst l = p["led"];
  if (!l.isNull()) {
    if (takeNum(l["n"][0], cfg.ledN[0], 0, 300)) ch |= CH_LED;
    if (takeNum(l["n"][1], cfg.ledN[1], 0, 300)) ch |= CH_LED;
    if (takeNum(l["br"], cfg.ledBr, 0, 255)) ch |= CH_LED;
    if (takeBool(l["eyeRev"], cfg.eyeRev)) ch |= CH_LED;
    if (takeBool(l["eyeMirror"], cfg.eyeMirror)) ch |= CH_LED;
    if (l["fx"].is<const char*>()) {
      const char* s = l["fx"];
      for (int i = 0; i < (int)(sizeof FX_NAMES / sizeof *FX_NAMES); i++)
        if (!strcmp(s, FX_NAMES[i]) && cfg.ledFx != (LedFx)i) {
          cfg.ledFx = (LedFx)i;
          ch |= CH_LED;
        }
    }
    if (l["color"].is<const char*>()) {
      const char* s = l["color"];
      if (*s == '#') s++;
      uint32_t col = strtoul(s, nullptr, 16) & 0xFFFFFF;
      if (col != cfg.ledColor) {
        cfg.ledColor = col;
        ch |= CH_LED;
      }
    }
  }
  TINK_BENCH_IDENTITY();  // bench environment only: a settings change cannot bring the rover's names back
  return ch;
}

void cfgSave() {
  JsonDocument doc;
  cfgToJson(doc.to<JsonObject>(), true);
  String s;
  serializeJson(doc, s);
  Preferences pr;
  pr.begin(NS, false);
  pr.putString(KEY, s);
  pr.end();
}

void cfgLoad() {
  setDefaults();
  Preferences pr;
  if (!pr.begin(NS, true)) return;  // namespace not created yet: first boot
  String s = pr.getString(KEY, "");
  pr.end();
  if (!s.length()) return;
  JsonDocument doc;
  if (deserializeJson(doc, s)) return;
  cfgPatch(doc.as<JsonObjectConst>(), true);
}

void cfgReset() {
  Preferences pr;
  pr.begin(NS, false);
  pr.clear();
  pr.end();
  setDefaults();
}

void cfgRememberNet(const String& ssid, const String& pass) {
  for (size_t i = 0; i < cfg.nets.size(); i++)
    if (cfg.nets[i].ssid == ssid) {
      cfg.nets.erase(cfg.nets.begin() + i);
      break;
    }
  cfg.nets.insert(cfg.nets.begin(), {ssid, pass});
  if (cfg.nets.size() > 8) cfg.nets.resize(8);
}

bool cfgForgetNet(const String& ssid) {
  for (size_t i = 0; i < cfg.nets.size(); i++)
    if (cfg.nets[i].ssid == ssid) {
      cfg.nets.erase(cfg.nets.begin() + i);
      return true;
    }
  return false;
}
