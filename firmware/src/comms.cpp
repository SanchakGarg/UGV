#include "comms.h"

#include <ArduinoJson.h>
#include <WiFi.h>

#include <map>

#include "config.h"
#include "leds.h"
#include "log.h"
#include "mesh.h"
#include "motors.h"
#include "net.h"
#include "port.h"
#include "script.h"
#include "sensors.h"
#include "web.h"

namespace comms {

static const char* SRC_NAMES[] = {"", "web", "usb", "uart", "can", "i2c", "http", "button", "script"};
const char* srcName(Src s) { return s <= SRC_SCRIPT ? SRC_NAMES[s] : ""; }

// A link that can receive replies and telemetry.
struct Link {
  bool json = false;  // speaks JSON (else the human text CLI)
  uint16_t hz = 0;    // telemetry rate, 0 = off
  uint32_t next = 0;
  uint32_t logSeq = 0;
  uint32_t canSeq = 0;
};
static Link usbL, uartL;
static std::map<uint32_t, Link> wsL;

struct Reply {
  Src src;
  uint32_t client;
  String* capture;  // CLI: collect the reply instead of sending it
};

enum MsgKind : uint8_t { MK_DATA, MK_CONNECT, MK_DISCONNECT };
struct Msg {
  MsgKind kind;
  Src src;
  uint32_t client;
  char* data;
};
static QueueHandle_t queue;

static SemaphoreHandle_t telLock;
static String telCache;

static Src lastMotion = SRC_NONE;
static uint32_t lastMotionMs = 0;
static uint32_t pendingApply = 0;
static uint32_t restartAt = 0;
static bool i2cScanWanted = false;

// A computer on USB or the UART running the camera and recorder (the Jetson's teleop_web.py). It sends "host"
// status about twice a second; the web page shows it and can ask it to start or stop a recording ("rec") or
// navigation ("nav"). Code blocks send the same two commands with host.send().
static JsonDocument hostDoc;     // its latest status, without "t"
static uint32_t hostMs = 0;      // when it arrived
static Src hostSrc = SRC_NONE;   // the link it came on
static const uint32_t HOST_FRESH_MS = 3000;
static bool hostFresh() { return hostMs && millis() - hostMs < HOST_FRESH_MS; }
static portMUX_TYPE hostMux = portMUX_INITIALIZER_UNLOCKED;
static HostSnap hostSnapV = {false, false, "", NAN};  // for the scripts (sensors run on the other core)

HostSnap hostSnap() {
  HostSnap h;
  portENTER_CRITICAL(&hostMux);
  h = hostSnapV;
  portEXIT_CRITICAL(&hostMux);
  h.fresh = hostFresh();
  return h;
}

// main loop rate, and its longest gap in the last second (how late commands can be picked up)
static uint32_t loopCount = 0, loopHz = 0, loopT0 = 0, loopLast = 0, loopGap = 0, loopGapOut = 0;

// ---------------------------------------------------------------- output
static void usbWrite(const String& s) {
  if (!Serial) return;  // no host listening: never block
  if (Serial.availableForWrite() < (int)s.length() + 1) return;
  Serial.write((const uint8_t*)s.c_str(), s.length());
  Serial.write('\n');
}

static void uartWrite(const String& s) {
  String l = s + "\n";
  port::uartWrite(l.c_str(), l.length());
}

static void send(const Reply& r, const String& s) {
  if (r.capture) {
    if (r.capture->length()) *r.capture += "\n";
    *r.capture += s;
    return;
  }
  switch (r.src) {
    case SRC_WEB: web::send(r.client, s); break;
    case SRC_USB: usbWrite(s); break;
    case SRC_UART: uartWrite(s); break;
    default: break;
  }
}

static void sendDoc(const Reply& r, const JsonDocument& d) {
  String s;
  serializeJson(d, s);
  send(r, s);
}

// To every JSON link (all web clients, and USB / UART once they have said hello).
static void broadcast(const String& s) {
  for (auto& kv : wsL) web::send(kv.first, s);
  if (usbL.json) usbWrite(s);
  if (uartL.json) uartWrite(s);
}

static void broadcastDoc(const JsonDocument& d) {
  String s;
  serializeJson(d, s);
  broadcast(s);
}

static void ack(const Reply& r, const char* of, bool ok, const String& msg = "") {
  if (r.src == SRC_SCRIPT) {  // nobody to reply to: a failure goes to the log, where the Code page shows it
    if (!ok) logw("script: %s refused: %s", of, msg.c_str());
    return;
  }
  JsonDocument d;
  d["t"] = "ack";
  d["of"] = of;
  d["ok"] = ok;
  if (msg.length()) d["msg"] = msg;
  sendDoc(r, d);
}

// ---------------------------------------------------------------- permission
bool motionAllowed(Src s) {
  if (cfg.ctrlSrc == "any") return true;
  if (s == SRC_HTTP) return cfg.ctrlSrc == "web";
  return cfg.ctrlSrc == srcName(s);
}

void noteMotion(Src s) {
  lastMotion = s;
  lastMotionMs = millis();
}

// ---------------------------------------------------------------- documents
static float r2(float v) { return roundf(v * 100) / 100; }
static float r1(float v) { return roundf(v * 10) / 10; }

static void cfgDoc(JsonDocument& d) {
  d["t"] = "cfg";
  cfgToJson(d["cfg"].to<JsonObject>(), false);
}

static void infoDoc(JsonDocument& d, Src src) {
  d["t"] = "info";
  d["fw"] = TINK_FW_VERSION;
  d["board"] = "UGV Controller (Glyph ESP32-S3)";
  d["chip"] = ESP.getChipModel();
  d["rev"] = ESP.getChipRevision();
  d["mac"] = WiFi.macAddress();
  d["flash"] = ESP.getFlashChipSize();
  d["built"] = __DATE__ " " __TIME__;
  d["link"] = srcName(src);
  cfgToJson(d["cfg"].to<JsonObject>(), false);
}

static void buildTel(String& s) {
  JsonDocument d;
  d["t"] = "tel";
  d["up"] = millis();

  motors::Tel mt;
  motors::tel(mt);
  d["arm"] = mt.armed;
  d["es"] = mt.estop;
  if (mt.estop) d["why"] = motors::estopReason();
  d["fs"] = mt.failsafe;
  d["src"] = (lastMotion != SRC_NONE && millis() - lastMotionMs < 2000) ? srcName(lastMotion) : "";
  d["lock"] = cfg.ctrlSrc;

  JsonObject m = d["m"].to<JsonObject>();
  JsonArray mtA = m["t"].to<JsonArray>(), mdA = m["d"].to<JsonArray>(), maA = m["a"].to<JsonArray>(),
            mvA = m["v"].to<JsonArray>(), msA = m["s"].to<JsonArray>();
  for (int i = 0; i < 4; i++) {
    mtA.add(r2(mt.target[i]));
    mdA.add(r2(mt.duty[i]));
    maA.add(r2(mt.amps[i]));
    mvA.add(roundf(mt.isV[i] * 1000) / 1000);
    msA.add(mt.st[i]);
  }

  sensors::Imu imu;
  sensors::Power pw;
  sensors::get(imu, pw);
  JsonObject im = d["imu"].to<JsonObject>();
  im["ok"] = imu.ok;
  if (imu.ok) {
    JsonArray q = im["q"].to<JsonArray>();
    for (int i = 0; i < 4; i++) q.add(roundf(imu.q[i] * 10000) / 10000);
    JsonArray e = im["e"].to<JsonArray>(), g = im["g"].to<JsonArray>(), a = im["a"].to<JsonArray>(),
              l = im["l"].to<JsonArray>(), mg = im["m"].to<JsonArray>();
    for (int i = 0; i < 3; i++) {
      e.add(r1(imu.e[i]));
      g.add(r1(imu.g[i]));
      a.add(r2(imu.a[i]));
      l.add(r2(imu.l[i]));
      mg.add(r1(imu.m[i]));
    }
    JsonArray c = im["cal"].to<JsonArray>();
    for (int i = 0; i < 4; i++) c.add(imu.cal[i]);
    im["tc"] = imu.temp;
    im["hz"] = imu.hz;
    im["addr"] = imu.addr;
  }
  im["cs"] = imu.calStored;

  JsonObject p = d["pw"].to<JsonObject>();
  p["ok"] = pw.ok;
  if (pw.ok) {
    p["v"] = r2(pw.v);
    p["a"] = r2(pw.a);
    p["w"] = r1(pw.w);
    p["wh"] = r2(pw.wh);
    p["ah"] = roundf(pw.ah * 1000) / 1000;
    float span = cfg.battMax - cfg.battMin;
    float pct = span > 0.1f ? (pw.v - cfg.battMin) / span * 100 : 0;
    p["pct"] = (int)constrain(pct, 0.0f, 100.0f);
  }

  net::status(d["net"].to<JsonObject>());

  JsonObject pt = d["port"].to<JsonObject>();
  pt["mode"] = portModeName(port::mode());
  pt["st"] = port::stateText();
  pt["rx"] = port::rxCount();
  pt["tx"] = port::txCount();
  pt["err"] = port::errCount();
  d["io"] = port::ioRead();

  JsonObject sy = d["sys"].to<JsonObject>();
  sy["heap"] = ESP.getFreeHeap();
  sy["hz"] = loopHz;
  sy["gap"] = loopGapOut;  // ms
  motors::Timing ct = motors::timing();
  JsonObject ctl = sy["ctl"].to<JsonObject>();  // motor control task
  ctl["hz"] = ct.hz;
  ctl["max"] = ct.maxUs;
  ctl["gap"] = ct.gapUs;
  sy["ct"] = r1(temperatureRead());
  sy["ws"] = web::clientCount();

  script::telemetry(d["scr"].to<JsonObject>());

  if (hostFresh()) {  // only while the computer is talking: a stale "recording" would mislead
    d["host"] = hostDoc.as<JsonObjectConst>();
    d["host"]["age"] = millis() - hostMs;
  }

  s = "";
  serializeJson(d, s);
}

String lastTelemetry() {
  String s;
  xSemaphoreTake(telLock, portMAX_DELAY);
  s = telCache;
  xSemaphoreGive(telLock);
  return s;
}

// ---------------------------------------------------------------- commands
static void runCli(const char* line, const Reply& r);

static Link* linkFor(const Reply& r) {
  switch (r.src) {
    case SRC_USB: return &usbL;
    case SRC_UART: return &uartL;
    case SRC_WEB: {
      auto it = wsL.find(r.client);
      return it == wsL.end() ? nullptr : &it->second;
    }
    default: return nullptr;
  }
}

static bool parseHex(const char* s, uint8_t* out, uint8_t& n) {
  n = 0;
  while (*s && n < 8) {
    while (*s == ' ' || *s == ':' || *s == ',') s++;
    if (!isxdigit((unsigned char)s[0]) || !isxdigit((unsigned char)s[1])) return *s == 0;
    char b[3] = {s[0], s[1], 0};
    out[n++] = strtoul(b, nullptr, 16);
    s += 2;
  }
  return true;
}

// Passes a command on to the computer on USB / UART as host_cmd (k: the command, v, from, and x / y if given).
static void toHost(const Reply& r, const char* k, JsonObjectConst c) {
  if (!hostFresh()) {
    ack(r, k, false, "No Jetson on USB / UART: is teleop_web.py running?");
    return;
  }
  JsonDocument d;
  d["t"] = "host_cmd";
  d["k"] = k;
  d["v"] = c["v"] | "toggle";
  d["from"] = srcName(r.src);
  if (c["x"].is<float>()) d["x"] = c["x"].as<float>();
  if (c["y"].is<float>()) d["y"] = c["y"].as<float>();
  String s;
  serializeJson(d, s);
  if (hostSrc == SRC_UART) uartWrite(s);
  else usbWrite(s);
  ack(r, k, true);
}

static bool motionGate(const Reply& r, const char* of) {
  if (motionAllowed(r.src)) {
    noteMotion(r.src);
    return true;
  }
  static uint32_t lastNack = 0;  // a locked-out sender streams at 20 Hz: answer about once a second
  if (millis() - lastNack > 1000) {
    lastNack = millis();
    ack(r, of, false, String("Driving is locked to ") + cfg.ctrlSrc + " (see Ports)");
  }
  return false;
}

static void handle(JsonObjectConst c, const Reply& r) {
  const char* t = c["t"] | "";
  Link* L = r.capture ? nullptr : linkFor(r);

  if (!strcmp(t, "hello")) {
    if (L) {
      L->hz = constrain((int)(c["stream"] | 20), 0, 50);
      uint32_t last = logLastSeq();
      L->logSeq = last > 30 ? last - 30 : 0;  // a little history for the console
      L->canSeq = 0;
    }
    JsonDocument d;
    infoDoc(d, r.src);
    sendDoc(r, d);
    JsonDocument u;
    script::uiDoc(u);
    sendDoc(r, u);
  } else if (!strcmp(t, "stream")) {
    if (L) L->hz = constrain((int)(c["hz"] | 20), 0, 50);
    ack(r, t, L != nullptr);
  } else if (!strcmp(t, "ping")) {
    JsonDocument d;
    d["t"] = "pong";
    d["id"] = c["id"];
    sendDoc(r, d);
  } else if (!strcmp(t, "arm")) {
    if (motionGate(r, t)) ack(r, t, motors::arm());
  } else if (!strcmp(t, "disarm")) {
    motors::disarm();
    ack(r, t, true);
  } else if (!strcmp(t, "stop")) {
    motors::stop();
  } else if (!strcmp(t, "estop")) {
    motors::estop(String("Stop pressed (") + srcName(r.src) + ")");
    ack(r, t, true);
  } else if (!strcmp(t, "drive")) {
    if (motionGate(r, t)) motors::setDrive(c["y"] | 0.0f, c["x"] | 0.0f);
  } else if (!strcmp(t, "tank")) {
    if (motionGate(r, t)) motors::setTank(c["l"] | 0.0f, c["r"] | 0.0f);
  } else if (!strcmp(t, "motors")) {
    if (motionGate(r, t)) {
      float d[4];
      for (int i = 0; i < 4; i++) d[i] = c["d"][i] | 0.0f;
      motors::setRaw(d);
    }
  } else if (!strcmp(t, "probe")) {
    String why;
    if (!motionGate(r, t)) return;
    if (!motors::probeStart(c["m"] | -1, why)) ack(r, t, false, why);
  } else if (!strcmp(t, "cfg")) {
    if (c["set"].is<JsonObjectConst>()) {
      uint32_t ch = cfgPatch(c["set"].as<JsonObjectConst>());
      if (ch) {
        cfgSave();
        pendingApply |= ch;
      }
      JsonDocument d;
      cfgDoc(d);
      broadcastDoc(d);  // every open interface shows the new settings
      if (r.capture || (r.src != SRC_WEB && !(L && L->json))) sendDoc(r, d);
    } else {
      JsonDocument d;
      cfgDoc(d);
      sendDoc(r, d);
    }
  } else if (!strcmp(t, "wifi_scan")) {
    net::scanStart();
    ack(r, t, true, "Scanning");
  } else if (!strcmp(t, "wifi_connect")) {
    const char* ssid = c["ssid"] | "";
    if (!*ssid) return ack(r, t, false, "Network name is empty");
    net::connectTo(ssid, c["pass"] | "");
    ack(r, t, true, String("Joining ") + ssid);
  } else if (!strcmp(t, "wifi_forget")) {
    net::forget(c["ssid"] | "");
    JsonDocument d;
    cfgDoc(d);
    broadcastDoc(d);
  } else if (!strcmp(t, "ap")) {
    net::startAp("requested");
    ack(r, t, true, String("Hosting ") + cfg.apSsid);
  } else if (!strcmp(t, "i2c_scan")) {
    sensors::requestScan();
    i2cScanWanted = true;
  } else if (!strcmp(t, "can_send")) {
    uint8_t b[8], n = 0;
    if (c["data"].is<const char*>()) parseHex(c["data"], b, n);
    else
      for (JsonVariantConst v : c["data"].as<JsonArrayConst>())
        if (n < 8) b[n++] = v.as<int>();
    String why;
    bool ok = port::canSend(c["id"] | 0, c["ext"] | false, b, n, why);
    ack(r, t, ok, why);
  } else if (!strcmp(t, "io")) {
    bool ok = port::ioWrite(c["v"] | 0);
    ack(r, t, ok, ok ? "" : "GPIO35 is not set as an output");
  } else if (!strcmp(t, "imu")) {
    const char* op = c["op"] | "";
    if (!strcmp(op, "save")) sensors::requestCalSave();
    else if (!strcmp(op, "clear")) sensors::requestCalClear();
    else if (!strcmp(op, "reset")) sensors::requestImuReset();
    ack(r, t, true, op);
  } else if (!strcmp(t, "reboot")) {
    ack(r, t, true, "Restarting");
    motors::disarm();
    restartAt = millis() + 400;
  } else if (!strcmp(t, "factory")) {
    motors::disarm();
    cfgReset();
    sensors::requestCalClear();
    ack(r, t, true, "Settings erased, restarting");
    restartAt = millis() + 600;
  } else if (!strcmp(t, "script")) {
    script::Which w;
    if (!script::which(c["w"] | "", w)) return ack(r, t, false, "w must be \"lights\" or \"sensors\"");
    const char* op = c["op"] | "";
    if (!strcmp(op, "put")) {
      String msg;
      bool last = c["last"] | false;
      bool ok = script::put(w, c["part"] | 0, last, c["src"] | "", msg);
      if (!ok || last) ack(r, t, ok, msg);
    } else if (!strcmp(op, "get")) {
      String src;
      script::load(w, src);
      // in pieces, so a USB link with a small buffer on the other side keeps up
      const size_t PIECE = 1024;
      size_t parts = src.length() ? (src.length() + PIECE - 1) / PIECE : 1;
      for (size_t i = 0; i < parts; i++) {
        JsonDocument d;
        d["t"] = "script_src";
        d["w"] = script::whichName(w);
        d["part"] = i;
        d["last"] = i == parts - 1;
        d["src"] = src.substring(i * PIECE, (i + 1) * PIECE);
        sendDoc(r, d);
      }
    } else if (!strcmp(op, "run")) {
      script::run(w);
      ack(r, t, true, String("Starting the ") + script::whichName(w) + " script");
    } else if (!strcmp(op, "stop")) {
      script::stop(w);
      ack(r, t, true, String("Stopped the ") + script::whichName(w) + " script");
    } else ack(r, t, false, "op must be put, get, run or stop");
  } else if (!strcmp(t, "ui")) {
    String why;
    bool ok = script::setUi(c["id"] | "", c["v"], why);
    if (!ok) ack(r, t, false, why);
  } else if (!strcmp(t, "script_ui")) {
    JsonDocument d;
    script::uiDoc(d);
    sendDoc(r, d);
  } else if (!strcmp(t, "host")) {
    // status from the computer on USB / UART: no reply, it repeats twice a second
    if (r.src == SRC_USB || r.src == SRC_UART) {
      hostDoc.clear();
      for (JsonPairConst kv : c)
        if (strcmp(kv.key().c_str(), "t")) hostDoc[kv.key()] = kv.value();
      hostMs = millis();
      hostSrc = r.src;
      HostSnap h = {true, hostDoc["rec"] | false, "", hostDoc["nav"]["d"] | NAN};
      strlcpy(h.nav, hostDoc["nav"]["st"] | "", sizeof(h.nav));
      portENTER_CRITICAL(&hostMux);
      hostSnapV = h;
      portEXIT_CRITICAL(&hostMux);
    }
  } else if (!strcmp(t, "rec")) {
    // start / stop the computer's recording, e.g. from the web page
    const char* v = c["v"] | "toggle";
    if (strcmp(v, "toggle") && strcmp(v, "start") && strcmp(v, "stop")) {
      ack(r, t, false, "v must be toggle, start or stop");
    } else {
      toHost(r, t, c);
    }
  } else if (!strcmp(t, "nav")) {
    // the computer's navigation: on / off, back to where it started, cancel the goal, or go to a point
    // x metres ahead and y to the left of where the rover is now
    const char* v = c["v"] | "toggle";
    static const char* OPS[] = {"toggle", "start", "stop", "home", "clear", "goto"};
    bool known = false;
    for (const char* op : OPS) known |= !strcmp(v, op);
    if (!known) {
      ack(r, t, false, "v must be toggle, start, stop, home, clear or goto");
    } else if (!strcmp(v, "goto") && !(c["x"].is<float>() || c["y"].is<float>())) {
      ack(r, t, false, "goto needs x (metres ahead) and/or y (metres left)");
    } else {
      toHost(r, t, c);
    }
  } else if (!strcmp(t, "cli")) {
    String out;
    Reply cap{r.src, r.client, &out};
    runCli(c["line"] | "", cap);
    JsonDocument d;
    d["t"] = "cli";
    d["out"] = out;
    sendDoc(r, d);
#ifdef TINK_PROXIMESH_MESH
  } else if (!strcmp(t, "mesh")) {
    JsonDocument d;
    if (mesh::handle(c, d)) sendDoc(r, d);
#endif
  } else {
    ack(r, t, false, String("Unknown command: ") + t);
  }
}

// ---------------------------------------------------------------- text CLI
static const char* HELP =
    "Tink CLI. Commands:\n"
    "  status                     what the rover is doing\n"
    "  arm | disarm | stop | estop\n"
    "  drive <throttle> <turn>    -1..1 each, arcade mix\n"
    "  tank <left> <right>        -1..1 each\n"
    "  motor <1-4> <duty>         one motor, -1..1\n"
    "  probe <1-4>                pulse a motor and check it draws current\n"
    "  port [off|uart|can|i2c] [baud|kbit/s|addr]\n"
    "                             expansion port J6 (GPIO17/18)\n"
    "  source [any|web|usb|uart|can|i2c]   who may drive\n"
    "  io [in|out|off|0|1]        spare GPIO35\n"
    "  wifi                       network status\n"
    "  wifi scan | wifi join <ssid> [password] | wifi forget <ssid> | wifi hotspot\n"
    "  i2c scan | can send <id-hex> <data-hex>\n"
    "  imu save | imu clear | imu reset\n"
    "  script [lights|sensors] [run|stop]   code blocks (edit them on the web page)\n"
    "  get                        all settings as JSON\n"
    "  set <json>                 e.g. set {\"mot\":{\"freq\":15000}}\n"
    "  stream <hz>                JSON telemetry on this link (0 = off)\n"
    "  reboot | factory\n"
    "Lines starting with { are JSON commands (see README).";

static int tokenize(char* s, char** tok, int max) {
  int n = 0;
  while (*s && n < max) {
    while (*s == ' ' || *s == '\t') s++;
    if (!*s) break;
    if (*s == '"') {
      tok[n++] = ++s;
      while (*s && *s != '"') s++;
    } else {
      tok[n++] = s;
      while (*s && *s != ' ' && *s != '\t') s++;
    }
    if (*s) *s++ = 0;
  }
  return n;
}

static void cmd(const Reply& r, JsonDocument& d) { handle(d.as<JsonObjectConst>(), r); }

static void textStatus(const Reply& r) {
  motors::Tel mt;
  motors::tel(mt);
  sensors::Imu imu;
  sensors::Power pw;
  sensors::get(imu, pw);
  static const char* ST[] = {"off", "idle", "running", "no load", "FAULT", "probing"};
  char b[160];
  String o;
  snprintf(b, sizeof b, "Motors: %s%s%s\n", mt.estop ? "EMERGENCY STOP " : "", mt.armed ? "armed" : "disarmed",
           mt.failsafe ? " (failsafe: no commands)" : "");
  o += b;
  if (mt.estop) o += "  reason: " + motors::estopReason() + "\n";
  for (int i = 0; i < 4; i++) {
    snprintf(b, sizeof b, "  M%d duty %+5.2f  %5.2f A  %s\n", i + 1, mt.duty[i], mt.amps[i], ST[mt.st[i]]);
    o += b;
  }
  if (pw.ok) snprintf(b, sizeof b, "Battery: %.2f V  %.2f A  %.1f W\n", pw.v, pw.a, pw.w);
  else snprintf(b, sizeof b, "Battery: INA226 not found\n");
  o += b;
  if (imu.ok)
    snprintf(b, sizeof b, "IMU: heading %.1f  roll %.1f  pitch %.1f  cal %d/%d/%d/%d\n", imu.e[0], imu.e[1], imu.e[2],
             imu.cal[0], imu.cal[1], imu.cal[2], imu.cal[3]);
  else snprintf(b, sizeof b, "IMU: BNO055 not found\n");
  o += b;
  JsonDocument nd;
  net::status(nd.to<JsonObject>());
  snprintf(b, sizeof b, "Wi-Fi: %s %s %s  hotspot: %s\n", nd["state"] | "", nd["ssid"] | "", nd["ip"] | "",
           nd["ap"].is<const char*>() ? (const char*)nd["ap"] : "off");
  o += b;
  snprintf(b, sizeof b, "Port J6: %s  (rx %lu, tx %lu, err %lu)\nDriving allowed from: %s", port::stateText(),
           (unsigned long)port::rxCount(), (unsigned long)port::txCount(), (unsigned long)port::errCount(),
           cfg.ctrlSrc.c_str());
  o += b;
  o += "\n" + script::statusText();
  o.trim();
  send(r, o);
}

static void runCli(const char* lineIn, const Reply& r) {
  char line[256];
  strlcpy(line, lineIn, sizeof line);
  char* tok[8];
  int n = tokenize(line, tok, 8);
  if (!n) return;
  String c0 = tok[0];
  c0.toLowerCase();
  JsonDocument d;

  if (c0 == "help" || c0 == "?") send(r, HELP);
  else if (c0 == "status") textStatus(r);
  else if (c0 == "arm" || c0 == "disarm" || c0 == "stop" || c0 == "estop" || c0 == "reboot" || c0 == "factory") {
    d["t"] = c0;
    cmd(r, d);
    if (c0 == "stop") send(r, "ok");
  } else if (c0 == "drive" && n >= 3) {
    d["t"] = "drive";
    d["y"] = atof(tok[1]);
    d["x"] = atof(tok[2]);
    cmd(r, d);
    send(r, "ok (repeat within the failsafe timeout to keep moving)");
  } else if (c0 == "tank" && n >= 3) {
    d["t"] = "tank";
    d["l"] = atof(tok[1]);
    d["r"] = atof(tok[2]);
    cmd(r, d);
    send(r, "ok");
  } else if (c0 == "motor" && n >= 3) {
    int m = atoi(tok[1]) - 1;
    if (m < 0 || m > 3) return send(r, "motor number must be 1-4");
    motors::Tel mt;
    motors::tel(mt);
    d["t"] = "motors";
    JsonArray a = d["d"].to<JsonArray>();
    for (int i = 0; i < 4; i++) a.add(i == m ? atof(tok[2]) : mt.target[i]);
    cmd(r, d);
    send(r, "ok");
  } else if (c0 == "probe" && n >= 2) {
    d["t"] = "probe";
    d["m"] = atoi(tok[1]) - 1;
    cmd(r, d);
  } else if (c0 == "port") {
    if (n == 1) return send(r, String("port: ") + port::stateText());
    JsonObject p = d["set"]["port"].to<JsonObject>();
    String m = tok[1];
    m.toLowerCase();
    PortMode pm;
    if (!portModeFromName(m.c_str(), pm)) return send(r, "port mode must be off, uart, can or i2c");
    p["mode"] = m;
    if (n >= 3) {
      if (pm == PortMode::Uart) p["baud"] = atol(tok[2]);
      if (pm == PortMode::Can) p["can_kbps"] = atoi(tok[2]);
      if (pm == PortMode::I2c) p["i2c_addr"] = strtol(tok[2], nullptr, 0);
    }
    d["t"] = "cfg";
    String sink;
    Reply quiet{r.src, r.client, &sink};
    cmd(quiet, d);
    send(r, String("port -> ") + m + " (applied after this line)");
  } else if (c0 == "source") {
    if (n == 1) return send(r, String("driving allowed from: ") + cfg.ctrlSrc);
    d["t"] = "cfg";
    d["set"]["ctrl"]["src"] = tok[1];
    String sink;
    Reply quiet{r.src, r.client, &sink};
    cmd(quiet, d);
    send(r, String("driving allowed from: ") + cfg.ctrlSrc);
  } else if (c0 == "io") {
    if (n == 1) return send(r, String("GPIO35: ") + ioModeName(cfg.io35) + " = " + port::ioRead());
    String a = tok[1];
    if (a == "0" || a == "1") {
      d["t"] = "io";
      d["v"] = a == "1";
      cmd(r, d);
    } else {
      d["t"] = "cfg";
      d["set"]["io35"] = a;
      String sink;
      Reply quiet{r.src, r.client, &sink};
      cmd(quiet, d);
      send(r, String("GPIO35 -> ") + ioModeName(cfg.io35));
    }
  } else if (c0 == "wifi") {
    String a = n >= 2 ? tok[1] : "";
    if (a == "scan") {
      d["t"] = "wifi_scan";
      cmd(r, d);
    } else if ((a == "join" || a == "connect") && n >= 3) {
      d["t"] = "wifi_connect";
      d["ssid"] = tok[2];
      d["pass"] = n >= 4 ? tok[3] : "";
      cmd(r, d);
    } else if (a == "forget" && n >= 3) {
      d["t"] = "wifi_forget";
      d["ssid"] = tok[2];
      cmd(r, d);
      send(r, "ok");
    } else if (a == "hotspot" || a == "ap") {
      d["t"] = "ap";
      cmd(r, d);
    } else {
      JsonDocument s;
      net::status(s.to<JsonObject>());
      String o;
      serializeJson(s, o);
      send(r, o);
    }
  } else if (c0 == "i2c" && n >= 2) {
    d["t"] = "i2c_scan";
    cmd(r, d);
    send(r, "scanning...");
  } else if (c0 == "can" && n >= 4 && !strcmp(tok[1], "send")) {
    d["t"] = "can_send";
    d["id"] = strtoul(tok[2], nullptr, 16);
    d["data"] = tok[3];
    d["ext"] = strtoul(tok[2], nullptr, 16) > 0x7FF;
    cmd(r, d);
  } else if (c0 == "script") {
    script::Which w;
    if (n >= 3 && script::which(tok[1], w) && (!strcmp(tok[2], "run") || !strcmp(tok[2], "stop"))) {
      d["t"] = "script";
      d["w"] = tok[1];
      d["op"] = tok[2];
      cmd(r, d);
    } else send(r, script::statusText());
  } else if (c0 == "imu" && n >= 2) {
    d["t"] = "imu";
    d["op"] = tok[1];
    cmd(r, d);
  } else if (c0 == "get") {
    d["t"] = "cfg";
    cmd(r, d);
  } else if (c0 == "set" && n >= 2) {
    const char* json = strchr(lineIn, '{');
    JsonDocument p;
    if (!json || deserializeJson(p, json)) return send(r, "set needs a JSON object, e.g. set {\"ctrl\":{\"max\":0.5}}");
    d["t"] = "cfg";
    d["set"] = p;
    cmd(r, d);
  } else if (c0 == "stream" && n >= 2) {
    Link* L = linkFor(r);
    if (L) {
      L->hz = constrain(atoi(tok[1]), 0, 50);
      L->json = L->hz > 0;
    }
    send(r, "ok");
  } else send(r, "unknown command, type help");
}

// ---------------------------------------------------------------- input
static void handleText(Src src, uint32_t client, const char* text) {
  Reply r{src, client, nullptr};
  while (*text == ' ') text++;
  if (*text == '{') {
    JsonDocument d;
    DeserializationError e = deserializeJson(d, text);
    Link* L = linkFor(r);
    if (L) L->json = true;  // this link speaks JSON from now on
    if (e || !d.is<JsonObject>()) return ack(r, "parse", false, String("Bad JSON: ") + e.c_str());
    handle(d.as<JsonObjectConst>(), r);
  } else {
    Link* L = linkFor(r);
    if (L && src != SRC_WEB) L->json = false;
    runCli(text, r);
  }
}

void lineIn(Src src, const char* line) { handleText(src, 0, line); }

void enqueue(Src src, uint32_t client, const char* data, size_t len) {
  Msg m{MK_DATA, src, client, (char*)malloc(len + 1)};
  if (!m.data) return;
  memcpy(m.data, data, len);
  m.data[len] = 0;
  if (xQueueSend(queue, &m, 0) != pdTRUE) free(m.data);
}

void wsEvent(uint32_t client, bool connected) {
  Msg m{connected ? MK_CONNECT : MK_DISCONNECT, SRC_WEB, client, nullptr};
  xQueueSend(queue, &m, pdMS_TO_TICKS(10));
}

// ---------------------------------------------------------------- loop
static char usbBuf[512];
static size_t usbLen = 0;

static void usbLoop() {
  int n = 0;
  while (Serial.available() && n++ < 256) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      usbBuf[usbLen] = 0;
      if (usbLen) handleText(SRC_USB, 0, usbBuf);
      usbLen = 0;
    } else if (usbLen < sizeof usbBuf - 1) usbBuf[usbLen++] = c;
    else usbLen = 0;
  }
}

static void streamLink(Link& L, Src src, uint32_t id, uint32_t now, const String& tel) {
  // logs
  LogEntry le[8];
  int n = logSince(L.logSeq, le, 8);
  for (int i = 0; i < n; i++) {
    L.logSeq = le[i].seq;
    if (L.json) {
      JsonDocument d;
      d["t"] = "log";
      d["l"] = String(le[i].lvl);
      d["ms"] = le[i].ms;
      d["msg"] = le[i].msg;
      String s;
      serializeJson(d, s);
      send(Reply{src, id, nullptr}, s);
    } else if (src != SRC_WEB) {
      send(Reply{src, id, nullptr}, String("[") + le[i].lvl + "] " + le[i].msg);
    }
  }
  if (!L.json || !L.hz) return;
  // CAN monitor
  port::CanFrame f[8];
  int k = port::canSince(L.canSeq, f, 8);
  if (k) {
    JsonDocument d;
    d["t"] = "can";
    JsonArray a = d["f"].to<JsonArray>();
    for (int i = 0; i < k; i++) {
      L.canSeq = f[i].seq;
      JsonObject o = a.add<JsonObject>();
      o["id"] = f[i].id;
      o["x"] = f[i].ext;
      o["tx"] = f[i].tx;
      char hx[25] = "";
      for (int j = 0; j < f[i].len; j++) snprintf(hx + j * 3, 4, "%02X ", f[i].d[j]);
      o["d"] = hx;
    }
    String s;
    serializeJson(d, s);
    send(Reply{src, id, nullptr}, s);
  }
  // telemetry
  if ((int32_t)(now - L.next) >= 0) {
    L.next = now + 1000 / L.hz;
    send(Reply{src, id, nullptr}, tel);
  }
}

void begin() {
  queue = xQueueCreate(32, sizeof(Msg));
  telLock = xSemaphoreCreateMutex();
  usbL.logSeq = 0;
}

void loop() {
  uint32_t now = millis();

  loopCount++;
  if (loopLast && now - loopLast > loopGap) loopGap = now - loopLast;
  loopLast = now;
  if (now - loopT0 >= 1000) {
    loopHz = loopCount;
    loopGapOut = loopGap;
    loopCount = loopGap = 0;
    loopT0 = now;
  }

  Msg m;
  int budget = 16;
  while (budget-- && xQueueReceive(queue, &m, 0) == pdTRUE) {
    if (m.kind == MK_CONNECT) {
      Link L;
      uint32_t last = logLastSeq();
      L.logSeq = last > 30 ? last - 30 : 0;
      wsL[m.client] = L;
    } else if (m.kind == MK_DISCONNECT) {
      wsL.erase(m.client);
    } else {
      handleText(m.src, m.client, m.data);
      free(m.data);
    }
  }

  usbLoop();

  // async results
  {
    std::vector<uint8_t> found;
    if (sensors::scanTake(found) && i2cScanWanted) {
      i2cScanWanted = false;
      JsonDocument d;
      d["t"] = "i2c_scan";
      JsonArray a = d["found"].to<JsonArray>();
      for (auto x : found) a.add(x);
      broadcastDoc(d);
      String txt = "I2C devices:";
      for (auto x : found) txt += String(" 0x") + String(x, HEX);
      if (!usbL.json) usbWrite(txt);
      if (!uartL.json) uartWrite(txt);
    }
    JsonDocument sd;
    if (net::scanTake(sd)) {
      broadcastDoc(sd);
      String txt = "Networks:";
      for (JsonObject o : sd["nets"].as<JsonArray>())
        txt += String("\n  ") + (const char*)o["ssid"] + "  " + (int)o["rssi"] + " dBm";
      if (!usbL.json) usbWrite(txt);
      if (!uartL.json) uartWrite(txt);
    }
    int pm;
    bool ok;
    float amps;
    if (motors::probeTake(pm, ok, amps)) {
      JsonDocument d;
      d["t"] = "probe";
      d["m"] = pm;
      d["ok"] = ok;
      d["amps"] = r2(amps);
      broadcastDoc(d);
    }
  }

  // the scripts declared other controls or sensors: tell every page
  static uint32_t uiVer = 0;
  uint32_t v = script::uiVersion();
  if (v != uiVer) {
    uiVer = v;
    JsonDocument d;
    script::uiDoc(d);
    broadcastDoc(d);
  }

  // telemetry: build once if any link is due
  static uint32_t lastBuild = 0;
  bool due = false;
  auto isDue = [&](Link& L) { return L.json && L.hz && (int32_t)(now - L.next) >= 0; };
  for (auto& kv : wsL) due |= isDue(kv.second);
  due |= isDue(usbL) || (port::uartReady() && isDue(uartL));
  static String tel;
  if (due && now - lastBuild >= 15) {
    lastBuild = now;
    buildTel(tel);
    xSemaphoreTake(telLock, portMAX_DELAY);
    telCache = tel;
    xSemaphoreGive(telLock);
  } else if (!due && now - lastBuild >= 500) {  // keep /api/state fresh even with nobody streaming
    lastBuild = now;
    buildTel(tel);
    xSemaphoreTake(telLock, portMAX_DELAY);
    telCache = tel;
    xSemaphoreGive(telLock);
  }
  for (auto& kv : wsL) streamLink(kv.second, SRC_WEB, kv.first, now, tel);
  if (Serial) streamLink(usbL, SRC_USB, 0, now, tel);
  if (port::uartReady()) streamLink(uartL, SRC_UART, 0, now, tel);

  // settings that change hardware are applied after replies went out (the reply may travel on that hardware)
  if (pendingApply) {
    uint32_t ch = pendingApply;
    pendingApply = 0;
    if (ch & CH_MOTOR) motors::applyConfig();
    if (ch & (CH_PORT | CH_IO)) port::applyConfig();
    if (ch & (CH_IMU | CH_PWR)) sensors::applyConfig();
    if (ch & CH_LED) leds::applyConfig();
    if (ch & (CH_NAME | CH_WIFI)) net::applyConfig(ch);
    if (ch & CH_CTRL) logi("Driving allowed from: %s", cfg.ctrlSrc.c_str());
  }

  if (restartAt && (int32_t)(now - restartAt) >= 0) ESP.restart();
}

}  // namespace comms
