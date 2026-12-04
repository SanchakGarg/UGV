#include "net.h"

#include <DNSServer.h>
#include <ESPmDNS.h>
#include <WiFi.h>

#include <vector>

#include "config.h"
#include "log.h"

namespace net {

enum State : uint8_t { S_IDLE, S_SCAN, S_CONNECTING, S_ONLINE, S_AP };
static const char* STATE_NAMES[] = {"idle", "scanning", "connecting", "online", "hotspot"};

static State st = S_IDLE;
static bool apOn = false;
static DNSServer dns;
static std::vector<WifiNet> candidates;
static String tryingSsid;
static uint32_t t0 = 0, lostAt = 0, onlineAt = 0, nextApRetry = 0, apHoldUntil = 0;
static bool userAttempt = false;  // the current attempt came from "Connect" in the web UI
static bool uiScanWanted = false, uiScanReady = false, scanForConnect = false;
static JsonDocument uiScan;
static String lastFail;

static void mdnsStart() {
  MDNS.end();
  if (MDNS.begin(cfg.name.c_str())) {
    MDNS.addService("http", "tcp", 80);
    MDNS.addServiceTxt("http", "tcp", "board", "tink-ugv");
    MDNS.enableArduino(3232, false);  // lets espota and the Arduino IDE find the board for OTA
  }
}

static void apUp(const char* why) {
  if (!apOn) {
    WiFi.mode(st == S_ONLINE ? WIFI_AP_STA : WIFI_AP);
    WiFi.softAP(cfg.apSsid.c_str(), cfg.apPass.length() ? cfg.apPass.c_str() : nullptr);
    delay(100);
    dns.setErrorReplyCode(DNSReplyCode::NoError);
    dns.start(53, "*", WiFi.softAPIP());
    apOn = true;
    mdnsStart();
    logi("Hosting network \"%s\" (%s) at %s", cfg.apSsid.c_str(), why, WiFi.softAPIP().toString().c_str());
  }
}

static void apDown() {
  if (!apOn) return;
  dns.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  apOn = false;
  logi("Stopped hosting \"%s\"", cfg.apSsid.c_str());
}

// stop any station attempt (it would hop channels and break the hotspot), then host
static void apOnly() {
  WiFi.disconnect(false, false);
  if (apOn) WiFi.mode(WIFI_AP);
}

static void enterAp(const char* why) {
  apOnly();
  st = S_AP;
  apUp(why);
  nextApRetry = millis() + 60000;
}

static void beginScan(bool forConnect) {
  scanForConnect = forConnect || scanForConnect;
  if (forConnect) st = S_SCAN;
  if (WiFi.scanComplete() == WIFI_SCAN_RUNNING) return;  // the running scan will serve both
  WiFi.scanNetworks(true, false);
}

static void tryNext() {
  if (candidates.empty()) {
    if (userAttempt) {
      userAttempt = false;
      logw("Could not join \"%s\"%s", tryingSsid.c_str(), lastFail.c_str());
      if (!apOn) {  // go back to the saved networks, then the hotspot
        beginScan(true);
        return;
      }
    }
    if (apOn) {
      apOnly();
      st = S_AP;
      nextApRetry = millis() + 60000;
    } else enterAp("no saved network reachable");
    return;
  }
  WifiNet n = candidates.front();
  candidates.erase(candidates.begin());
  tryingSsid = n.ssid;
  WiFi.disconnect(false, false);
  if (!apOn) WiFi.mode(WIFI_STA);
  WiFi.setHostname(cfg.name.c_str());
  WiFi.begin(n.ssid.c_str(), n.pass.length() ? n.pass.c_str() : nullptr);
  st = S_CONNECTING;
  t0 = millis();
  logi("Joining \"%s\"...", n.ssid.c_str());
}

static void onScanDone(int n) {
  // Results for the web UI
  uiScan.clear();
  uiScan["t"] = "wifi_scan";
  JsonArray arr = uiScan["nets"].to<JsonArray>();
  std::vector<String> seen;
  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    if (!s.length()) continue;
    bool dup = false;
    for (auto& x : seen) dup |= (x == s);  // keep the strongest entry per name (list is sorted by RSSI)
    if (dup) continue;
    seen.push_back(s);
    JsonObject o = arr.add<JsonObject>();
    o["ssid"] = s;
    o["rssi"] = WiFi.RSSI(i);
    o["ch"] = WiFi.channel(i);
    o["lock"] = WiFi.encryptionType(i) != WIFI_AUTH_OPEN;
    bool saved = false;
    for (auto& k : cfg.nets) saved |= (k.ssid == s);
    o["saved"] = saved;
  }
  if (uiScanWanted) {
    uiScanWanted = false;
    uiScanReady = true;
  }

  if (scanForConnect) {
    scanForConnect = false;
    candidates.clear();
    for (int i = 0; i < n; i++)  // sorted by RSSI: strongest saved network first
      for (auto& k : cfg.nets)
        if (k.ssid == WiFi.SSID(i)) {
          bool dup = false;
          for (auto& c : candidates) dup |= (c.ssid == k.ssid);
          if (!dup) candidates.push_back(k);
        }
    if (candidates.empty() && !cfg.nets.empty() && !apOn) candidates.push_back(cfg.nets.front());  // maybe hidden
    tryNext();
  }
  WiFi.scanDelete();
}

void begin() {
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(cfg.name.c_str());
  WiFi.setSleep(false);  // lower latency for driving
  mdnsStart();
  if (cfg.nets.empty()) enterAp("no saved network");
  else beginScan(true);
}

void loop() {
  uint32_t now = millis();
  if (apOn) dns.processNextRequest();

  int sc = WiFi.scanComplete();
  if (sc >= 0) onScanDone(sc);
  else if (sc == WIFI_SCAN_FAILED && (st == S_SCAN)) {
    WiFi.scanDelete();
    scanForConnect = false;
    candidates = cfg.nets;
    tryNext();
  }

  wl_status_t ws = WiFi.status();
  switch (st) {
    case S_CONNECTING:
      if (ws == WL_CONNECTED) {
        st = S_ONLINE;
        onlineAt = now;
        lostAt = 0;
        userAttempt = false;
        cfgRememberNet(tryingSsid, WiFi.psk());  // most recently joined goes first next boot
        cfgSave();
        logi("Joined \"%s\": http://%s or http://%s.local", tryingSsid.c_str(), WiFi.localIP().toString().c_str(),
             cfg.name.c_str());
        mdnsStart();
      } else if (now - t0 > cfg.staTimeoutS * 1000UL ||
                 (now - t0 > 3000 && (ws == WL_CONNECT_FAILED || ws == WL_NO_SSID_AVAIL))) {
        lastFail = ws == WL_CONNECT_FAILED ? " (wrong password?)" : (ws == WL_NO_SSID_AVAIL ? " (not in range)" : "");
        if (!userAttempt) logw("Could not join \"%s\"%s", tryingSsid.c_str(), lastFail.c_str());
        tryNext();
      }
      break;
    case S_ONLINE:
      if (ws != WL_CONNECTED) {
        if (!lostAt) {
          lostAt = now;
          logw("Lost \"%s\", reconnecting", tryingSsid.c_str());
        } else if (now - lostAt > 15000) {
          lostAt = 0;
          beginScan(true);
        }
      } else {
        if (lostAt) logi("Back on \"%s\"", tryingSsid.c_str());
        lostAt = 0;
        // after joining from hotspot mode, drop the hotspot once nobody uses it
        if (apOn && now - onlineAt > 20000 && (int32_t)(now - apHoldUntil) > 0 && WiFi.softAPgetStationNum() == 0)
          apDown();
      }
      break;
    case S_AP:
      // every minute, if nobody is on the hotspot, look for a saved network again
      if (now >= nextApRetry) {
        nextApRetry = now + 60000;
        if (!cfg.nets.empty() && WiFi.softAPgetStationNum() == 0) {
          WiFi.mode(WIFI_AP_STA);
          beginScan(true);
        }
      }
      break;
    default: break;
  }
}

void applyConfig(uint32_t changed) {
  if (changed & CH_NAME) {
    WiFi.setHostname(cfg.name.c_str());
    mdnsStart();
  }
  if (changed & CH_WIFI) {  // hotspot name or password changed
    if (apOn) {
      apOn = false;
      dns.stop();
      WiFi.softAPdisconnect(false);
      apUp("settings changed");
    }
  }
}

void startAp(const char* why) {
  if (st == S_CONNECTING || st == S_SCAN) {
    WiFi.disconnect(false, false);
    candidates.clear();
    scanForConnect = false;
    enterAp(why);
  } else if (st == S_ONLINE) {
    WiFi.mode(WIFI_AP_STA);
    apUp(why);                          // keep the current network too
    apHoldUntil = millis() + 600000;  // and keep the hotspot up for at least 10 minutes
  } else enterAp(why);
}

void connectTo(const String& ssid, const String& pass) {
  // saved only once it has joined (see S_CONNECTING), so a wrong password is never stored
  userAttempt = true;
  lastFail = "";
  String pw = pass;
  if (!pw.length())  // "Join" on a saved network: use the password we already have
    for (auto& n : cfg.nets)
      if (n.ssid == ssid) pw = n.pass;
  candidates.clear();
  candidates.push_back({ssid, pw});
  if (apOn) WiFi.mode(WIFI_AP_STA);
  tryNext();
}

void forget(const String& ssid) {
  if (cfgForgetNet(ssid)) {
    cfgSave();
    logi("Forgot \"%s\"", ssid.c_str());
  }
}

void scanStart() {
  uiScanWanted = true;
  if (st == S_CONNECTING) return;  // picked up by the scan that follows, or retried by the UI
  if (apOn && WiFi.getMode() == WIFI_AP) WiFi.mode(WIFI_AP_STA);
  beginScan(false);
}

bool scanTake(JsonDocument& out) {
  if (!uiScanReady) return false;
  uiScanReady = false;
  out = uiScan;
  return true;
}

bool apActive() { return apOn; }
bool online() { return st == S_ONLINE && WiFi.status() == WL_CONNECTED; }

String ip() {
  if (online()) return WiFi.localIP().toString();
  if (apOn) return WiFi.softAPIP().toString();
  return "";
}

void status(JsonObject o) {
  o["state"] = STATE_NAMES[st];
  bool on = online();
  if (st == S_CONNECTING || on) o["ssid"] = tryingSsid;
  if (on) {
    o["ip"] = WiFi.localIP().toString();
    o["rssi"] = WiFi.RSSI();
  }
  if (apOn) {
    o["ap"] = cfg.apSsid;
    o["apip"] = WiFi.softAPIP().toString();
    o["cl"] = WiFi.softAPgetStationNum();
  }
  o["host"] = cfg.name + ".local";
}

}  // namespace net
