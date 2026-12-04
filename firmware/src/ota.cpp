#include "ota.h"

#include <ArduinoOTA.h>
#include <ESPAsyncWebServer.h>
#include <Update.h>

#include "config.h"
#include "log.h"
#include "motors.h"

namespace ota {

static volatile bool updating = false;
static volatile uint32_t restartAt = 0;
static String webError;
static int lastPct = -1;

static void startUpdate(const char* via) {
  updating = true;
  lastPct = -1;
  motors::lockOut("A firmware update is running");  // drivers stay off until the new firmware is armed
  logi("Firmware update started (%s): motors disarmed", via);
}

static void failed(const char* why) {
  updating = false;
  motors::lockOut(nullptr);
  logw("Firmware update failed: %s", why);
}

static void progress(size_t done, size_t total) {
  if (!total) return;
  int pct = done * 100 / total;
  if (pct / 10 != lastPct / 10) logi("Firmware update %d%%", pct);
  lastPct = pct;
}

// ---------------------------------------------------------------- HTTP upload (multipart, any field name)
static bool webMine = false;  // this upload started the update (so a second, refused upload can't end it)

static void webFail(const String& why) {
  if (webError.isEmpty()) webError = why;
  if (webMine) {
    if (Update.isRunning()) Update.abort();
    webMine = false;
    failed(webError.c_str());
  }
}

static void onUpload(AsyncWebServerRequest* r, const String&, size_t index, uint8_t* data, size_t len, bool final) {
  if (index == 0) {
    webError = "";
    webMine = false;
    if (updating) {
      webError = "Another update is already running";
      return;
    }
    webMine = true;
    startUpdate("web upload");
    r->onDisconnect([] {  // browser closed or Wi-Fi dropped mid-upload: release the motors again
      if (webMine && !Update.isFinished()) webFail("Upload interrupted");
    });
    if (!Update.begin(UPDATE_SIZE_UNKNOWN, U_FLASH)) return webFail(Update.errorString());
  }
  if (!webMine || !webError.isEmpty()) return;
  if (len && Update.write(data, len) != len) return webFail(Update.errorString());
  if (final) {
    if (!Update.end(true)) return webFail(Update.errorString());
    logi("Firmware update written (%u bytes), restarting", (unsigned)(index + len));
  }
}

static void onUploadDone(AsyncWebServerRequest* r) {
  if (webError.isEmpty() && !(webMine && Update.isFinished())) webFail("No complete firmware file received");
  if (!webError.isEmpty()) {
    String e = webError;
    e.replace("\"", "'");
    r->send(400, "application/json", String("{\"ok\":false,\"error\":\"") + e + "\"}");
    return;
  }
  webMine = false;
  AsyncWebServerResponse* res = r->beginResponse(200, "application/json", "{\"ok\":true}");
  res->addHeader("Connection", "close");
  r->send(res);
  restartAt = millis() + 800;  // let the reply leave first
}

// ---------------------------------------------------------------- espota (PlatformIO / Arduino IDE)
static void arduinoOtaBegin() {
  ArduinoOTA.setHostname(cfg.name.c_str());
  ArduinoOTA.setMdnsEnabled(false);  // net.cpp owns mDNS and advertises the "arduino" service itself
  ArduinoOTA.setRebootOnSuccess(true);
  ArduinoOTA.onStart([] { startUpdate("espota"); });
  ArduinoOTA.onEnd([] { logi("Firmware update written, restarting"); });
  ArduinoOTA.onError([](ota_error_t e) {
    static const char* names[] = {"wrong password", "could not start", "connection lost", "transfer failed",
                                  "could not finish"};
    failed(e <= OTA_END_ERROR ? names[e] : "unknown error");
  });
  ArduinoOTA.begin();
}

void begin(AsyncWebServer& server) {
  server.on("/api/ota", HTTP_POST, onUploadDone, onUpload);
  Update.onProgress(progress);
  arduinoOtaBegin();
}

void loop() {
  ArduinoOTA.handle();  // blocks this loop while an espota transfer runs; the motor task keeps going, disarmed
  if (restartAt && (int32_t)(millis() - restartAt) >= 0) ESP.restart();
}

}  // namespace ota
