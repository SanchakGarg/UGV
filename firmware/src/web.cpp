#include "web.h"

#include <ESPAsyncWebServer.h>
#include <WiFi.h>

#include "comms.h"
#include "net.h"
#include "ota.h"
#include "web_assets.h"  // generated from web/ by tools/embed_web.py

namespace web {

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");
static uint32_t nextCleanup = 0;

static void onWs(AsyncWebSocket*, AsyncWebSocketClient* c, AwsEventType type, void* arg, uint8_t* data, size_t len) {
  switch (type) {
    case WS_EVT_CONNECT:
      c->setCloseClientOnQueueFull(false);  // drop telemetry frames instead of the connection
      comms::wsEvent(c->id(), true);
      break;
    case WS_EVT_DISCONNECT: comms::wsEvent(c->id(), false); break;
    case WS_EVT_DATA: {
      AwsFrameInfo* info = (AwsFrameInfo*)arg;
      if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT)
        comms::enqueue(SRC_WEB, c->id(), (const char*)data, len);
      break;
    }
    default: break;
  }
}

static void serveAsset(AsyncWebServerRequest* r, const WebAsset& a) {
  AsyncWebServerResponse* res = r->beginResponse(200, a.mime, a.data, a.len);
  res->addHeader("Content-Encoding", "gzip");
  res->addHeader("Cache-Control", a.immutable ? "public, max-age=604800" : "no-cache");
  r->send(res);
}

static const WebAsset* findAsset(const char* path) {
  for (const auto& a : WEB_ASSETS)
    if (!strcmp(a.path, path)) return &a;
  return nullptr;
}

void begin() {
  ws.onEvent(onWs);
  server.addHandler(&ws);

  DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");

  for (const auto& a : WEB_ASSETS) {
    const WebAsset* ap = &a;
    server.on(a.path, HTTP_GET, [ap](AsyncWebServerRequest* r) { serveAsset(r, *ap); });
  }
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* r) { serveAsset(r, *findAsset("/index.html")); });

  // REST, for scripts and curl: the latest telemetry, and one JSON command per POST
  server.on("/api/state", HTTP_GET, [](AsyncWebServerRequest* r) {
    r->send(200, "application/json", comms::lastTelemetry());
  });
  server.on(
      "/api/cmd", HTTP_POST, [](AsyncWebServerRequest* r) { r->send(202, "application/json", "{\"queued\":true}"); },
      nullptr,
      [](AsyncWebServerRequest* r, uint8_t* data, size_t len, size_t index, size_t total) {
        if (index == 0 && len == total && total < 1024) comms::enqueue(SRC_HTTP, 0, (const char*)data, len);
      });
  ota::begin(server);  // POST /api/ota, and espota on UDP 3232

  server.onNotFound([](AsyncWebServerRequest* r) {
    if (r->method() == HTTP_OPTIONS) {
      AsyncWebServerResponse* res = r->beginResponse(204);
      res->addHeader("Access-Control-Allow-Methods", "GET, POST");
      res->addHeader("Access-Control-Allow-Headers", "Content-Type");
      r->send(res);
      return;
    }
    // Hotspot mode: send phones' captive-portal checks to the interface
    if (net::apActive()) {
      String ap = WiFi.softAPIP().toString();
      if (r->host() != ap) {
        r->redirect(String("http://") + ap + "/");
        return;
      }
    }
    r->send(404, "text/plain", "Not found");
  });

  server.begin();
}

void loop() {
  uint32_t now = millis();
  if ((int32_t)(now - nextCleanup) >= 0) {
    nextCleanup = now + 1000;
    ws.cleanupClients(6);
  }
}

bool send(uint32_t client, const String& s) {
  AsyncWebSocketClient* c = ws.client(client);
  if (!c || c->status() != WS_CONNECTED || c->queueIsFull()) return false;
  return c->text(s);
}

size_t clientCount() { return ws.count(); }

}  // namespace web
