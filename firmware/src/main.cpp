// Tink: firmware for the UGV controller board (PCBcupid Glyph ESP32-S3 + 4x BTS7960 + BNO055 + INA226).
//
// Core 1, priority 20: the motor control task, 1 kHz (motors.cpp). Ramp, failsafe, current sense, trips.
// Core 1, priority 1 (this loop): protocol, expansion port, Wi-Fi state machine, OTA, LEDs, BOOT button.
// Core 0: Wi-Fi stack, web server (AsyncTCP), and the I2C sensor task (sensors.cpp).

#include <Arduino.h>

#include "comms.h"
#include "config.h"
#include "esp_log.h"
#include "leds.h"
#include "log.h"
#include "mesh.h"
#include "motors.h"
#include "net.h"
#include "ota.h"
#include "pins.h"
#include "port.h"
#include "script.h"
#include "sensors.h"
#include "web.h"

SET_LOOP_TASK_STACK_SIZE(16 * 1024);  // the lights script runs on this task

static constexpr uint32_t BOOT_WINDOW_MS = 2000;  // press BOOT this soon after reset = host the setup network
static constexpr uint32_t LONG_PRESS_MS = 3000;   // hold BOOT this long any time = host the setup network
static uint32_t bootMs = 0;

// BOOT button (GPIO0). Holding it *while* resetting enters the ROM flasher instead (our code never runs),
// so the gesture is: tap RESET, then press BOOT within 2 s.
static void buttonLoop() {
  static bool down = false, longDone = false;
  static uint32_t t0 = 0, lastChange = 0;
  uint32_t now = millis();
  bool pressed = digitalRead(pins::BOOT_BTN) == LOW;
  if (pressed != down && now - lastChange > 30) {
    lastChange = now;
    down = pressed;
    if (down) {
      t0 = now;
      longDone = false;
      if (now - bootMs < BOOT_WINDOW_MS) {
        longDone = true;
        net::startAp("BOOT pressed at start-up");
      }
    } else if (!longDone && now - t0 < 1000) {
      motors::estop("BOOT button");
    }
  }
  if (down && !longDone && now - t0 >= LONG_PRESS_MS) {
    longDone = true;
    net::startAp("BOOT held");
  }
}

void setup() {
  // Motor outputs first, so the drivers are quiet from the very start.
  cfgLoad();
  motors::begin();

  Serial.setTxBufferSize(8192);  // a telemetry line is ~1.2 kB
  Serial.setRxBufferSize(1024);
  Serial.setTxTimeoutMs(0);  // never block when no USB host is reading
  Serial.begin(115200);
  esp_log_level_set("*", ESP_LOG_ERROR);
  pinMode(pins::BOOT_BTN, INPUT_PULLUP);

  logi("Tink %s starting (%s)", TINK_FW_VERSION, ESP.getChipModel());
  comms::begin();
  sensors::begin();
  port::begin();
  leds::begin();
  script::begin();
  net::begin();
#ifdef TINK_PROXIMESH_MESH
  mesh::begin();
#endif
  web::begin();
  motors::start();
  bootMs = millis();
}

void loop() {
  comms::loop();
  port::loop();
  net::loop();
  web::loop();
  ota::loop();
#ifdef TINK_PROXIMESH_MESH
  mesh::loop();
#endif
  buttonLoop();

  motors::Tel t;
  motors::tel(t);
  leds::State ls;
  ls.armed = t.armed;
  ls.estop = t.estop;
  ls.failsafe = t.failsafe;
  ls.apMode = net::apActive() && !net::online();
  ls.online = net::online();
  ls.bootWindow = millis() - bootMs < BOOT_WINDOW_MS;
  ls.clients = web::clientCount() > 0;
  float l = 0, r = 0;
  int nl = 0, nr = 0;
  for (int i = 0; i < 4; i++) {
    if (posRight(cfg.pos[i])) r += t.duty[i], nr++;
    else l += t.duty[i], nl++;
  }
  ls.left = nl ? l / nl : 0;
  ls.right = nr ? r / nr : 0;
  script::noteState(ls);
  script::lightsService();
  leds::loop(ls);

  delay(1);  // lets the idle task run; motor control does not depend on this loop
}
