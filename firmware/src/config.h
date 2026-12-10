// Settings that survive a reboot. Stored as one JSON document in NVS (Preferences namespace "tink").
#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>
#include <vector>

enum class PortMode : uint8_t { Off, Uart, Can, I2c };
enum class IoMode : uint8_t { Off, In, Out };
enum class LedFx : uint8_t { Off, Status, Solid, Rainbow, Scanner, Drive, Eyes, Custom };  // Custom = lights script

struct WifiNet {
  String ssid;
  String pass;
};

struct Config {
  String name = "UGV";  // hostname and mDNS name (ugv.local)

  // Wi-Fi: saved networks are tried strongest-first; if none connects, the board hosts its own network.
  std::vector<WifiNet> nets;
  String apSsid = "Tink";
  String apPass = "";  // empty = open network
  uint16_t staTimeoutS = 12;

  // Control
  String ctrlSrc = "any";      // any | web | usb | uart | can | i2c : who may drive
  uint16_t cmdTimeoutMs = 500;  // no command for this long = stop (failsafe)
  float maxDuty = 1.0f;         // 0..1 cap on every motor
  float ramp = 4.0f;            // duty change per second (4 = 0 -> full in 250 ms)
  float turnGain = 0.7f;        // arcade mixing: how hard "turn" pulls the sides apart

  // Motors (index 0..3 = M1..M4)
  uint32_t pwmFreq = 20000;
  bool inv[4] = {false, false, false, false};
  uint8_t pos[4] = {0, 1, 2, 3};  // wheel position: 0 front left, 1 front right, 2 rear left, 3 rear right
  bool motEn[4] = {true, true, true, true};
  float ampsPerVolt = 28.9f;  // motor amps per volt at the ESP32 ADC (see README: calibrating current)
  float tripAmps = 25.0f;     // per motor; above this for 150 ms = emergency stop
  float faultVolts = 1.30f;   // ADC volts that mean the BTS7960 has latched a fault / overload
  float deadband = 0.02f;     // commands below this count as zero
  float minDuty = 0.15f;      // smallest duty that turns a wheel: any nonzero command starts here, so a slow side
                              // (the inside of a turn) still turns instead of stalling

  // Expansion port J6 (GPIO17/18) and the spare GPIO35
  PortMode portMode = PortMode::Uart;
  uint32_t uartBaud = 115200;
  uint16_t canKbps = 500;
  uint8_t i2cAddr = 0x42;
  uint16_t canCmdId = 0x100;
  uint16_t canTelId = 0x180;
  uint8_t canTelHz = 10;
  IoMode io35 = IoMode::Off;

  // IMU (BNO055)
  bool imuEn = true;
  uint16_t imuRot = 0;  // IMU mounting: rotation about Z, 0 / 90 / 180 / 270 degrees counterclockwise from above
  int8_t imuZ = 1;      // 1 = chip facing up, -1 = mounted upside down

  // Power monitor (INA226)
  bool pwrEn = true;
  uint8_t inaAddr = 0x40;
  float shuntOhm = 0.1f;  // stock INA226 modules carry R100 (0.1 ohm)
  float battMin = 9.9f;   // 3S Li-ion/LiPo empty
  float battMax = 12.6f;  // 3S full

  // NeoPixels on J8
  uint16_t ledN[2] = {16, 16};
  uint8_t ledBr = 60;
  LedFx ledFx = LedFx::Status;
  uint32_t ledColor = 0xFF8A00;
  // "eyes" effect: the headlights as two eyes. Default wiring is the rover's left eye first, each eye's pixels
  // running from the rover's left to its right. eyeRev = chain starts at the right eye; eyeMirror = the second
  // eye in the chain runs the other way (both eyes wired from the outside in, or from the nose out).
  bool eyeRev = false;
  bool eyeMirror = false;
};

// Bits returned by cfgPatch(): which subsystems have to re-apply their settings.
enum : uint32_t {
  CH_NAME = 1 << 0,
  CH_WIFI = 1 << 1,
  CH_CTRL = 1 << 2,
  CH_MOTOR = 1 << 3,
  CH_PORT = 1 << 4,
  CH_IO = 1 << 5,
  CH_IMU = 1 << 6,
  CH_PWR = 1 << 7,
  CH_LED = 1 << 8,
};

extern Config cfg;

// Wheel positions: bit 0 is the side (0 left, 1 right), bit 1 the end (0 front, 1 rear).
enum : uint8_t { POS_FL = 0, POS_FR = 1, POS_RL = 2, POS_RR = 3 };
inline bool posRight(uint8_t p) { return p & 1; }
inline bool posRear(uint8_t p) { return p & 2; }

// Bench identity (optional, only the glyph_mesh_zone_bench environment defines TINK_BENCH_AP_SSID and TINK_BENCH_NAME):
// forces the hotspot name and the hostname/mDNS name over whatever is saved, so a bench board never shows up as the
// rover ("Tink", ugv.local). Compiles to nothing in every other environment.
#if defined(TINK_BENCH_AP_SSID) && defined(TINK_BENCH_NAME)
#define TINK_BENCH_IDENTITY() (cfg.apSsid = TINK_BENCH_AP_SSID, cfg.name = TINK_BENCH_NAME)
#else
#define TINK_BENCH_IDENTITY() ((void)0)
#endif

void cfgLoad();
void cfgSave();
void cfgReset();
// Writes the settings. Secrets (Wi-Fi passwords) only when secrets = true (storage, never clients).
void cfgToJson(JsonObject o, bool secrets);
// Applies a partial document; returns CH_* bits for what changed.
uint32_t cfgPatch(JsonObjectConst p, bool secrets = false);

// Saved Wi-Fi list helpers
void cfgRememberNet(const String& ssid, const String& pass);  // adds or moves to the front
bool cfgForgetNet(const String& ssid);

const char* portModeName(PortMode m);
bool portModeFromName(const char* s, PortMode& out);
const char* ioModeName(IoMode m);
const char* ledFxName(LedFx f);
