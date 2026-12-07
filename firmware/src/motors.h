// Four BTS7960 (IBT-2) half-bridge pairs: PWM, ramping, failsafe, current sense, trips and the probe test.
#pragma once
#include <Arduino.h>

namespace motors {

enum Status : uint8_t {
  ST_OFF = 0,  // disabled in settings
  ST_IDLE,     // enabled, not driving
  ST_RUN,      // driving and drawing current
  ST_OPEN,     // driving but no current: driver or motor not connected
  ST_FAULT,    // IS pin at fault level: BTS7960 latched a fault or overload
  ST_PROBE,    // probe test running
};

struct Tel {
  float target[4];  // requested duty, -1..1
  float duty[4];    // duty actually applied after ramp and limits
  float amps[4];
  float isV[4];  // volts at the ADC pin
  uint8_t st[4];
  bool armed;
  bool estop;
  bool failsafe;
};

void begin();        // outputs off, drivers disabled
void start();        // start the 1 kHz control task (core 1)
void applyConfig();  // PWM frequency and per-motor settings

struct Timing {
  uint16_t hz;     // control steps in the last second (target 1000)
  uint16_t maxUs;  // longest step
  uint16_t gapUs;  // longest time between two steps (1000 = on time)
};
Timing timing();

bool arm();  // also clears a latched emergency stop
void disarm();
void lockOut(const char* why);  // disarm and refuse arm() and probes (firmware update); nullptr lifts it
void estop(const String& reason);  // disarm and latch until arm()
void stop();                       // zero all targets, stay armed

void setDrive(float throttle, float turn);  // arcade mix
void setTank(float left, float right);
void setRaw(const float d[4]);

bool armed();
bool estopped();
String estopReason();
bool failsafe();
float totalAmps();
void tel(Tel& t);

// Probe: briefly drive one motor at low duty and check that current flows.
bool probeStart(int m, String& why);
bool probeTake(int& m, bool& ok, float& amps);  // true once when a probe has finished

#ifdef TINK_PROXIMESH_MESH
// Mesh motion hold (see mesh.cpp): forces every motor target to zero while `hold` is set, or while `timed` is set and
// the millis() deadline `until` has passed. It never arms, drives or clears an emergency stop.
void meshGate(bool hold, bool timed, uint32_t until);
#endif

}  // namespace motors
