#include "log.h"

#include <stdarg.h>

static constexpr int N = 48;
static LogEntry ring[N];
static uint32_t seq = 0;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

void logAdd(char lvl, const char* fmt, ...) {
  LogEntry e;
  e.lvl = lvl;
  e.ms = millis();
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(e.msg, sizeof e.msg, fmt, ap);
  va_end(ap);
  portENTER_CRITICAL(&mux);
  e.seq = ++seq;
  ring[e.seq % N] = e;
  portEXIT_CRITICAL(&mux);
}

uint32_t logLastSeq() {
  portENTER_CRITICAL(&mux);
  uint32_t s = seq;
  portEXIT_CRITICAL(&mux);
  return s;
}

int logSince(uint32_t after, LogEntry* out, int max) {
  int n = 0;
  portENTER_CRITICAL(&mux);
  uint32_t first = after + 1;
  if (seq >= (uint32_t)N && first < seq - N + 1) first = seq - N + 1;
  for (uint32_t s = first; s <= seq && n < max; s++) out[n++] = ring[s % N];
  portEXIT_CRITICAL(&mux);
  return n;
}
