// Event log: a small ring buffer that every connected client sees (web console, USB, UART).
#pragma once
#include <Arduino.h>

struct LogEntry {
  uint32_t seq;
  uint32_t ms;
  char lvl;  // 'i' info, 'w' warning, 'e' error
  char msg[96];
};

void logAdd(char lvl, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
#define logi(...) logAdd('i', __VA_ARGS__)
#define logw(...) logAdd('w', __VA_ARGS__)
#define loge(...) logAdd('e', __VA_ARGS__)

// Copies entries newer than `after` (oldest first). Returns how many were copied.
int logSince(uint32_t after, LogEntry* out, int max);
uint32_t logLastSeq();
