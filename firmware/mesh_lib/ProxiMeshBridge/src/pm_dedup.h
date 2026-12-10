// Duplicate suppression per IF-WIRE 4.10: key (origin, origin_epoch, seq), 64-frame window per origin.
// Pure C++11, no allocation, no Arduino dependency.
#pragma once
#include <stdint.h>

namespace pm {

enum DedupResult : uint8_t { DEDUP_NEW = 0, DEDUP_DUPLICATE, DEDUP_STALE };

class Dedup {
 public:
  static const uint8_t kOrigins = 16;
  static const uint32_t kIdleExpiryMs = 30000;  // entries for unheard origins expire after 30 s

  void reset() {
    for (uint8_t i = 0; i < kOrigins; i++) e_[i].used = false;
  }

  // Records the frame when it is new. A new epoch resets the origin's window; a seq more than 63
  // behind the highest seen is stale. When the table is full the least recently heard origin is evicted.
  DedupResult check(uint8_t origin, uint8_t epoch, uint16_t seq, uint32_t now_ms) {
    Entry* e = find(origin);
    if (e && (int32_t)(now_ms - e->heard_ms) > (int32_t)kIdleExpiryMs) {
      e->used = false;
      e = nullptr;
    }
    if (!e) {
      e = slot(now_ms);
      start(*e, origin, epoch, seq, now_ms);
      return DEDUP_NEW;
    }
    e->heard_ms = now_ms;
    if (e->epoch != epoch) {
      start(*e, origin, epoch, seq, now_ms);
      return DEDUP_NEW;
    }
    int16_t d = (int16_t)(uint16_t)(seq - e->highest);
    if (d > 0) {
      e->window = d >= 64 ? 0 : (e->window << d);
      e->window |= 1u;
      e->highest = seq;
      return DEDUP_NEW;
    }
    uint16_t back = (uint16_t)(-(int32_t)d);
    if (back >= 64) return DEDUP_STALE;
    uint64_t bit = (uint64_t)1 << back;
    if (e->window & bit) return DEDUP_DUPLICATE;
    e->window |= bit;
    return DEDUP_NEW;
  }

 private:
  struct Entry {
    bool used;
    uint8_t origin, epoch;
    uint16_t highest;
    uint64_t window;  // bit i set: seq (highest - i) was seen
    uint32_t heard_ms;
  };
  Entry e_[kOrigins] = {};

  Entry* find(uint8_t origin) {
    for (uint8_t i = 0; i < kOrigins; i++)
      if (e_[i].used && e_[i].origin == origin) return &e_[i];
    return nullptr;
  }
  Entry* slot(uint32_t now_ms) {
    Entry* oldest = &e_[0];
    for (uint8_t i = 0; i < kOrigins; i++) {
      if (!e_[i].used) return &e_[i];
      if ((int32_t)(oldest->heard_ms - e_[i].heard_ms) > 0) oldest = &e_[i];
    }
    (void)now_ms;
    return oldest;
  }
  static void start(Entry& e, uint8_t origin, uint8_t epoch, uint16_t seq, uint32_t now_ms) {
    e.used = true;
    e.origin = origin;
    e.epoch = epoch;
    e.highest = seq;
    e.window = 1u;
    e.heard_ms = now_ms;
  }
};

}  // namespace pm
