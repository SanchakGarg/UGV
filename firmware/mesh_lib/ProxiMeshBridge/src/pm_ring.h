// Single-producer single-consumer frame queue. The producer is the Wi-Fi receive callback, which only
// copies and counts; the consumer is the application loop. Fixed storage, drop-newest when full.
#pragma once
#include <stdint.h>
#include <string.h>

#include <atomic>

namespace pm {

struct RxSlot {
  uint8_t len;
  uint8_t mac[6];
  uint32_t rx_ms;  // local millis() when the frame arrived
  uint8_t data[250];
};

template <uint8_t N>
class Ring {
 public:
  // Producer side. Returns false (and counts the drop) when the queue is full or the frame is oversize.
  bool push(const uint8_t* mac, const uint8_t* data, int len, uint32_t rx_ms) {
    if (len <= 0 || len > (int)sizeof(RxSlot::data)) {
      oversize_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    uint8_t h = head_.load(std::memory_order_relaxed);
    uint8_t next = (uint8_t)((h + 1) % N);
    if (next == tail_.load(std::memory_order_acquire)) {
      dropped_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    RxSlot& s = slot_[h];
    s.len = (uint8_t)len;
    s.rx_ms = rx_ms;
    if (mac) memcpy(s.mac, mac, 6);
    else memset(s.mac, 0, 6);
    memcpy(s.data, data, (size_t)len);
    head_.store(next, std::memory_order_release);
    return true;
  }
  // Consumer side. The slot stays valid until pop().
  const RxSlot* peek() const {
    uint8_t t = tail_.load(std::memory_order_relaxed);
    if (t == head_.load(std::memory_order_acquire)) return nullptr;
    return &slot_[t];
  }
  void pop() { tail_.store((uint8_t)((tail_.load(std::memory_order_relaxed) + 1) % N), std::memory_order_release); }

  uint32_t dropped() const { return dropped_.load(std::memory_order_relaxed); }
  uint32_t oversize() const { return oversize_.load(std::memory_order_relaxed); }

 private:
  RxSlot slot_[N];
  std::atomic<uint8_t> head_{0}, tail_{0};
  std::atomic<uint32_t> dropped_{0}, oversize_{0};
};

}  // namespace pm
