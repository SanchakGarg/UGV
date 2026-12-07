// ESP-NOW transport for the leaf client (Arduino-ESP32 2.x / ESP-IDF 4.4). Compiled only for ESP32.
//
// The leaf never selects a Wi-Fi channel, mode or power state and never starts Wi-Fi: it adds a broadcast
// peer on "the current channel" (channel 0) and follows whatever the application's Wi-Fi does. Receive
// callbacks only copy into a bounded queue; all parsing runs in poll(), on the caller's task.
#pragma once
#if defined(ARDUINO_ARCH_ESP32)

#include <Arduino.h>
#include <esp_now.h>

#include "pm_leaf_core.h"
#include "pm_ring.h"

namespace pm {

struct LinkStats {
  uint32_t tx_ok = 0, tx_err = 0, tx_cb_fail = 0, rx_frames = 0, rx_drop_full = 0, rx_oversize = 0;
  uint32_t peer_reconfig = 0;
};

class EspNowLeaf {
 public:
  // Wi-Fi must already be initialised by the application (WiFi.mode() called). Returns false when
  // esp_now_init fails. Safe to call again after end().
  bool begin(const LeafConfig& cfg);
  void end();
  bool running() const { return running_; }

  // Drain the receive queue through the core. Call from the loop; cheap when idle. The peer's
  // interface follows the Wi-Fi mode (STA when the STA interface exists, else the soft-AP).
  void poll();

  // Broadcast one frame (built by core()). False when not running or the stack refused it.
  bool send(const uint8_t* frame, size_t len);
  bool sendHello(uint8_t battery_pct, uint16_t fw_version, uint8_t role_bitmap);
  bool sendPose(const pm_pose_rec& p);

  // The channel the radio is on right now (read at runtime, never set here); 0 when unknown.
  uint8_t channel() const;

  LeafCore& core() { return core_; }
  const LeafCore& core() const { return core_; }
  const LinkStats& stats();

 private:
  LeafCore core_;
  Ring<8> rx_;
  LinkStats stats_;
  bool running_ = false;
  uint32_t peer_check_ms_ = 0;
  int peer_if_ = -1;  // interface the broadcast peer is registered on, -1 none

  bool ensurePeer();
  static void onRecv(const uint8_t* mac, const uint8_t* data, int len);
  static void onSent(const uint8_t* mac, esp_now_send_status_t st);
  static EspNowLeaf* self_;
};

}  // namespace pm

#endif  // ARDUINO_ARCH_ESP32
