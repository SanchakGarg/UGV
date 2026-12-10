#if defined(ARDUINO_ARCH_ESP32)

#include "pm_espnow_leaf.h"

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

namespace pm {

EspNowLeaf* EspNowLeaf::self_ = nullptr;

static const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

bool EspNowLeaf::begin(const LeafConfig& cfg) {
  if (running_) return true;
  core_.begin(cfg, millis());
  if (esp_now_init() != ESP_OK) return false;
  self_ = this;
  esp_now_register_recv_cb(&EspNowLeaf::onRecv);
  esp_now_register_send_cb(&EspNowLeaf::onSent);
  peer_if_ = -1;
  running_ = true;
  return ensurePeer();
}

void EspNowLeaf::end() {
  if (!running_) return;
  running_ = false;
  esp_now_unregister_recv_cb();
  esp_now_unregister_send_cb();
  esp_now_deinit();
  self_ = nullptr;
  peer_if_ = -1;
}

// The broadcast peer is bound to one interface at registration, and net.cpp switches the Wi-Fi mode
// between AP, STA and AP+STA, so re-register when the right interface changes. Channel 0 = follow the radio.
bool EspNowLeaf::ensurePeer() {
  wifi_mode_t m = WIFI_MODE_NULL;
  if (esp_wifi_get_mode(&m) != ESP_OK || m == WIFI_MODE_NULL) return false;
  int want = (m == WIFI_MODE_AP) ? (int)WIFI_IF_AP : (int)WIFI_IF_STA;
  if (want == peer_if_) return true;
  if (esp_now_is_peer_exist(kBroadcast)) esp_now_del_peer(kBroadcast);
  esp_now_peer_info_t p;
  memset(&p, 0, sizeof p);
  memcpy(p.peer_addr, kBroadcast, 6);
  p.channel = 0;
  p.ifidx = (wifi_interface_t)want;
  p.encrypt = false;
  if (esp_now_add_peer(&p) != ESP_OK) {
    peer_if_ = -1;
    return false;
  }
  if (peer_if_ != -1) stats_.peer_reconfig++;
  peer_if_ = want;
  return true;
}

void EspNowLeaf::poll() {
  if (!running_) return;
  uint32_t now = millis();
  if (now - peer_check_ms_ >= 100) {  // a mode change is rare; do not query the Wi-Fi driver every iteration
    peer_check_ms_ = now;
    ensurePeer();
  }
  // Bounded work per call so a flood cannot hold the loop.
  for (uint8_t i = 0; i < 8; i++) {
    const RxSlot* s = rx_.peek();
    if (!s) break;
    core_.onFrame(s->data, s->len, s->rx_ms);
    rx_.pop();
  }
}

bool EspNowLeaf::send(const uint8_t* frame, size_t len) {
  if (!running_ || !frame || len == 0 || len > 250 || !ensurePeer()) return false;
  if (esp_now_send(kBroadcast, frame, len) == ESP_OK) {
    stats_.tx_ok++;
    return true;
  }
  stats_.tx_err++;
  return false;
}

bool EspNowLeaf::sendHello(uint8_t battery_pct, uint16_t fw_version, uint8_t role_bitmap) {
  pm_hello h;
  memset(&h, 0, sizeof h);
  h.role_bitmap = role_bitmap;
  h.fw_version = fw_version;
  h.uptime_s = millis() / 1000;
  h.battery_pct = battery_pct;
  h.channel = channel();
  uint8_t buf[PM_MAX_FRAME];
  int n = core_.buildHello(h, buf, sizeof buf);
  return n > 0 && send(buf, (size_t)n);
}

bool EspNowLeaf::sendPose(const pm_pose_rec& p) {
  uint8_t buf[PM_MAX_FRAME];
  int n = core_.buildPose(p, buf, sizeof buf);
  return n > 0 && send(buf, (size_t)n);
}

uint8_t EspNowLeaf::channel() const {
  uint8_t primary = 0;
  wifi_second_chan_t second;
  if (esp_wifi_get_channel(&primary, &second) != ESP_OK) return 0;
  return primary;
}

const LinkStats& EspNowLeaf::stats() {
  stats_.rx_drop_full = rx_.dropped();
  stats_.rx_oversize = rx_.oversize();
  return stats_;
}

// Runs on the Wi-Fi task: copy and count only. No allocation, locks, logging or I/O.
void EspNowLeaf::onRecv(const uint8_t* mac, const uint8_t* data, int len) {
  EspNowLeaf* s = self_;
  if (!s) return;
  if (s->rx_.push(mac, data, len, millis())) s->stats_.rx_frames++;
}

void EspNowLeaf::onSent(const uint8_t*, esp_now_send_status_t st) {
  EspNowLeaf* s = self_;
  if (s && st != ESP_NOW_SEND_SUCCESS) s->stats_.tx_cb_fail++;
}

}  // namespace pm

#endif  // ARDUINO_ARCH_ESP32
