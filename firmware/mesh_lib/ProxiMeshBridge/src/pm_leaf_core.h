// Leaf-node logic for the ProxiMesh mesh: validation of received frames, duplicate suppression, the
// run_enable permission clock, GRANT tracking and frame building. A leaf originates its own frames
// and never forwards. Pure C++11 over pm_wire: no Arduino, no radio, no clock of its own (the caller
// passes a millisecond counter that may wrap), so it runs in host tests.
#pragma once
#include <stddef.h>
#include <stdint.h>

#include "pm_dedup.h"
#include "pm_wire.h"

namespace pm {

struct LeafConfig {
  uint8_t net_id = 1;
  uint8_t node_id = 0;          // 1..239, required
  uint8_t origin_epoch = 0;     // changes at every boot; dedup key part
  uint16_t seq_start = 0;       // random start per epoch
  uint8_t coordinator_id = 0;   // 0: accept ZONE_STATUS and GRANT from any origin; else only this origin
  uint16_t t_ctl_ms = 500;      // run_enable lifetime from creation at the coordinator (IF-COORDINATION 4.13)
  uint16_t age_unc_per_hop_ms = 10;  // u = this * hop_count, subtracted from the run_enable window
};

enum RxVerdict : uint8_t {
  RX_ACCEPTED = 0,   // new, valid and handled (or valid but of a type the leaf ignores: see RX_IGNORED)
  RX_IGNORED,        // valid and new, a type the leaf does not use
  RX_BAD_FRAME,      // codec rejected it (magic, version, length, origin 0, lifetime 0)
  RX_WRONG_NET,
  RX_OWN,            // our own frame echoed back
  RX_NOT_FOR_US,     // dst is another node
  RX_HOP_LIMIT,      // hop_count >= hop_limit
  RX_EXPIRED,        // age_ms >= lifetime_ms, or age saturated
  RX_DUPLICATE,
  RX_STALE,          // seq more than 63 behind the highest seen
  RX_BAD_PAYLOAD,
  RX_WRONG_ORIGIN,   // ZONE_STATUS or GRANT from an origin other than the configured coordinator
  RX_UNEXPECTED,     // GRANT that matches no outstanding request
  RX_VERDICTS
};

struct Counters {
  uint32_t verdict[RX_VERDICTS] = {};
  uint32_t status_rx = 0, grant_rx = 0, tx_built = 0;
};

struct GrantInfo {
  bool valid = false;
  uint32_t req_id = 0, lease_id = 0, lease_ms = 0, must_exit_by_ms = 0;
  uint16_t enter_by_ms = 0;
  uint32_t lease_start_ms = 0;  // local time of the first send of the request the GRANT answers (S5)
};

class LeafCore {
 public:
  void begin(const LeafConfig& cfg, uint32_t now_ms);

  // One received ESP-NOW payload. rx_ms is the local time it arrived (not when it was dequeued).
  RxVerdict onFrame(const uint8_t* buf, size_t len, uint32_t rx_ms);

  // ---- motion permission (ZONE_STATUS run_enable), fail-closed ----
  // True only while a ZONE_STATUS with run_enable = 1 is within its window: expiry = receipt + T_ctl
  // - (wire age + u), never later than receipt + T_ctl, and no later than the frame lifetime allows.
  bool runEnabled(uint32_t now_ms) const;
  // Local clock time at which the current permission lapses; meaningful when hasPermit() is true.
  bool hasPermit() const { return permit_; }
  uint32_t permitUntilMs() const { return permit_until_; }
  // A hold commanded for this node: refuses permission until it elapses or is cleared.
  void commandHold(uint32_t now_ms, uint32_t duration_ms);
  void clearHold() { hold_ = false; }
  bool holdActive(uint32_t now_ms) const;
  // Permission the application may act on: run_enable valid and no commanded hold.
  bool motionPermitted(uint32_t now_ms) const { return runEnabled(now_ms) && !holdActive(now_ms); }

  bool hasStatus() const { return have_status_; }
  const pm_zone_status& status() const { return status_; }
  uint32_t statusAgeMs(uint32_t now_ms) const { return now_ms - status_rx_ms_; }  // since receipt, excluding wire age

  // ---- GRANT ----
  // Register the single outstanding request; a GRANT is accepted only for this req_id.
  void expectGrant(uint32_t req_id, uint32_t first_send_ms);
  const GrantInfo& grant() const { return grant_; }

  // ---- originating frames ----
  // Wraps a payload with a v2 header (flood, hop_count 0) and returns the frame length, or a negative PM_E_*.
  int buildFrame(uint8_t type, uint8_t cls, uint8_t dst, uint8_t hop_limit, uint16_t lifetime_ms,
                 const uint8_t* payload, size_t n, uint8_t* out, size_t cap);
  int buildHello(const pm_hello& h, uint8_t* out, size_t cap);        // status: CONTROL, 1 hop, 2000 ms
  int buildPose(const pm_pose_rec& p, uint8_t* out, size_t cap);      // POSITION_EST: STATE, 4 hops, 500 ms
  int buildZoneRequest(const pm_zone_request& r, uint8_t* out, size_t cap);  // CONTROL, 6 hops, 2000 ms

  const Counters& counters() const { return cnt_; }
  const LeafConfig& config() const { return cfg_; }

 private:
  LeafConfig cfg_;
  Dedup dedup_;
  Counters cnt_;
  uint16_t seq_ = 0;
  bool have_status_ = false;
  pm_zone_status status_ = {};
  uint32_t status_rx_ms_ = 0;
  uint16_t last_epoch_ = 0, last_hb_ = 0;
  bool permit_ = false;
  uint32_t permit_until_ = 0;
  bool hold_ = false;
  uint32_t hold_until_ = 0;
  bool want_grant_ = false;
  uint32_t want_req_ = 0, want_start_ = 0;
  GrantInfo grant_;

  RxVerdict count(RxVerdict v) {
    cnt_.verdict[v]++;
    return v;
  }
  void applyStatus(const pm_header& h, const pm_zone_status& s, uint32_t rx_ms);
};

}  // namespace pm
