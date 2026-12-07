#include "pm_leaf_core.h"

#include <string.h>

namespace pm {

void LeafCore::begin(const LeafConfig& cfg, uint32_t now_ms) {
  cfg_ = cfg;
  dedup_.reset();
  cnt_ = Counters();
  seq_ = cfg.seq_start;
  have_status_ = permit_ = hold_ = want_grant_ = false;
  grant_ = GrantInfo();
  status_rx_ms_ = now_ms;
}

RxVerdict LeafCore::onFrame(const uint8_t* buf, size_t len, uint32_t rx_ms) {
  pm_header h;
  const uint8_t* pl = nullptr;
  if (pm_frame_decode(buf, len, &h, &pl) < 0) return count(RX_BAD_FRAME);
  if (h.net_id != cfg_.net_id) return count(RX_WRONG_NET);
  if (h.origin == cfg_.node_id) return count(RX_OWN);
  if (h.dst != PM_NODE_BROADCAST && h.dst != cfg_.node_id) return count(RX_NOT_FOR_US);  // 254 addresses the coordinator role, never a leaf
  // A forwarder increments hop_count and drops when it reaches hop_limit, so a frame still on the air
  // always has hop_count < hop_limit.
  if (h.hop_count >= h.hop_limit) return count(RX_HOP_LIMIT);
  if ((h.flags & PM_F_AGE_SATURATED) || h.age_ms >= h.lifetime_ms) return count(RX_EXPIRED);

  // Types the leaf consumes are decoded before the frame is recorded, so a malformed copy cannot
  // poison the duplicate window.
  pm_zone_status zs;
  pm_zone_grant zg;
  bool is_status = false, is_grant = false;
  if (h.type == PM_T_ZONE_STATUS) {
    if (pm_zone_status_decode(pl, h.payload_len, &zs) != PM_OK) return count(RX_BAD_PAYLOAD);
    is_status = true;
  } else if (h.type == PM_T_ZONE_GRANT_WAIT) {
    if (h.payload_len == 0 || pl[0] != PM_ZK_GRANT) return count(RX_IGNORED);  // WAIT: informational only
    if (pm_zone_grant_decode(pl, h.payload_len, &zg) != PM_OK) return count(RX_BAD_PAYLOAD);
    is_grant = true;
  }
  if ((is_status || is_grant) && cfg_.coordinator_id && h.origin != cfg_.coordinator_id) return count(RX_WRONG_ORIGIN);

  DedupResult d = dedup_.check(h.origin, h.origin_epoch, h.seq, rx_ms);
  if (d == DEDUP_DUPLICATE) return count(RX_DUPLICATE);
  if (d == DEDUP_STALE) return count(RX_STALE);

  if (is_status) {
    cnt_.status_rx++;
    applyStatus(h, zs, rx_ms);
    return count(RX_ACCEPTED);
  }
  if (is_grant) {
    // Only for the single outstanding request, and the lease is timed from the request's first send.
    if (!want_grant_ || zg.req_id != want_req_) return count(RX_UNEXPECTED);
    cnt_.grant_rx++;
    grant_.valid = true;
    grant_.req_id = zg.req_id;
    grant_.lease_id = zg.lease_id;
    grant_.lease_ms = zg.lease_ms;
    grant_.enter_by_ms = zg.enter_by_ms;
    grant_.must_exit_by_ms = zg.must_exit_by_ms;
    grant_.lease_start_ms = want_start_;
    want_grant_ = false;  // a re-sent GRANT for the same request is a duplicate and is not revived
    return count(RX_ACCEPTED);
  }
  return count(RX_IGNORED);
}

void LeafCore::applyStatus(const pm_header& h, const pm_zone_status& s, uint32_t rx_ms) {
  // A status older than one already applied (same epoch, lower heartbeat) never grants permission;
  // it may still withdraw it.
  bool newer = !have_status_ || s.epoch != last_epoch_ || (int16_t)(uint16_t)(s.hb_seq - last_hb_) > 0;
  if (newer) {
    status_ = s;
    status_rx_ms_ = rx_ms;
    last_epoch_ = s.epoch;
    last_hb_ = s.hb_seq;
    have_status_ = true;
  }
  if (!s.run_enable) {
    permit_ = false;
    return;
  }
  if (!newer) return;
  uint32_t u = (uint32_t)cfg_.age_unc_per_hop_ms * h.hop_count;
  uint32_t used = (uint32_t)h.age_ms + u;
  // The window is T_ctl from creation; the frame's own lifetime may only shorten it.
  uint32_t window = cfg_.t_ctl_ms;
  if (h.lifetime_ms < window) window = h.lifetime_ms;
  if (used >= window) {
    permit_ = false;
    return;
  }
  permit_until_ = rx_ms + (window - used);
  permit_ = true;
}

bool LeafCore::runEnabled(uint32_t now_ms) const {
  return permit_ && (int32_t)(permit_until_ - now_ms) > 0;
}

void LeafCore::commandHold(uint32_t now_ms, uint32_t duration_ms) {
  hold_ = true;
  hold_until_ = now_ms + duration_ms;
}

bool LeafCore::holdActive(uint32_t now_ms) const {
  return hold_ && (int32_t)(hold_until_ - now_ms) > 0;
}

void LeafCore::expectGrant(uint32_t req_id, uint32_t first_send_ms) {
  want_grant_ = true;
  want_req_ = req_id;
  want_start_ = first_send_ms;
}

int LeafCore::buildFrame(uint8_t type, uint8_t cls, uint8_t dst, uint8_t hop_limit, uint16_t lifetime_ms,
                         const uint8_t* payload, size_t n, uint8_t* out, size_t cap) {
  pm_header h;
  memset(&h, 0, sizeof h);
  h.net_id = cfg_.net_id;
  h.type = type;
  h.flags = (uint8_t)((cls & 3u) << PM_F_CLASS_SHIFT);
  h.origin = cfg_.node_id;
  h.dst = dst;
  h.tx_node = cfg_.node_id;
  h.next_hop = PM_NODE_BROADCAST;
  h.hop_count = 0;
  h.hop_limit = hop_limit;
  h.seq = seq_;
  h.age_ms = 0;
  h.lifetime_ms = lifetime_ms;
  h.origin_epoch = cfg_.origin_epoch;
  int r = pm_frame_encode(&h, payload, n, out, cap);
  if (r > 0) {
    seq_++;
    cnt_.tx_built++;
  }
  return r;
}

int LeafCore::buildHello(const pm_hello& m, uint8_t* out, size_t cap) {
  uint8_t pl[PM_MAX_PAYLOAD];
  int n = pm_hello_encode(&m, pl, sizeof pl);
  if (n < 0) return n;
  return buildFrame(PM_T_HELLO, 0, PM_NODE_BROADCAST, 1, 2000, pl, (size_t)n, out, cap);
}

int LeafCore::buildPose(const pm_pose_rec& p, uint8_t* out, size_t cap) {
  pm_position_est m;
  memset(&m, 0, sizeof m);
  m.count = 1;
  m.rec[0] = p;
  uint8_t pl[PM_MAX_PAYLOAD];
  int n = pm_position_est_encode(&m, pl, sizeof pl);
  if (n < 0) return n;
  return buildFrame(PM_T_POSITION_EST, 1, PM_NODE_BROADCAST, 4, 500, pl, (size_t)n, out, cap);
}

int LeafCore::buildZoneRequest(const pm_zone_request& r, uint8_t* out, size_t cap) {
  uint8_t pl[PM_MAX_PAYLOAD];
  int n = pm_zone_request_encode(&r, pl, sizeof pl);
  if (n < 0) return n;
  return buildFrame(PM_T_ZONE_REQUEST, 0, PM_NODE_COORDINATOR, 6, 2000, pl, (size_t)n, out, cap);
}

}  // namespace pm
