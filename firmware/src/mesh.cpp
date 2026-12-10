#include "mesh.h"

#ifdef TINK_PROXIMESH_MESH

#include <ProxiMeshBridge.h>
#include <WiFi.h>

#include "config.h"
#include "log.h"
#include "motors.h"
#include "sensors.h"

#ifndef TINK_MESH_NODE_ID
#define TINK_MESH_NODE_ID 30  // 1..239; must be unique in the mesh
#endif
#ifndef TINK_MESH_NET_ID
#define TINK_MESH_NET_ID 1
#endif
#ifndef TINK_MESH_COORD_ID
#define TINK_MESH_COORD_ID 0  // 0 = accept ZONE_STATUS from any origin on this net_id
#endif
#ifndef TINK_MESH_ENABLED
#define TINK_MESH_ENABLED 1
#endif
#ifndef TINK_MESH_ZONE_AWARE
#define TINK_MESH_ZONE_AWARE 0
#endif
#ifndef TINK_MESH_POS_LINK_MS
#define TINK_MESH_POS_LINK_MS 10  // age uncertainty added for the link from the position source (the Jetson)
#endif

namespace mesh {

static constexpr uint32_t HELLO_PERIOD_MS = 1000;
static constexpr uint32_t MAX_HOLD_MS = 600000;
static constexpr uint32_t POS_MIN_GAP_MS = 40;    // at most 25 positions/s reach the mesh; extra ones are dropped
static constexpr uint32_t POS_MAX_AGE_MS = 1000;  // older positions are refused

static pm::EspNowLeaf leaf;
static bool enabled = TINK_MESH_ENABLED;
static bool zoneAware = TINK_MESH_ZONE_AWARE;
static uint32_t lastHello = 0, lastChCheck = 0;
static uint8_t lastCh = 0;
static bool lastHeld = false;
static bool posSeen = false;
static uint32_t posLastMs = 0, posTx = 0, posDrop = 0;

static uint16_t fwVersion() {
  int a = 0, b = 0;
  sscanf(TINK_FW_VERSION, "%d.%d", &a, &b);
  return (uint16_t)((a << 8) | (b & 0xFF));
}

static bool startLeaf() {
  pm::LeafConfig c;
  c.net_id = TINK_MESH_NET_ID;
  c.node_id = TINK_MESH_NODE_ID;
  c.coordinator_id = TINK_MESH_COORD_ID;
  c.origin_epoch = (uint8_t)esp_random();  // a fresh epoch per start; no flash write
  c.seq_start = (uint16_t)esp_random();
  bool ok = leaf.begin(c);
  if (ok) logi("Mesh: on, node %d, net %d, channel %u", TINK_MESH_NODE_ID, TINK_MESH_NET_ID, leaf.channel());
  else logw("Mesh: ESP-NOW did not start");
  return ok;
}

void begin() {
  if (enabled && !startLeaf()) enabled = false;
  // Zone-aware from boot (glyph_mesh_zone): hold until the first run_enable arrives.
  lastHeld = zoneAware;
  motors::meshGate(zoneAware, zoneAware, millis());
}

static uint8_t batteryPct() {
  sensors::Imu imu;
  sensors::Power pw;
  sensors::get(imu, pw);
  if (!pw.ok) return 0;
  float span = cfg.battMax - cfg.battMin;
  float pct = span > 0.1f ? (pw.v - cfg.battMin) / span * 100 : 0;
  return (uint8_t)constrain(pct, 0.0f, 100.0f);
}

void loop() {
  uint32_t now = millis();
  if (enabled) {
    leaf.poll();
    if (now - lastHello >= HELLO_PERIOD_MS) {
      lastHello = now;
      leaf.sendHello(batteryPct(), fwVersion(), 0);
    }
    if (now - lastChCheck >= 250) {
      lastChCheck = now;
      uint8_t ch = leaf.channel();
      if (ch != lastCh) {
        if (lastCh) logi("Mesh: Wi-Fi channel %u -> %u", lastCh, ch);
        lastCh = ch;
      }
    }
  }

  // Motion hold. The hold can only stop: a zone-aware leaf that has no valid run_enable, or one under a
  // commanded hold, has its motor targets forced to zero in the 1 kHz control task. Nothing here arms,
  // drives or clears an emergency stop.
  const pm::LeafCore& core = leaf.core();
  bool held = false, timed = false;
  uint32_t until = now;
  if (zoneAware) {
    held = !enabled || !core.runEnabled(now);
    timed = enabled && core.hasPermit();
    until = core.permitUntilMs();
  }
  if (enabled && core.holdActive(now)) held = true;
  // The deadline lets the motor task end the permission itself if this loop stalls.
  motors::meshGate(held, timed, until);
  if (held != lastHeld) {
    lastHeld = held;
    logi(held ? "Mesh: motion held" : "Mesh: motion permitted");
  }
}

// One 2-D position of this vehicle from its spatial host (the Jetson), forwarded as POSITION_EST. The target is
// always this node, so the host cannot speak for another vehicle. Returns an error, or nullptr when the position
// was forwarded or dropped by the rate cap. Nothing here touches the motors or the hold.
static const char* forwardPose(JsonObjectConst c, uint32_t now) {
  if (!enabled) return "turn the mesh on first";
  if (!c["x"].is<int32_t>() || !c["y"].is<int32_t>() || !c["st"].is<uint8_t>()) return "pos needs x, y (mm) and st";
  uint8_t st = c["st"].as<uint8_t>();
  uint32_t age = c["age"] | 0u;
  if (st > 2) return "st must be 0 (lost), 1 (degraded) or 2 (valid)";
  if (age > POS_MAX_AGE_MS) {
    posDrop++;
    return "position too old";
  }
  if (posSeen && now - posLastMs < POS_MIN_GAP_MS) {
    posDrop++;
    return nullptr;
  }
  pm_pose_rec p;
  memset(&p, 0, sizeof p);
  p.target = TINK_MESH_NODE_ID;
  p.frame_id = (uint8_t)(c["f"] | 1u);  // registration version, as in the coordinator's configuration
  p.mode = 1;                           // MULTILAT_2D
  p.state = st;
  p.n_refs = (uint8_t)(c["n"] | 0u);
  p.ref_bitmap = (uint16_t)(c["rb"] | 0u);
  p.x_mm = c["x"].as<int32_t>();
  p.y_mm = c["y"].as<int32_t>();
  p.cov_xx = c["cxx"] | 0u;  // mm^2
  p.cov_yy = c["cyy"] | 0u;
  p.cov_xy = c["cxy"] | 0;
  p.age_us = age * 1000u;  // age at the host when it wrote the line
  p.age_unc_10us = (uint16_t)(TINK_MESH_POS_LINK_MS * 100u);
  p.estimator_id = TINK_MESH_NODE_ID;
  p.est_seq = (uint8_t)(c["seq"] | 0u);
  posSeen = true;
  posLastMs = now;
  if (leaf.sendPose(p)) posTx++;
  else posDrop++;
  return nullptr;
}

bool handle(JsonObjectConst c, JsonDocument& d) {
  const char* op = c["op"] | "status";
  uint32_t now = millis();
  if (!strcmp(op, "pos")) {  // no reply unless refused: positions arrive several times a second
    const char* e = forwardPose(c, now);
    if (!e) return false;
    d["t"] = "mesh";
    d["op"] = op;
    d["ok"] = false;
    d["msg"] = e;
    return true;
  }
  d["t"] = "mesh";
  d["op"] = op;
  const char* err = nullptr;
  if (!strcmp(op, "on")) {
    if (!enabled) enabled = startLeaf();
    if (!enabled) err = "ESP-NOW did not start";
  } else if (!strcmp(op, "off")) {
    if (zoneAware) err = "zone_off first: leaving the mesh while zone-aware would drop the hold";
    else if (enabled) {
      leaf.end();
      enabled = false;
    }
  } else if (!strcmp(op, "zone_on")) {
    if (!enabled) err = "turn the mesh on first";
    else zoneAware = true;
  } else if (!strcmp(op, "zone_off")) {
    zoneAware = false;
  } else if (!strcmp(op, "hold")) {
    if (!enabled) err = "turn the mesh on first";
    else leaf.core().commandHold(now, constrain((uint32_t)(c["ms"] | 5000), 1u, MAX_HOLD_MS));
  } else if (!strcmp(op, "release")) {
    leaf.core().clearHold();
  } else if (strcmp(op, "status")) {
    err = "op must be status, on, off, zone_on, zone_off, hold, release or pos";
  }
  d["ok"] = err == nullptr;
  if (err) d["msg"] = err;

  const pm::LeafCore& core = leaf.core();
  d["en"] = enabled;
  d["zone"] = zoneAware;
  d["node"] = TINK_MESH_NODE_ID;
  d["net"] = TINK_MESH_NET_ID;
  d["ch"] = enabled ? leaf.channel() : 0;
  d["permit"] = enabled && core.motionPermitted(now);
  d["held"] = lastHeld;
  if (enabled && core.hasStatus()) {
    const pm_zone_status& s = core.status();
    JsonObject z = d["zs"].to<JsonObject>();
    z["age"] = core.statusAgeMs(now);
    z["epoch"] = s.epoch;
    z["hb"] = s.hb_seq;
    z["state"] = s.zone_state;
    z["holder"] = s.holder;
    z["run"] = s.run_enable;
    z["lease_ms"] = s.lease_remaining_ms;
  }
  if (enabled) {
    const pm::LinkStats& ls = leaf.stats();
    const pm::Counters& k = core.counters();
    JsonObject n = d["cnt"].to<JsonObject>();
    n["rx"] = ls.rx_frames;
    n["status"] = k.status_rx;
    n["tx"] = ls.tx_ok;
    n["tx_err"] = ls.tx_err + ls.tx_cb_fail;
    n["drop_q"] = ls.rx_drop_full + ls.rx_oversize;
    n["dup"] = k.verdict[pm::RX_DUPLICATE];
    n["exp"] = k.verdict[pm::RX_EXPIRED];
    n["bad"] = k.verdict[pm::RX_BAD_FRAME] + k.verdict[pm::RX_BAD_PAYLOAD];
    n["pos"] = posTx;
    n["pos_drop"] = posDrop;
  }
  d["pos_age"] = posSeen ? (int32_t)(now - posLastMs) : -1;  // ms since the last forwarded position, -1 = none yet
  return true;
}

}  // namespace mesh

#endif  // TINK_PROXIMESH_MESH
