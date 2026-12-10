# ProxiMeshBridge (Arduino library)

IF-WIRE v2 codec and a minimal ESP-NOW **leaf client** for Arduino-ESP32 2.x (tested for compilation against
Arduino-ESP32 2.0.17 / ESP-IDF 4.4, C++11). It lets an existing Wi-Fi firmware, such as the UGV controller,
appear in the ProxiMesh mesh and read the coordinator's motion permission. It does not forward frames, does not
start Wi-Fi and does not touch actuators.

| File | Role |
|---|---|
| `src/pm_wire.[ch]` | The codec from `protocol/pm_wire`, vendored unchanged. `tools/sync_pm_wire.py` copies it; `--check` (also a CTest case) fails if the copy differs. |
| `src/pm_dedup.h` | Duplicate window per IF-WIRE 4.10: key `(origin, origin_epoch, seq)`, 64-frame bitmap, new epoch resets, 30 s idle expiry. |
| `src/pm_ring.h` | Single-producer single-consumer receive queue (8 slots of 250 B, drop-newest). |
| `src/pm_leaf_core.*` | Pure logic: frame validation, `run_enable` clock, GRANT tracking, frame building. No Arduino dependency. |
| `src/pm_espnow_leaf.*` | ESP-NOW glue (ESP32 only): broadcast peer, receive callback, send. |
| `examples/LeafMinimal` | Joins the mesh, sends HELLO, prints `run_enable`. |

## What the leaf does

- **Sends** HELLO (status: uptime, battery, fw version, current channel; CONTROL, 1 hop, 2000 ms) and
  POSITION_EST (pose; STATE, 4 hops, 500 ms) as broadcast frames with `hop_count = 0`. `buildZoneRequest` builds
  REQUEST for applications that want a lease.
- **Receives** ZONE_STATUS and GRANT. Every other valid frame is counted and ignored.
- **Drops** frames that fail the codec, have another `net_id`, carry our own `origin`, are addressed to another
  node (`dst` is neither 255 nor ours; 254 is the coordinator role), have `hop_count >= hop_limit`, have
  `age_ms >= lifetime_ms` or the saturated-age flag, or repeat `(origin, epoch, seq)`.
- **run_enable** follows IF-COORDINATION 4.13: at receipt, `expiry = receipt + T_ctl - (wire age + u)` with
  `u = 10 ms * hop_count` and `T_ctl = 500 ms`, shortened by the frame lifetime, on the local clock. It is
  fail-closed: no status, a status with `run_enable = 0`, or an expired window all read as "not permitted". A status
  older than one already applied (same epoch, lower `hb_seq`) can withdraw permission but never grant it.
- **GRANT** is accepted only for the single outstanding `req_id` registered with `expectGrant()`, once, and is
  timed from the first send of that request. A lease never grants motion permission; `run_enable` is separate.
- **Hold**: `commandHold(now, ms)` makes `motionPermitted()` false until it elapses or `clearHold()`.

## Wi-Fi channel

ESP-NOW has no channel of its own: it transmits and receives on the channel the Wi-Fi radio is on. The library
never calls `esp_wifi_set_channel`, `WiFi.mode`, `WiFi.begin` or any scan function. It registers the broadcast peer
with channel 0 ("current channel"), re-registers it on the right interface (STA, or soft-AP when the mode is AP
only) when the application changes Wi-Fi mode, and reads the channel with `esp_wifi_get_channel` for HELLO.

Consequence: **every ProxiMesh node must be set to the channel the host firmware's Wi-Fi is using.** For a station
that is the access point's channel; for a soft-AP it is the AP's configured channel (Arduino default 1). While the
host scans or reconnects, its radio leaves that channel and mesh traffic is lost for the duration; with a
zone-aware consumer `run_enable` lapses and the vehicle is held.

## Host tests

    cmake -S platform/arduino-bridge/test -B build/arduino-bridge
    cmake --build build/arduino-bridge
    ctest --test-dir build/arduino-bridge --output-on-failure

The tests cover the duplicate window (wrap, stale, epoch reset, expiry, table pressure), the ring queue, every
drop reason, the `run_enable` arithmetic (age, hops, lifetime, reordering, millisecond wrap), the coordinator
filter, GRANT handling and frame building. The ESP-NOW glue has no host test; it is compiled in the UGV firmware
and has not run on hardware.

## Using it from a firmware project

PlatformIO: copy the library with `python tools/export_lib.py <dir>/ProxiMeshBridge` and add `lib_extra_dirs = <dir>`.
Arduino IDE: copy `platform/arduino-bridge` into the sketchbook `libraries` folder.

## Limits

No forwarding, no neighbour or route handling, no encryption or peer unicast, no persisted epoch (the caller
supplies a fresh `origin_epoch` per boot), and no pose source: `sendPose` transmits what the application provides.
