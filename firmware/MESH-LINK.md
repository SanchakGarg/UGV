# ProxiMesh mesh link

Optional ESP-NOW link that makes the rover appear in a ProxiMesh mesh and lets the mesh coordinator hold it. It is
compiled only into extra PlatformIO environments. The default `glyph` environment does not contain it.

| Env | Mesh | Zone-aware at boot |
|---|---|---|
| `glyph` (default) | not compiled | no |
| `glyph_mesh` | on, announces itself | no (a `mesh` command turns it on) |
| `glyph_mesh_zone` | on | yes: held until the coordinator's `run_enable` arrives |
| `glyph_mesh_zone_bench` | same as `glyph_mesh_zone` | yes; for a spare bench board, see "Bench board" below |

Build and flash are the same as the default environment, for example `pio run -e glyph_mesh` and
`pio run -e glyph_mesh -t upload`; the image is `.pio/build/glyph_mesh/firmware.bin`. Set `TINK_MESH_NODE_ID`
(30 is the ID the ProxiMesh demonstration registers for the UGV), `TINK_MESH_NET_ID` (and optionally
`TINK_MESH_COORD_ID`) in `platformio.ini` to match the mesh.

### Bench board (`glyph_mesh_zone_bench`)

A spare Glyph used for testing must never look like the rover. This environment extends `glyph_mesh_zone` and forces the
hotspot name to `PM-UGV-Bench` and the hostname and mDNS name to `pm-ugv-bench` (`pm-ugv-bench.local`). The names are
forced after the saved settings are loaded (and after every settings change or reset), so an old saved config cannot
bring back `Tink` or `ugv.local`. They are set by the `TINK_BENCH_AP_SSID` and `TINK_BENCH_NAME` build flags; without
them, which is every other environment, the hook compiles to nothing.

The mesh node ID stays 30. The bench board stands in for the UGV only while the real UGV is off: never power both on
the same mesh at once, because two nodes with ID 30 would overwrite each other's status and position.

## What it does

- **Status.** Once a second it broadcasts a ProxiMesh HELLO frame: uptime, battery percentage, firmware version and the
  current Wi-Fi channel.
- **Position.** The rover does not know its own UWB position. The Jetson computes it from the Qorvo tag on one of its
  USB ports and sends it with `pos` (below); the mesh link forwards each one as a POSITION_EST frame.
- **Zone.** It receives the coordinator's ZONE_STATUS frames. `run_enable` is the rover's only motion permission; it
  lasts 500 ms from its creation at the coordinator, less the frame's age.
- **Hold.** When zone-aware is on and `run_enable` is absent, `0` or expired, or when a hold is commanded, every motor
  target is forced to zero. The mesh never arms, drives, clears an emergency stop or sends a motion command.

Control, over any link that accepts JSON (`{"t":"mesh","op":...}`): `status`, `on`, `off`, `zone_on`, `zone_off`,
`hold` (with `"ms"`, default 5000, at most 600000) and `release`. Settings are volatile and not saved. `off` is refused
while zone-aware is on, so leaving the mesh cannot drop the hold. `status` returns the channel, whether motion is
permitted or held, the last ZONE_STATUS, counters (including forwarded and dropped positions) and `pos_age`, the time
since the last forwarded position.

### Position from the Jetson (`pos`)

```
{"t":"mesh","op":"pos","f":1,"st":2,"x":1234,"y":-560,"cxx":900,"cyy":900,"cxy":0,"n":3,"rb":7,"age":12,"seq":5}
```

| Field | Meaning |
|---|---|
| `f` | Registration version (frame id); must match the coordinator's, default 1 |
| `st` | 0 lost, 1 degraded, 2 valid |
| `x`, `y` | Position in mm in the coordinator's frame |
| `cxx`, `cyy`, `cxy` | Covariance in mm² |
| `n`, `rb` | Number of UWB references used and their bitmap |
| `age` | ms since the ranges were acquired, when the Jetson wrote the line |
| `seq` | Sequence number 0-255 |

- The frame's target is always this rover's node ID: a position source cannot speak for another vehicle.
- No reply when forwarded, because positions arrive several times a second. Malformed positions, and positions older
  than 1 s, are refused with `{"t":"mesh","op":"pos","ok":false,"msg":...}`. More than 25 per second are dropped.
- `TINK_MESH_POS_LINK_MS` (default 10) is added to the frame's age uncertainty for the link from the Jetson.
- Nothing in `pos` touches the motors, the hold or the settings.

The ProxiMesh repository's `platform/ros2/proximesh_ros` package is the Jetson side. It uses the Glyph's USB-C port, a
separate JSON link, so the J6 UART to the Jetson's own software is not shared. While `jetson/teleop.py` or
`teleop_web.py` holds that port, run teleop with `--mesh-relay` and the package with `glyph_link:=relay`: teleop
then carries `pos` and `status` for it (see [`jetson/README.md`](../jetson/README.md)).

## Wi-Fi channel

ESP-NOW uses whatever channel the radio is on, and the rover's channel is not fixed: a joined network uses the
router's channel, the `Tink` hotspot uses channel 1 when it runs alone (the Arduino default; the code never sets one)
and follows the router's channel when both are up, and a scan makes the radio hop. The mesh code never selects a
channel, mode or scan. It reads the channel at runtime (`status` shows it, the log reports changes) and sends
HELLO with it. **Every ProxiMesh node must be set to the channel the rover is using.** While the rover scans or
reconnects, mesh frames are missed and a zone-aware rover is held until the status frames return.

## How the hold works

`mesh.cpp` publishes three values to the motor task through `motors::meshGate(hold, timed, until)`. The 1 kHz control
task holds when `hold` is set, or when `timed` is set and the millis() deadline `until` (the end of the current
`run_enable` window) has passed. A held step zeroes `target[]` in the same place the existing failsafe does, so the
existing ramp brings the duty down; the armed state, emergency stop, failsafe flag and telemetry are untouched. A
running probe is ended, and a new probe is refused. Because the deadline is checked in the motor task, a stalled main
loop cannot extend the permission. When permission returns, targets stay zero until the next drive command, as after
a failsafe.

The rover has no single "stop" function that covers this (`stop()` zeroes targets once, and the next drive command
sets them again), so the hold is a gate beside the failsafe in `step()`: three statements under
`#ifdef TINK_PROXIMESH_MESH` in `motors.cpp`, plus the setter.

## Regression evidence

Build: PlatformIO 6.x, espressif32 6.13.0 (Arduino-ESP32 2.0.17 / ESP-IDF 4.4.7), same machine and path, with
`__DATE__` and `__TIME__` pinned (`PLATFORMIO_BUILD_FLAGS`) because `infoDoc` embeds the build time.

| Build | Flash (bytes) | RAM (bytes) | SHA-256 of `firmware.bin` (first 16 hex) |
|---|---|---|---|
| `glyph` at upstream `030366f` (before) | 1,281,729 | 61,512 | `6cb61e95bed9f1dd` |
| `glyph` with this branch (after) | 1,281,729 | 61,512 | `9abdb5529871c16a`: differs from before, see below |
| `glyph_mesh` | 1,318,089 | 64,376 | `ce4b7c2edb9bc1a2` |
| `glyph_mesh_zone` | 1,318,113 | 64,368 | `8f3c9ebdc85261d9` |

The default image is not byte-identical, and the reason is understood. `firmware.bin` has the same length and differs
in 64 bytes only: the 32-byte `app_elf_sha256` field of the application descriptor and the 32-byte SHA-256 appended
to the image. Every loadable section is the same: `size -A` of the two ELF files agrees on every non-debug section,
and the only differences are a few bytes of `.debug_info` (the line tables of the edited files and the new, empty
`mesh.cpp` translation unit). The ELF hash changes with the debug data, and the image digest covers that hash. In the
default environment `mesh.cpp` compiles to an empty unit and each hook in `main.cpp`, `comms.cpp`, `motors.cpp` and
`motors.h` is inside `#ifdef TINK_PROXIMESH_MESH`.

Cost of compiling the mesh in: +36,360 B flash (65.2 % to 67.0 % of the 1,966,080 B slot) and +2,864 B static RAM.
All three environments build with no warnings.

The table above is for the branch before the `pos` command. With `pos` and node ID 30, checked the same way (both
`glyph` builds in the same path, date and time pinned): the default image is again 1,281,729 B flash and 61,512 B RAM,
the same length as upstream, and differs only in the ELF hash field, the image checksum byte and the appended digest
(65 bytes); all 834 non-debug ELF sections have the same sizes. `glyph_mesh_zone` is now 1,320,577 B flash (67.2 %)
and 64,384 B RAM: +38,848 B and +2,872 B over the default image.

On upstream `main` at `55da3de`, which adds the `ugv.local` name and 2a860e4 (a missing BNO055 or INA226 is searched
for 3 times, then left alone), checked the same way: the default image is 1,282,197 B flash and 61,520 B RAM, the same
as upstream's own build, and again differs from it only in those 65 bytes. The six loadable sections with contents are
byte-identical, and all 836 non-debug ELF sections have the same sizes and addresses. `glyph_mesh` is 1,321,001 B and
`glyph_mesh_zone` 1,321,025 B flash (67.2 %), both 64,384 B RAM: +38,828 B and +2,864 B over the default image.
`glyph`, `glyph_ota`, `glyph_mesh` and `glyph_mesh_zone` build with no warnings (espressif32 6.13.0).

### Function checklist

Default `glyph`: every item below is unaffected because the image has the same loadable content as before (above).

With the mesh compiled in (`glyph_mesh`), checked by reading the code and by the build. The bench runs below exercised
arm, drive, telemetry, the USB JSON link and the mesh on a bare Glyph S3; nothing has run on the controller board.

| Function | Why it is unaffected |
|---|---|
| Web UI, HTTP API, WebSocket | Not touched. The web server runs on core 0; the mesh runs on the main loop and the Wi-Fi task. |
| Drive, tank, motors, arm, disarm, estop, stop | Same code. The gate adds nothing unless a hold is requested; with `zone_off` and no hold, `meshHeld` is false in every step. |
| Motor failsafe, ramp, current sense, trips | Same code and order; the hold block is a separate `if` after the failsafe block. |
| Telemetry, JSON protocol, CLI, USB, UART J6, CAN, I2C | No change to parsing, queues or telemetry. One new JSON type, `mesh`, which was previously answered "Unknown command". |
| LEDs, Lua scripts | Not touched. The hold does not set the failsafe or estop flags that the LEDs follow. |
| Wi-Fi (STA, hotspot, scans, reconnect, mDNS) | No mode, channel, scan or connect call. ESP-NOW rides the existing radio. |
| OTA (web upload, espota) | `lockOut` path unchanged. `espota` blocks the main loop while it runs, which pauses the mesh loop; the motors are disarmed anyway. |
| Settings, flash writes | The mesh stores nothing in flash; its epoch comes from `esp_random()`. |
| BOOT button | Not touched. |

### Bench load runs (bare Glyph S3, dry run)

A Glyph S3 with no carrier board: no motor drivers and no sensors, so the I2C bus reports errors in every image. Each
run is 180 s with, at the same time: telemetry at 20 Hz, `ping` at 20 Hz and `drive` at 20 Hz (armed) on the USB JSON
link; about 100 mesh frames/s received (a ProxiMesh node injecting 50 position frames/s, its relays, and the
coordinator's heartbeats); no web client. Figures from the existing telemetry (`sys.ctl.*`, `sys.hz`, `sys.heap`) and
`ping` round trips seen from the host. These runs used images built on `030366f` and have not been repeated on
`55da3de`, where a bare Glyph stops probing for its missing sensors after 3 tries, so its I2C errors stop too.

First, one run each: upstream `glyph` and the mesh image before `pos`. Both held 1000 Hz with no failsafe; longest gap
between motor steps 1715 µs (upstream) and 1635 µs (mesh), 99th percentile 1662 and 1631 µs; main loop about 420 Hz in
both; free heap 185,648 B and 182,884 B (the mesh's static RAM).

Then the mesh image with `pos`, six runs alternating without and with positions at 5 Hz on the same USB link:

| Measure (per run) | Without `pos` | With `pos` at 5 Hz |
|---|---|---|
| Motor task rate | 1000-1001 Hz | 1000-1001 Hz |
| Gap between motor steps, 99th percentile | 1879, 1722, 1830 µs | 1937, 1866, 1839 µs |
| Gap between motor steps, longest | 1925, 1754, 2111 µs | 2151, 1923, 1890 µs |
| Longest motor step, median of the 1 s windows | 1301, 1274, 1296 µs | 1348, 1352, 1361 µs |
| Main loop rate, median | 418, 418, 410 Hz | 398, 400, 399 Hz |
| `ping` round trip, 99th percentile | 7.1-7.2 ms | 7.0-7.3 ms |
| Failsafe or emergency stop | none | none |

Reading: positions at 5 Hz cost the main loop about 4.5 % of its rate and lengthen the typical motor step by about
50 µs, consistently. The worst gaps between motor steps vary from run to run by more than any difference between the
two cases, and gaps just over 2 ms occur in both. The runs after the first two were slower overall, in every case, for
a reason not found. A bare Glyph is not the controller: the acceptance runs belong on the controller with its sensors.

Residual risks, unmeasured: web latency under a mesh flood (no web client in these runs), whether ESP-NOW keeps working
across the net.cpp mode changes (the peer is re-registered within 100 ms), and the hold switching under load. The
no-regression gate on the controller (R2 to R6) is still to be run with the maintainer.

## Library

`mesh_lib/ProxiMeshBridge` is a copy of the ProxiMesh `platform/arduino-bridge` library (codec, frame validation,
duplicate suppression, ESP-NOW transport). It is not edited here; refresh it from that repository.
