# ProxiMesh mesh link

Optional ESP-NOW link that makes the rover appear in a ProxiMesh mesh and lets the mesh coordinator hold it. It is
compiled only into two extra PlatformIO environments. The default `glyph` environment does not contain it.

| Env | Mesh | Zone-aware at boot |
|---|---|---|
| `glyph` (default) | not compiled | no |
| `glyph_mesh` | on, announces itself | no (a `mesh` command turns it on) |
| `glyph_mesh_zone` | on | yes: held until the coordinator's `run_enable` arrives |

Build and flash are the same as the default environment, for example `pio run -e glyph_mesh` and
`pio run -e glyph_mesh -t upload`; the image is `.pio/build/glyph_mesh/firmware.bin`. Set `TINK_MESH_NODE_ID`,
`TINK_MESH_NET_ID` (and optionally `TINK_MESH_COORD_ID`) in `platformio.ini` to match the mesh.

## What it does

- **Status.** Once a second it broadcasts a ProxiMesh HELLO frame: uptime, battery percentage, firmware version and the
  current Wi-Fi channel. It can also send a pose frame; nothing on the rover knows its UWB position, so none is sent
  until a source (the Jetson) provides one.
- **Zone.** It receives the coordinator's ZONE_STATUS frames. `run_enable` is the rover's only motion permission; it
  lasts 500 ms from its creation at the coordinator, less the frame's age.
- **Hold.** When zone-aware is on and `run_enable` is absent, `0` or expired, or when a hold is commanded, every motor
  target is forced to zero. The mesh never arms, drives, clears an emergency stop or sends a motion command.

Control, over any link that accepts JSON (`{"t":"mesh","op":...}`): `status`, `on`, `off`, `zone_on`, `zone_off`,
`hold` (with `"ms"`, default 5000, at most 600000) and `release`. Settings are volatile and not saved. `off` is refused
while zone-aware is on, so leaving the mesh cannot drop the hold. `status` returns the channel, whether motion is
permitted or held, the last ZONE_STATUS and counters.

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

### Function checklist

Default `glyph`: every item below is unaffected because the image has the same loadable content as before (above).

With the mesh compiled in (`glyph_mesh`), checked by reading the code and by the build; none of it has run on hardware.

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

Residual risks, unmeasured: heap use of the ESP-NOW stack, Wi-Fi task load under a heavy mesh flood (web latency on
core 0), the 1 kHz loop timing with the mesh running (`sys.ctl.*` in telemetry shows it), and whether ESP-NOW keeps
working across the net.cpp mode changes (the peer is re-registered within 100 ms). The no-regression gate on the
controller (R2 to R6) is still to be run with the maintainer.

## Library

`mesh_lib/ProxiMeshBridge` is a copy of the ProxiMesh `platform/arduino-bridge` library (codec, frame validation,
duplicate suppression, ESP-NOW transport). It is not edited here; refresh it from that repository.
