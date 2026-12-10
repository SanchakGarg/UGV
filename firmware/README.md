# Tink firmware

PlatformIO firmware for the **UGV Controller, Glyph S3** board
([`circuits/UGV_Controller_Glyph`](../circuits/UGV_Controller_Glyph)). It drives the four BTS7960 motor drivers,
reads the BNO055 IMU and the INA226 power monitor, runs the NeoPixel strips, and serves a web interface for
driving and setting up the rover.

- **One protocol, many links.** Newline-delimited JSON (and a text command line) works the same over Wi-Fi
  (WebSocket), the Glyph's USB-C, and a UART on the expansion port. CAN and I2C get a compact binary version.
- **Web interface on the board.** Open the rover's address in a browser to see motor current, H-bridge state,
  battery, a 3D view of the IMU orientation, and to drive it with a touch pad, the keyboard or a gamepad.
- **Wi-Fi with a fallback.** It joins `HomeHub` by default. If no saved network is in range it hosts its own open
  network called `Tink`. You can scan for and join other networks from the interface.
- **USB without Wi-Fi.** The same interface can connect over USB (Web Serial) instead of an IP address.

## Contents

- [Build and flash](#build-and-flash)
- [Connecting to the rover](#connecting-to-the-rover)
- [The BOOT button](#the-boot-button)
- [The web interface](#the-web-interface)
- [Safety](#safety)
- [Expansion port J6](#expansion-port-j6)
- [JSON protocol](#json-protocol)
- [Text commands (CLI)](#text-commands-cli)
- [HTTP API](#http-api)
- [CAN protocol](#can-protocol)
- [I2C slave protocol](#i2c-slave-protocol)
- [Settings](#settings)
- [Calibration](#calibration)
- [LEDs](#leds)
- [Code blocks (Lua)](#code-blocks-lua)
- [Working on the interface without hardware](#working-on-the-interface-without-hardware)
- [Docker](#docker)
- [How it runs: tasks and timing](#how-it-runs-tasks-and-timing)
- [Code layout](#code-layout)
- [Not yet tested on hardware](#not-yet-tested-on-hardware)

## Build and flash

You need [PlatformIO](https://platformio.org) (the VS Code extension or `pip install platformio`).

```sh
cd firmware
pio run                     # build
pio run -t upload           # build and flash over the Glyph's USB-C
pio device monitor          # serial console, 115200
```

- **The web interface is part of the firmware.** Before every build, `tools/embed_web.py` gzips `web/` into
  `src/web_assets.h`. Flashing the firmware also updates the interface; there's no separate filesystem upload.
- **Flash layout:** 4 MB with `min_spiffs.csv` (1.9 MB app slots), so it boots on 4 MB and 8 MB Glyph modules. The
  build uses about 66 % of the slot.
- **If the upload can't find the board:** hold BOOT, tap RESET, release BOOT, then upload again. That puts the
  ESP32-S3 into its ROM download mode. Tap RESET once more afterwards to start the new firmware.
- **USB is the native USB-Serial/JTAG** (`ARDUINO_USB_CDC_ON_BOOT=1`). UART0 (GPIO43/44) drives M4, so don't use it
  as a console.

### ProxiMesh mesh link (optional)

`pio run -e glyph_mesh` builds a variant that joins a ProxiMesh ESP-NOW mesh and can hold the rover on the mesh coordinator's
command. The default build does not contain it; see [MESH-LINK.md](MESH-LINK.md).

### Over Wi-Fi (OTA)

Once the board runs this firmware and is on your network (or you're on its hotspot), it can be updated without the
cable. Either:

```sh
pio run -e glyph_ota -t upload                              # espota to ugv.local
pio run -e glyph_ota -t upload --upload-port 192.168.1.42   # if mDNS doesn't resolve
```

or build with `pio run` and, on the interface's **System** page, choose `.pio/build/glyph/firmware.bin` under
*Firmware update*. The same upload works from a script:

```sh
curl -F firmware=@.pio/build/glyph/firmware.bin http://ugv.local/api/ota
```

- **The motors are disarmed** when an update starts, and arming and probes are refused until it finishes. The rover
  restarts into the new firmware, disarmed as always.
- **A failed or cut-off upload changes nothing:** the new image goes to the other app slot and is only switched to
  once it's complete and its checksum matches. The old firmware keeps running and the motors can be armed again.
- **No password:** anyone who can open the interface can flash the board, the same as driving it. Keep the rover on
  a network you trust, and give the hotspot a password (`wifi.ap_pass`).
- The firmware must be built for this board (`env:glyph`); the update refuses files that aren't ESP32 images.

## Connecting to the rover

### Wi-Fi

At power-up the board:

1. Scans, then tries its saved networks, strongest signal first. The default list holds `HomeHub` (set in
   `setDefaults()` in `src/config.cpp`). Each attempt gives up after 12 s, or after 3 s on a wrong password or a
   missing network.
2. If none of them joins, it hosts its own network, **`Tink`**, open by default. Join it and open
   **http://192.168.4.1**. Phones usually pop the interface up on their own (captive portal).
3. While it hosts `Tink`, it looks for its saved networks again every minute, as long as nobody is connected to the
   hotspot.

On a network, the board is at **http://ugv.local** (mDNS; the name follows the `name` setting). The USB console
also prints the address:

```
[i] Joined "HomeHub": http://192.168.1.42 or http://ugv.local
```

Some Android phones don't resolve `.local` names: use the IP address there. The **Network** page shows it too.

- **Joining another network:** Network page, then **Scan**, pick a network, enter the password, **Join**. A network
  is saved only after it actually joins, so a wrong password is never stored. Up to 8 networks are kept, most
  recently joined first. **Forget** removes one.
- **Joining from the hotspot:** after it joins, the board keeps `Tink` up until nobody has been on it for 20 s, so the
  page has time to show you the new address.
- **Lost connection:** it reconnects on its own. After 15 s without the network it scans again, and falls back to
  the hotspot if nothing is in range.
- **Hotspot name and password:** Network page, *Hotspot and name*. An empty password means an open network; WPA2
  needs at least 8 characters.
- **Passwords stay on the board.** They're stored in NVS and never sent to a client; the interface only sees whether
  a network has one.

### USB (no Wi-Fi needed)

Plug the Glyph's USB-C into a computer and open the interface **from a file or localhost**, in Chrome or Edge:

```sh
open firmware/web/index.html                # macOS; or double-click it
# or serve it:  python3 -m http.server -d firmware/web 8000  and open http://localhost:8000
```

In the connect dialog, under **USB cable**, press **Choose serial port** and pick the board. Browsers only allow Web Serial on secure pages,
so this doesn't work from the page the rover serves over plain `http://`. The same local page also connects over
Wi-Fi: type the rover's address (`ugv.local`, an IP, or `192.168.4.1`) into the connect dialog.

### From your own code

Any of the links take the same JSON. Over USB with Python:

```python
import json, serial  # pip install pyserial

s = serial.Serial("/dev/cu.usbmodem1101", 115200, timeout=1)  # COMx on Windows, /dev/ttyACM0 on Linux
s.write(b'{"t":"hello","stream":10}\n')                        # telemetry at 10 Hz
s.write(b'{"t":"arm"}\n')
s.write(b'{"t":"drive","y":0.3,"x":0}\n')                      # repeat at least every 0.5 s to keep moving
for line in s:
    m = json.loads(line)
    if m["t"] == "tel":
        print(m["pw"].get("v"), "V", m["m"]["a"], "A")
```

Over Wi-Fi, open a WebSocket to `ws://ugv.local/ws` and send the same objects, one per message.

## The BOOT button

The BOOT button (GPIO0) does three things while the firmware runs:

| Gesture | What happens |
|---|---|
| Tap RESET, then press BOOT within 2 s (LEDs show white) | Hosts the `Tink` network instead of joining Wi-Fi. If nobody joins it, the board goes back to its saved networks after a minute |
| Hold BOOT for 3 s, any time | Hosts `Tink` as well. If the board is on a network it stays on it, and the hotspot stays up for at least 10 minutes |
| Short press (under 1 s) | Emergency stop |

Holding BOOT *while* you reset or power up starts the ESP32-S3's ROM download mode, where no firmware runs. That's
why the setup gesture is "reset first, then press". You can also start the hotspot from the Network page, the CLI
(`wifi hotspot`) or JSON (`{"t":"ap"}`).

## The web interface

Five pages. Settings that are rarely touched stay hidden until you switch on **Show advanced settings** on the Setup
page.

| Page | What's on it |
|---|---|
| **Drive** (start page) | Teleoperation. Four control styles: **Arrows** (the default), **Joystick**, **Two sticks** and **Tank**. Speed presets (Slow / Normal / Fast) and a fine slider; the wheel outputs live |
| **Status** | The rover at a glance: each motor's duty, current and H-bridge state at its wheel, the rover in 3D (live IMU), battery, who is driving, links, tiles for the [sensors code block](#code-blocks-lua). IMU and power graphs fold out |
| **Lights** | NeoPixel effect (including **Custom**, drawn by the [lights code block](#code-blocks-lua)), colour, brightness, the controls your lights script declares; strip lengths and eye wiring under *Strip setup* |
| **Code** | The two code blocks: an editor for the lights script and the sensors script, examples, Save and run / Stop, errors with their line |
| **Setup** | Folding sections. *Motors and wheels*: one card per motor with the wheel picker, test slider, wiring check, enable, reverse; driving limits. *Sensors*: BNO055 calibration and mounting, INA226, I2C scan. *Ports and control*: who may drive, J6 mode, GPIO35, CAN monitor. *Wi-Fi*. *System*: board details, console and CLI, restart, erase, firmware update |

Old links (`#overview`, `#motors`, `#sensors`, ...) still work and open the matching page or Setup section.

**Driving**

- **Arm:** press and hold the arm button in the header for 0.7 s. Tap it again to disarm.
- **Stop:** the red **STOP** button, **Space**, or the gamepad's **B** / circle. All of them latch an emergency stop that
  stays until you arm again.
- **Arrows:** hold the on-screen arrows. Up/down (left hand) drive forward and back, left/right (right hand) turn; press
  one of each together to drive in an arc. Keys light up the matching arrow.
- **Joystick:** one stick, drag it in any direction.
- **Two sticks:** the left stick only moves up/down (forward and back), the right one only left/right (turn).
- **Tank:** two up/down sticks, one per side.
- **Keys:** W A S D or the arrow keys. Hold **Shift** for half speed. In tank mode, W/S drive the left side and the
  up/down arrows the right side.
- **Gamepad:** left stick throttle, right stick turn (or the left stick alone). In tank mode, one stick per side.
- **Speed limit:** the slider on the Drive page scales everything you send. It's kept in the browser. The board's own
  cap is `ctrl.max` (Setup › Motors and wheels).
- The page sends commands at 20 Hz while you drive and stops sending when you let go. The board stops the motors on
  its own if commands stop arriving (see [Safety](#safety)).

Every open interface shows the same settings: a change made on one is pushed to all of them.

## Safety

- **Disarmed at power-up.** R2 holds `MOTOR_EN` (GPIO8) low while the ESP32 boots, and the firmware keeps it low
  until you arm. GPIO43 toggles with the boot log while the drivers are still disabled.
- **Failsafe:** while armed, if no drive command arrives for `ctrl.timeout` ms (500 by default), every motor is
  brought to zero. The board stays armed and the status LEDs blink amber. Anything that drives the rover has to
  repeat its command faster than that.
- **Ramp:** duty changes by at most `ctrl.ramp` per second (4 = zero to full in 250 ms).
- **Over-current:** a motor above `mot.trip` amps (25 A) for 150 ms triggers an emergency stop, with the motor and
  current as the reason.
- **Emergency stop:** cuts every output, pulls `MOTOR_EN` low and stays latched until someone arms. The reason is
  shown in the interface and in `status`.
- **Who may drive:** `ctrl.src` limits motion commands to one link (`web`, `usb`, `uart`, `can` or `i2c`; `any` by
  default). Stop and disarm are always accepted from every link. HTTP counts as `web`.
- **Driver state per motor:** `off` (disabled in settings), `idle`, `running`, `no load` (duty of 25 % or more but
  under 0.1 A for 500 ms, so the motor is probably unplugged), `FAULT` (the BTS7960's IS pin reports a latched fault)
  and `probing`.
- **Probe** sends one motor a 25 % pulse for 300 ms and reports whether it drew current. It works while disarmed and
  briefly enables the drivers, so **lift the wheels** first. It refuses while the motors are moving or an emergency
  stop is latched.

## Expansion port J6

| J6 pin | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| Signal | 5V | 3V3 | GND | SDA | SCL | CAN_TX (GPIO17) | CAN_RX (GPIO18) | GPIO35 |

Pins 4 and 5 are the board's own I2C bus (the ESP32 is the master there, with the BNO055 and INA226). Pins 6 and 7
are a general-purpose port that you switch between four modes, from the Ports page, the CLI (`port ...`) or JSON
(`{"t":"cfg","set":{"port":{"mode":"can"}}}`):

| Mode | Pin 6 (GPIO17) | Pin 7 (GPIO18) | What it speaks |
|---|---|---|---|
| `uart` (default) | TX | RX | The JSON protocol and the text CLI, 115200 8N1 by default |
| `can` | TX to transceiver | RX from transceiver | [CAN protocol](#can-protocol), plus a monitor and sender in the interface |
| `i2c` | SDA | SCL | [I2C slave](#i2c-slave-protocol) at 0x42, for an external master |
| `off` | input | input | Nothing |

- **3.3 V logic** on every pin. For CAN add a 3.3 V transceiver such as an **SN65HVD230**; a TJA1050 module puts 5 V
  on RX. Without a transceiver the port shows "errors (no transceiver?)".
- **UART** is the simplest link to a companion computer: J6 pin 6 to its RX, pin 7 to its TX, and GND. On a Jetson
  Orin Nano that's pins 8 (TX) and 10 (RX) of the 40-pin header.
- **Switching over the UART itself works:** `port can 500` replies on the UART first, then the port changes. To come
  back, use USB or Wi-Fi.
- **The I2C slave** needs pull-ups on the external bus (4.7k to 3.3 V) if the master doesn't provide them.
- **The setting is saved** and the port comes up in the same mode after a reboot.

**GPIO35** (J6 pin 8) can be an input with a pull-up (its level shows in telemetry as `io`) or an output you set from
the Ports page, `io 0` / `io 1`, or `{"t":"io","v":1}`.

## JSON protocol

One JSON object per line (per message on the WebSocket). Every object has a `t` (type).

**Links.** USB and UART start in text mode, for a person on a terminal. The first line that starts with `{` switches
that link to JSON: from then on replies, the log and setting changes arrive as JSON. Send `hello` to start telemetry.
A plain text line switches the link back to text. The WebSocket is always JSON.

### Commands

| Command | Fields | Reply |
|---|---|---|
| `hello` | `stream`: telemetry Hz, 0-50 (default 20) | `info`, then the recent log and telemetry |
| `stream` | `hz`: 0-50 | `ack` |
| `ping` | `id`: anything | `pong` with the same `id` |
| `arm` | | `ack`. Also clears an emergency stop |
| `disarm` | | `ack` |
| `stop` | | none. Sets every motor's target to zero, stays armed |
| `estop` | | `ack` |
| `drive` | `y`: throttle, `x`: turn, each -1..1 | none. Arcade mix to left and right sides |
| `tank` | `l`, `r`: -1..1 | none |
| `motors` | `d`: `[m1, m2, m3, m4]`, each -1..1 | none |
| `probe` | `m`: motor 0-3 | `probe` when done, or a failed `ack` |
| `cfg` | | `cfg` with all settings |
| `cfg` | `set`: partial settings object | `cfg`, sent to every link |
| `wifi_scan` | | `ack`, then `wifi_scan` |
| `wifi_connect` | `ssid`, `pass` (empty for a saved network) | `ack`; the result arrives in the log |
| `wifi_forget` | `ssid` | `cfg` |
| `ap` | | `ack`. Hosts the hotspot |
| `i2c_scan` | | `i2c_scan` |
| `can_send` | `id`, `ext` (29-bit, default false), `data`: `"01 02 0A"` or `[1, 2, 10]` | `ack` |
| `io` | `v`: 0 or 1 | `ack` |
| `imu` | `op`: `save`, `clear` or `reset` | `ack` |
| `reboot` | | `ack`, restarts |
| `factory` | | `ack`, erases settings and IMU calibration, restarts |
| `cli` | `line`: a [text command](#text-commands-cli) | `cli` with `out`, the text it printed |
| `rec` | `v`: `toggle` (default), `start` or `stop` | `ack`. Passed on to the recording computer as `host_cmd`; refused if none is connected |
| `nav` | `v`: `toggle` (default), `start`, `stop`, `home`, `clear` or `goto` with `x` (m ahead) and/or `y` (m left) | `ack`. The computer's navigation, passed on as `host_cmd` like `rec` |
| `host` | from the computer on USB / UART: its status, any fields (see below) | none |

Motion commands (`arm`, `drive`, `tank`, `motors`, `probe`) from a link that `ctrl.src` doesn't allow get a failed
`ack` (at most once a second) and are ignored.

### Messages from the board

| `t` | Contents |
|---|---|
| `info` | `fw`, `board`, `chip`, `rev`, `mac`, `flash`, `built`, `link`, `cfg` |
| `tel` | Telemetry, below |
| `cfg` | `cfg`: all settings ([Settings](#settings)) |
| `ack` | `of`: the command, `ok`, and `msg` when there's something to say |
| `log` | `l`: `i`, `w` or `e`; `ms`: uptime; `msg` |
| `probe` | `m`, `ok`, `amps` (peak) |
| `wifi_scan` | `nets`: `[{ssid, rssi, ch, lock, saved}]`, strongest first |
| `i2c_scan` | `found`: 7-bit addresses on the board's I2C bus |
| `can` | `f`: `[{id, x, tx, d}]`, frames seen or sent on the CAN port (`x` 29-bit, `tx` sent by us, `d` hex) |
| `pong`, `cli` | See above |
| `host_cmd` | To the recording computer only: `k`: `rec` or `nav`, `v` as sent, `from`: the link that asked (`script` for a code block), and `x` / `y` when given |

**Recording computer.** A computer on USB or the J6 UART that records the camera (the Jetson's
`teleop_web.py`) sends `{"t":"host", ...}` about twice a second. While it keeps doing so (within 3 s), telemetry
carries its status as `host` (plus `age`, ms), and the web page shows a record button in the top bar. Pressing it
sends `rec`, which the board passes on as `host_cmd`. `teleop_web.py` sends `rec` (recording), `pend` (waiting
for the camera), `secs`, `cam` (`off`, `rest`, `start`, `on`, `err`), `depth`, `msg`, `file` and `nav`
(`st`: `off`, `starting`, `mapping`, `planning`, `driving`, `blocked`, `lost`, `waiting` or `arrived`; `d`: metres to
the goal; `why`). When `nav` is there, a **Nav** chip sits next to the record button: tapping it sends `nav`
(start / stop), and it shows what navigation is doing (*mapping*, *driving · 3.2 m to go*, *blocked*...). Goals are
set by tapping the map on the Jetson's page, or with `nav` `goto` / `home` (from a code block, for example). See
`jetson/README.md`, *Navigation*.

### Telemetry

```jsonc
{
  "t": "tel", "up": 81234,                // ms since boot
  "arm": true, "es": false,               // armed; emergency stop (then "why" holds the reason)
  "fs": false,                            // failsafe: armed but no recent command
  "src": "web", "lock": "any",            // link that last drove, and who may drive
  "m": {
    "t": [0.4, 0.4, 0.4, 0.4],            // targets, -1..1
    "d": [0.38, 0.38, 0.38, 0.38],        // duty actually applied (after ramp and cap)
    "a": [2.1, 2.3, 1.9, 2.2],            // current, A
    "v": [0.073, 0.08, 0.066, 0.076],     // IS voltage at the ADC, V
    "s": [2, 2, 2, 2]                     // 0 off, 1 idle, 2 running, 3 no load, 4 fault, 5 probing
  },
  "imu": {
    "ok": true,
    "q": [0.99, 0.01, -0.02, 0.1],        // quaternion w, x, y, z
    "e": [11.5, 0.8, -1.9],               // heading, roll, pitch, degrees
    "g": [0.1, -0.3, 0.0],                // gyro, deg/s
    "a": [0.2, 0.3, 9.8],                 // acceleration, m/s²
    "l": [0.01, 0.02, 0.0],               // linear acceleration (gravity removed), m/s²
    "m": [21.4, -4.1, -40.2],             // magnetic field, µT
    "cal": [3, 3, 2, 3],                  // calibration 0-3: system, gyro, accel, mag
    "tc": 31, "hz": 50, "addr": 40,       // temperature °C, read rate, I2C address
    "cs": true                            // a saved calibration exists
  },
  "pw": { "ok": true, "v": 11.82, "a": 8.9, "w": 105.2, "wh": 1.3, "ah": 0.11, "pct": 71 },
  "net": { "state": "online", "ssid": "HomeHub", "ip": "192.168.1.42", "rssi": -58, "host": "ugv.local" },
  "port": { "mode": "uart", "st": "UART 115200 baud", "rx": 120, "tx": 5400, "err": 0 },
  "io": -1,                               // GPIO35 level, -1 when unused
  "sys": {
    "heap": 201344, "ct": 41.5, "ws": 1,  // free heap, chip °C, web clients
    "hz": 998, "gap": 3,                  // main loop rate, and its longest gap in the last second (ms)
    "ctl": { "hz": 1000, "max": 140, "gap": 1060 }  // motor task: steps/s, longest step (µs), longest gap (µs)
  }
}
```

`net` also carries `ap`, `apip` and `cl` (clients) while the hotspot is up; `state` is one of `idle`, `scanning`,
`connecting`, `online` or `hotspot`.

A telemetry line is about 1.2 kB. At 115200 baud that's roughly 100 ms on the UART, so ask for 5 Hz or less there,
or raise `port.baud`. Lines that don't fit the transmit buffer are dropped (counted in `port.err`) rather than
slowing the control loop.

## Text commands (CLI)

On the USB console, the UART, or the console on the System page. Type `help` for this list.

```
status                     what the rover is doing
arm | disarm | stop | estop
drive <throttle> <turn>    -1..1 each, arcade mix
tank <left> <right>        -1..1 each
motor <1-4> <duty>         one motor, -1..1
probe <1-4>                pulse a motor and check it draws current
port [off|uart|can|i2c] [baud|kbit/s|addr]
                           expansion port J6 (GPIO17/18)
source [any|web|usb|uart|can|i2c]   who may drive
io [in|out|off|0|1]        spare GPIO35
wifi                       network status
wifi scan | wifi join <ssid> [password] | wifi forget <ssid> | wifi hotspot
i2c scan | can send <id-hex> <data-hex>
imu save | imu clear | imu reset
get                        all settings as JSON
set <json>                 e.g. set {"mot":{"freq":15000}}
stream <hz>                JSON telemetry on this link (0 = off)
reboot | factory
```

Put names with spaces in quotes: `wifi join "My Network" secret123`. `drive`, `tank` and `motor` are subject to the
failsafe like everything else, so the motors stop 0.5 s after the last command unless you raise `ctrl.timeout`.

## HTTP API

For scripts and `curl`. CORS is open (`Access-Control-Allow-Origin: *`).

```sh
curl http://ugv.local/api/state                                  # latest telemetry (same as "tel")
curl -X POST http://ugv.local/api/cmd -d '{"t":"estop"}'         # one JSON command, answers 202
curl -X POST http://ugv.local/api/cmd -d '{"t":"cfg","set":{"led":{"fx":"rainbow"}}}'
```

`POST /api/ota` takes a firmware `.bin` as a multipart upload (see [Over Wi-Fi (OTA)](#over-wi-fi-ota)) and answers
`{"ok":true}` before restarting, or `{"ok":false,"error":"..."}`.

Replies to POSTed commands aren't returned; read `/api/state`, or use the WebSocket if you need them.

## CAN protocol

Standard 11-bit IDs. Values are little-endian 16-bit integers. Motion values run -1000..1000 for -100..100 %.

**Commands to the rover** (base `port.can_cmd`, 0x100 by default):

| ID | Data | Meaning |
|---|---|---|
| 0x101 | throttle (int16), turn (int16) | Drive, arcade mix |
| 0x102 | left (int16), right (int16) | Tank |
| 0x103 | M1, M2, M3, M4 (int16 each) | Each motor directly |
| 0x104 | one byte: 0 stop, 1 arm, 2 disarm, 3 emergency stop | Command |

Send motion frames faster than the failsafe timeout (every 100 ms is comfortable). Arm with `0x104 [01]` first.

**Telemetry from the rover** (base `port.can_tel`, 0x180 by default). Four frames, `port.tel_hz` sets per second
(10 by default, 0 turns it off):

| ID | Bytes 0-1 | Bytes 2-3 | Bytes 4-5 | Bytes 6-7 |
|---|---|---|---|---|
| 0x180 | status flags, 0 | battery mV (uint16) | battery current, 10 mA (int16) | uptime, s (uint16) |
| 0x181 | M1 current, 10 mA | M2 current | M3 current | M4 current |
| 0x182 | M1 duty, -1000..1000 | M2 duty | M3 duty | M4 duty |
| 0x183 | heading, 0.01° (uint16) | roll, 0.01° (int16) | pitch, 0.01° (int16) | calibration byte, 0 |

- **Status flags:** bit 0 armed, bit 1 emergency stop, bit 2 failsafe, bit 3 IMU present, bit 4 power monitor
  present.
- **Calibration byte:** system in bits 7-6, gyro 5-4, accel 3-2, mag 1-0 (each 0-3).

Example with SocketCAN on a Linux machine: `cansend can0 104#01` arms, then `cansend can0 101#F4010000` drives at
50 % straight ahead (0x01F4 = 500).

## I2C slave protocol

In `i2c` mode the board is a slave at `port.i2c_addr` (0x42) on J6 pins 6 (SDA) and 7 (SCL). Run the master at
100 kHz.

**Write** an op byte followed by its payload (same values as CAN):

| Op | Payload | Meaning |
|---|---|---|
| 1 | throttle, turn (int16 LE each) | Drive |
| 2 | left, right | Tank |
| 3 | M1, M2, M3, M4 | Each motor |
| 4 | one byte: 0 stop, 1 arm, 2 disarm, 3 emergency stop | Command |

**Read** 20 bytes of status, refreshed every 50 ms:

| Bytes | Contents |
|---|---|
| 0 | Status flags (as on CAN) |
| 1 | 0 |
| 2-3 | Battery mV (uint16) |
| 4-5 | Battery current, 10 mA (int16) |
| 6-7 | Heading, 0.01° (uint16) |
| 8-9 / 10-11 | Roll / pitch, 0.01° (int16) |
| 12-19 | M1-M4 current, 10 mA (int16 each) |

```cpp
// From another Arduino: arm, then drive forward at 50 %
void send(uint8_t op, int16_t a, int16_t b) {
  Wire.beginTransmission(0x42);
  Wire.write(op);
  Wire.write(a & 0xFF); Wire.write(a >> 8);
  Wire.write(b & 0xFF); Wire.write(b >> 8);
  Wire.endTransmission();
}
Wire.beginTransmission(0x42); Wire.write(4); Wire.write(1); Wire.endTransmission();  // arm
send(1, 500, 0);  // repeat faster than the failsafe timeout
```

## Settings

All settings live in one JSON document in NVS and survive reboots and firmware updates. `factory` (or **Erase
settings** on the System page) puts them back to these defaults and also clears the saved networks and the IMU
calibration. Change any of them with `{"t":"cfg","set":{...}}` or
`set {...}`; you only need to send the keys you change.

| Key | Default | Meaning |
|---|---|---|
| `name` | `UGV` | Host name: the board answers at `<name>.local` (`ugv.local`) |
| `wifi.nets` | `HomeHub` | Saved networks (read-only here; use `wifi_connect` / `wifi_forget`) |
| `wifi.ap_ssid` | `Tink` | Hotspot name |
| `wifi.ap_pass` | empty (open) | Hotspot password, 8+ characters. Write-only; `ap_lock` says whether one is set |
| `wifi.timeout` | 12 | Seconds per attempt to join a network (4-60) |
| `ctrl.src` | `any` | Who may drive: `any`, `web`, `usb`, `uart`, `can`, `i2c` |
| `ctrl.timeout` | 500 | Failsafe, ms without a command before the motors stop (100-5000) |
| `ctrl.max` | 1.0 | Duty cap for every motor (0.05-1) |
| `ctrl.ramp` | 4 | Duty change per second (0.2-50) |
| `ctrl.turn` | 0.7 | How hard "turn" pulls the sides apart in arcade mode (0.1-1) |
| `mot.freq` | 20000 | PWM frequency, Hz (1000-25000) |
| `mot.inv` | `[false, false, false, false]` | Reverse a motor |
| `mot.pos` | `[0, 1, 2, 3]` | Wheel each motor drives: 0 front left, 1 front right, 2 rear left, 3 rear right. Left wheels follow the left side of a drive or tank command, right wheels the right side. The older `mot.side` (0 left, 1 right) is still accepted |
| `mot.en` | `[true, true, true, true]` | Use a motor at all |
| `mot.apv` | 28.9 | Current scale, amps per volt at the ADC ([Calibration](#calibration)) |
| `mot.trip` | 25 | Over-current trip per motor, A |
| `mot.fault_v` | 1.30 | ADC volts read as a driver fault |
| `mot.deadband` | 0.02 | Targets below this count as zero |
| `mot.min_duty` | 0.15 | Smallest duty that turns a wheel. Any nonzero target maps onto `mot.min_duty`..`ctrl.max`, so the inside wheels of a turn keep turning instead of stalling. Set it to the duty where the stiffest wheel just starts to turn on the ground |
| `port.mode` | `uart` | Expansion port: `off`, `uart`, `can`, `i2c` |
| `port.baud` | 115200 | UART baud (1200-2000000) |
| `port.can_kbps` | 500 | 25, 50, 100, 125, 250, 500, 800 or 1000 |
| `port.i2c_addr` | 66 (0x42) | I2C slave address (0x08-0x77) |
| `port.can_cmd` | 256 (0x100) | CAN command base ID |
| `port.can_tel` | 384 (0x180) | CAN telemetry base ID |
| `port.tel_hz` | 10 | CAN telemetry sets per second (0-50) |
| `io35` | `off` | GPIO35: `off`, `in`, `out` |
| `imu.en` | true | Use the BNO055 |
| `imu.rot` | 0 | IMU mounting: rotation about Z in 90° steps (0, 90, 180, 270; counterclockwise seen from above) |
| `imu.z` | 1 | 1 = chip facing up, -1 = mounted upside down |
| `pwr.en` | true | Use the INA226 |
| `pwr.addr` | 64 (0x40) | INA226 address (the board also searches 0x40-0x4F) |
| `pwr.shunt` | 0.1 | INA226 shunt resistance, ohms |
| `pwr.vmin`, `pwr.vmax` | 9.9, 12.6 | Battery empty and full, for the percentage (3S Li-ion) |
| `led.n` | `[16, 16]` | Pixels on strip 1 and strip 2 (0-300) |
| `led.br` | 60 | Brightness (0-255) |
| `led.fx` | `status` | `off`, `status`, `solid`, `rainbow`, `scanner`, `drive`, `eyes` |
| `led.color` | `#ff8a00` | Colour for `solid`, `scanner` and `eyes` |
| `led.eyeRev` | `false` | `eyes`: the chain starts at the rover's right eye |
| `led.eyeMirror` | `false` | `eyes`: the second eye in the chain is wired the other way round |

A sensor that isn't found after 3 tries (about 6 s for the INA226, 9 s for the BNO055) is left alone, and the log says so. The search starts again after an I2C scan, any change to the `imu` or `pwr` settings, or `imu reset`. A sensor that stops answering later gets 3 tries again. The search probes each address before reading it, so a missing sensor doesn't fill the USB console with `Wire.cpp` errors.

The defaults themselves are in `src/config.h`, and the default network list in `setDefaults()` in
`src/config.cpp`.

## Calibration

### Motor current

Each BTS7960 sources a current on its IS pin proportional to the load current: about 1/8500 of it, though that ratio
varies a lot between chips. On an IBT-2 module, R_IS and L_IS each have a 1k resistor to GND. With both joined in the
cable that's about 500 ohms, about 490 ohms with the board's 25k divider in parallel, and the divider passes 0.6 of
the voltage on to the ADC:

```
amps = ADC volts x 8500 / (490 x 0.6) = ADC volts x 28.9
```

To calibrate a motor, run it at a steady load, measure its real current (a clamp meter, or the INA226 with only that
motor running), and set:

```
new mot.apv = old mot.apv x real amps / amps shown
```

The scale is shared by all four motors. The zero offset is learnt automatically while the motors are disarmed.

### INA226 shunt

Stock INA226 modules carry a 0.1 ohm (R100) shunt. The INA226 reads at most 81.9 mV across it, which is only **0.82 A**
with that shunt. For the whole rover, replace it with a low-value shunt (2 milliohms reads up to 41 A) and set
`pwr.shunt` to match (`0.002`).

### IMU (BNO055)

- **Mounting:** on the Sensors page, set *IMU rotation* (0°, 90° left, 180°, 90° right) and *IMU facing* (+Z up
  or −Z upside down) until the 3D rover turns, rolls and pitches the same way as the real one. Try rotation first:
  turn the rover left and the heading should follow; then tilt its nose up and check pitch. The firmware turns the
  two settings into the BNO055's axis-remap registers. From the CLI: `set {"imu":{"rot":90,"z":-1}}`.
- **Calibration:** the rings on the Sensors page show system, gyro, accel and mag, 0-3. Leave the rover still for the
  gyro, tilt it through a few positions for the accelerometer, and move it in a figure eight for the magnetometer.
  When all four read 3, press **Save calibration**: it's restored at every boot. **Forget saved** erases it.

## LEDs

Two NeoPixel strips on J8 (GPIO36 and GPIO37), 40 frames a second.

**Status** effect (the default), on both strips:

| Colour | Meaning |
|---|---|
| Red, flashing | Emergency stop |
| White | The 2 s after reset when BOOT starts the hotspot |
| Amber, flashing | Armed, but no commands (failsafe) |
| Green, brighter with speed | Armed |
| Violet, breathing | Hosting the `Tink` hotspot |
| Blue, breathing | On Wi-Fi (dimmer when no interface is open) |
| Dim white, breathing | Looking for a network |

**Drive** effect: strip 1 is the front (headlights, bright when armed), strip 2 the rear (tail lights, brighter when
braking, white reversing lights). The outer quarter of each strip blinks amber as an indicator when turning, and
everything flashes red on an emergency stop.

**Eyes** effect: the two headlights (4 pixels each) become a pair of eyes. Wire them either as one chain of 8 on
strip 1 (set strip 1 to 8 and strip 2 to 0: the first 4 are one eye) or one eye per strip (4 and 4). By default the
first eye is the rover's left one and each eye's pixels run from the rover's left to its right; if the eyes look the
wrong way, tick *chain starts at the right eye* and/or *second eye wired the other way* on the Lights page. A bright
pupil slides along each row to look left and right, and the eyelid closes the row towards its middle. The brightness
setting is the eyes' peak brightness.

| Rover | Eyes |
|---|---|
| Reset | Shut, flutter open, glance left and right |
| Idle | Breathe gently, glance around, blink every few seconds (now and then twice) |
| Idle, no network | Look around more often and further, as if searching |
| Someone opens the interface | Double blink and a happy squint |
| Nothing happening for 45 s | Drowsy: half shut, slow blinks, nodding off and catching itself |
| Nothing happening for 2 min | Asleep: a slit that breathes slowly. Arming or driving wakes it with a startled blink |
| Armed, standing still | Brighter and alert, quick small glances |
| Driving | Look ahead, brighter and more focused with speed |
| Turning | Look into the turn, the inside eye squints |
| Hard acceleration / hard braking | Eyes widen / squint for a moment |
| Reversing | Wider and dimmer, glancing over each shoulder |
| Armed, commands lost (failsafe) | Amber, darting eyes, one squinted |
| Emergency stop | Red, narrowed and frowning, pulsing |

## Code blocks (Lua)

Two small [Lua 5.4](https://www.lua.org/manual/5.4/) scripts add features without rebuilding the firmware. Write them
on the **Code** page; **Save and run** sends the script to the rover, which checks it, stores it in flash (LittleFS)
and starts it at once. A script that was running starts again after a restart.

| Script | Runs | For |
|---|---|---|
| **lights** | in the main loop, ~40 times a second while the light effect is **Custom** | your own light effects, and controls for them on the Lights page |
| **sensors** | in the sensors task (core 0), every `interval` ms | extra sensors on the I2C bus or a free pin: values appear on the Status page, in telemetry and in the lights script, and can stop the rover |

```lua
-- lights: a colour and a speed you set on the Lights page
ui.color("col", "Colour", "#00a0ff")
ui.slider("speed", "Wave speed", 0, 10, 3)
function frame(t, rover)
  local r, g, b = ui.get("col")
  for i = 1, led.count(1) do
    local k = 0.5 + 0.5 * math.sin(t * ui.get("speed") + i * 0.6)
    led.set(1, i, r * k, g * k, b * k)
  end
end
```

```lua
-- sensors: temperature and humidity from an SHT31, shown on the Status page
interval = 500
sensor.add("temp", "Temperature", "°C", {decimals = 1, warn_above = 45})
function setup() i2c.write(0x44, 0x24, 0x00) end
function read()
  local d = {i2c.read(0x44, nil, 6)}
  if #d == 6 then sensor.set("temp", -45 + 175 * ((d[1] << 8) | d[2]) / 65535) end
  i2c.write(0x44, 0x24, 0x00)
end
```

**What scripts can use**

| | |
|---|---|
| Lights only | `frame(t, rover)` · `led.count(strip)` · `led.set(strip, i, r, g, b)` (i from 1, colours 0–255) · `led.fill` · `led.clear` · `led.hsv(h, s, v)` · `led.hex("#rrggbb")` · `ui.slider/color/toggle/button(id, label, ...)` · `ui.get(id)` · `ui.pressed(id)` |
| Sensors only | `setup()` · `read()` · `interval` · `sensor.add(id, label, unit, {min, max, warn_below, warn_above, decimals})` · `sensor.set/get` · `i2c.read(addr, reg, n)` · `i2c.write(addr, bytes...)` · `i2c.probe(addr)` · `gpio.mode/read/write` on GPIO35 (when the GPIO35 setting is off) and GPIO17/18 (when J6 is off) |
| Both | `rover.armed estop failsafe online hotspot left right throttle turn battery volts amps heading roll pitch` · `rover.s.<sensor id>` · `rover.stop()` · `rover.estop(why)` · `millis()` · `print(...)` (to the console, 5 lines/s) |
| The Jetson | `host.send("nav", "start"\|"stop"\|"toggle"\|"home"\|"clear")` · `host.send("nav", "goto", x, y)` (x m ahead, y m left) · `host.send("rec", "toggle"\|"start"\|"stop")` (at most 4 a second) · `host.online()` · `host.nav()` → state (`off` `starting` `locating` `mapping` `planning` `driving` `blocked` `lost` `waiting` `arrived`), metres to go · `host.rec()` |

The Code page has the full reference and examples (scanner, battery gauge, Jetson navigation buttons, police
lights, indicators, obstacle warning; SHT3x, VL53L0X distance with an obstacle stop, bumper switch, I2C scan).

```lua
-- lights: buttons on the Lights page for the Jetson's navigation, and its state on the front strip
ui.button("home", "Drive back to the start")
ui.button("fwd", "Go 2 m ahead")
function frame(t, rover)
  if ui.pressed("home") then host.send("nav", "home") end
  if ui.pressed("fwd") then host.send("nav", "goto", 2, 0) end
  local st = host.nav()            -- nil when no Jetson is connected
  if st == "driving" then led.fill(1, 0, 255, 80) elseif st then led.fill(1, 0, 60, 255) end
end
```

**Limits and safety**

- Scripts can **stop** the rover (`rover.stop()`, `rover.estop()`), never drive it. `host.send("nav", ...)` asks the
  Jetson to navigate, the same as its Nav chip: the Jetson then drives, armed only, with its own stops. A request
  with no Jetson connected is refused and logged.
- Each script gets its own Lua state, 48 kB of memory and a time budget: 4 ms per lights frame, 20 ms per sensor read
  (200 ms to load, 500 ms for `setup`). Going over, or any error, stops that script only and shows the message with
  its line on the Code page. The lights fall back to the status colours. Motor control runs on its own task and is
  never affected.
- Only the base, string, table, math, utf8 and coroutine libraries are there: no files, no `require`, no `os`.
- Scripts are at most 16 kB. After a crash restart they are not started on their own (press **Run**), so a script
  can't lock the board in a reboot loop.

**Protocol.** The page uses these JSON commands, which work on every link:

| Command | |
|---|---|
| `{"t":"script","w":"lights"\|"sensors","op":"put","part":0,"last":false,"src":"..."}` | upload in pieces (≤ ~380 JSON characters each, for the 512-byte USB line buffer). `last:true` checks, saves and starts it; the `ack` carries the syntax error if there is one |
| `{"t":"script","w":"...","op":"get"}` | the saved source, as `{"t":"script_src","w","part","last","src"}` pieces |
| `{"t":"script","w":"...","op":"run"\|"stop"}` | start / stop (and whether it starts at boot) |
| `{"t":"ui","id":"speed","v":4}` | set a control declared by the lights script (`v` true presses a button) |
| `{"t":"script_ui"}` | the declared controls and sensors. The board also sends this on `hello` and whenever they change |

Telemetry gains `"scr": {"l": {"st":"run"|"stop"|"err", "err":"...", "us":..., "mem":...}, "s": {...}, "ver":n,
"v":[sensor values in sensor.add order]}`. The CLI has `script [lights|sensors] [run|stop]`, and `status` lists the
script states and sensor values.

## Working on the interface without hardware

`tools/mock_rover.py` serves `web/` and answers the protocol with made-up telemetry (M4 pretends to be unplugged, so
you can see the *no load* state):

```sh
pip install aiohttp
python3 tools/mock_rover.py          # open http://localhost:8080/?rover=localhost:8080
python3 tools/mock_rover.py -v       # also print every drive command it receives
```

It also takes the code block commands: it doesn't run Lua, but reads the `ui.*` and `sensor.add` declarations out of
the saved source and makes up sensor values, so the Code, Lights and Status pages can be tried. A script containing
the words `syntax error` is refused, to show the error display.

Any page of the interface can be opened with `?rover=<address>` to connect there straight away, or `?demo` to start the
built-in demo. The demo needs no server at all: **Try the demo** on the connect panel runs a pretend rover inside the
browser (`MockLink` in `app.js`), so it also works from a plain file server or a web host. Only a page served by the
rover itself (which answers `/api/state`) connects on its own; anywhere else the connect panel comes first.

The interface is plain HTML, CSS and JavaScript with no build step: edit `web/`, reload the page. Rebuild the firmware
to put the changes on the board.

## Docker

`Dockerfile` and `docker-compose.yml` package the interface and the tools. The firmware itself runs on the ESP32-S3,
so it isn't a container; these only serve, mock or build it.

```sh
docker compose up mock            # pretend rover + interface: http://localhost:8080/?rover=localhost:8080
docker compose up ui              # the interface alone (nginx): http://localhost:8081/?rover=ugv.local
docker compose run --rm build     # build the firmware with PlatformIO: .pio/build/glyph/firmware.bin
```

- **ui** drives a real rover from any computer. The page talks to the rover directly (`ws://<rover>/ws`); nothing
  goes through the container. Opened on `localhost`, the browser also allows the **USB cable** link (Web Serial
  only works on secure pages, and localhost counts as one), which the rover's own page can't offer.
- **Hosting online** (Render, Railway, Fly...): these build the *last* stage when no target is given, which is
  `mock`, and it listens on `$PORT`. On Render, the `render.yaml` blueprint at the repository root sets it up (or
  create a Docker web service with root directory `firmware`). That gives an online **demo** with the pretend
  rover. The hosted page opens on the connect panel:
  - **Try the demo** runs a pretend rover in the browser (made-up values, nothing moves). A blue *Demo* bar stays on
    screen while it runs. `?demo` in the address starts it straight away.
  - **Wi-Fi** with the rover's IP or name: browsers block an https page from opening the rover's plain `ws://` link,
    so on an https page this button opens the rover's own page (`http://<address>/`, the same interface) instead.
    Your device has to be on the rover's network.
  - **USB cable** works from the hosted page too (Chrome or Edge), since https pages may use Web Serial.
- **build** mounts this directory and keeps the PlatformIO toolchains in the `pio-cache` volume, so only the first
  build downloads them. Flash the result over Wi-Fi from the System section, or with `pio run -t upload` on a
  machine with the cable.

## How it runs: tasks and timing

The ESP32-S3 has two cores. The work is split so that nothing slow can hold up the motors:

| Task | Core | Priority | Rate | Does |
|---|---|---|---|---|
| `ipc0` / `ipc1` (system) | 0 / 1 | 24 | on demand | Cross-core calls, a few µs each |
| `wifi` (system) | 0 | 23 | on demand | Wi-Fi driver |
| `esp_timer` (system) | 0 | 22 | on demand | High-resolution timer callbacks |
| `sys_evt` (system) | 0 | 20 | on demand | ESP-IDF event loop |
| **`motors`** | **1** | **20** | **1 kHz, fixed (`vTaskDelayUntil`)** | **Ramp, PWM, failsafe, current sense (500 Hz), over-current trip, fault and no-load detection, probe** |
| `arduino_events` (system) | 1 | 19 | on demand | Wi-Fi event callbacks (connected, got IP...) |
| `tiT` (system) | 0 | 18 | on demand | TCP/IP stack (lwIP) |
| `async_tcp` | 0 | 10 | on demand | Web server and WebSocket (pinned to core 0 in `platformio.ini`) |
| `sensors` | 0 | 2 | IMU 50 Hz, INA226 20 Hz | All I2C traffic, so a slow or missing sensor never blocks anything else; also runs the sensors code block (≤ 20 ms per read) |
| `loopTask` (Arduino `loop()`) | 1 | 1 | about 1 kHz | Commands from every link, telemetry, expansion port (UART / CAN / I2C), Wi-Fi state machine, LEDs and the lights code block (≤ 4 ms per frame), BOOT button |
| `mdns`, `Tmr Svc` (system) | 0 / either | 1 | on demand | mDNS responder, FreeRTOS software timers |
| `IDLE0` / `IDLE1` | 0 / 1 | 0 | when nothing else runs | |

Core 1 is kept for the rover: only the motor task, the main loop and short system tasks run there. Everything that
talks to the network runs on core 0. Interrupts (PWM, ADC, USB, UART, CAN, I2C) run above all tasks but are short.

- **Motor control runs on its own.** It preempts the main loop and the Wi-Fi event task, so a stall there doesn't touch it. Stalls come from
  things like starting the hotspot (about 100 ms), saving settings to flash, or a slow client. The failsafe, ramp and
  trip keep running through them.
- **Commands cross tasks safely.** The web server only puts incoming messages in a queue (32 deep); the main loop
  handles them. Motor state is guarded by one mutex, held for microseconds. Sensor readings are copied out under a
  spinlock.
- **Latency.** A command from the web page reaches the motors within about a millisecond of the main loop picking it
  up. The page sends 20 times a second while you drive. Telemetry goes out at up to 50 Hz per link (20 Hz by
  default).
- **Fails safe when late.** If the main loop is ever stuck for longer than the failsafe timeout, commands stop
  reaching the motor task and it stops the motors by itself.
- **Nothing waits on a slow reader.** Telemetry for a client whose buffer is full is dropped, not queued, on the
  WebSocket, USB and UART alike.
- **Check it live:** the System page shows the motor task's rate, its longest step and its worst gap, and the main
  loop's rate and worst gap (`sys.ctl` and `sys.gap` in telemetry). A healthy board shows 1000 Hz, a step well under
  1 ms and a gap close to 1 ms.

## Code layout

| Path | What it does |
|---|---|
| `src/main.cpp` | Start-up, the main loop (core 1) and the BOOT button |
| `src/pins.h` | Pin map, from the board's netlist |
| `src/config.*` | Settings: defaults, JSON load / save / patch with range checks |
| `src/motors.*` | The 1 kHz motor task: PWM (LEDC, 20 kHz, 10-bit), ramp, failsafe, arming, current sense, fault and no-load detection, probe |
| `src/sensors.*` | BNO055 and INA226 on a task on core 0, IMU calibration storage, I2C scan |
| `src/comms.*` | The JSON protocol, the text CLI, telemetry, and which link gets what |
| `src/port.*` | Expansion port: UART, CAN (TWAI), I2C slave, GPIO35 |
| `src/net.*` | Wi-Fi: saved networks, hotspot fallback, captive DNS, mDNS, scanning |
| `src/web.*` | HTTP server, WebSocket, the REST endpoints |
| `src/ota.*` | Firmware updates over Wi-Fi: `POST /api/ota` and espota (UDP 3232) |
| `src/leds.*` | NeoPixel effects |
| `src/script.*` | Code blocks: the two Lua states, their API, sandbox (memory cap, time budget), storage in LittleFS |
| `lib/lua/` | Lua 5.4.7 core, unmodified except that `luaconf.h` lets the build set `LUA_32BITS` (MIT, `LICENSE`) |
| `src/log.*` | Log ring buffer shared with every link |
| `web/` | The interface: `index.html`, `style.css`, `app.js` |
| `web/fonts/` | Barlow and Barlow Condensed (SIL Open Font License, `OFL.txt`) |
| `tools/embed_web.py` | Build step: gzips `web/` into `src/web_assets.h` (generated, not committed) |
| `tools/mock_rover.py` | Pretend rover for interface work |
| `Dockerfile`, `docker-compose.yml`, `docker/` | Containers for the mock rover, the interface alone and the firmware build |

## Not yet tested on hardware

The firmware builds without warnings and the interface has been checked against the mock rover, but these parts
haven't run on a real board yet:

- **The current scale** (`mot.apv` 28.9) comes from the BTS7960's typical ratio. Calibrate it as above.
- **The IMU mounting** default (0°, facing up) is a guess; set rotation and facing against the real board.
- **Web Serial over the Glyph's USB.** If the board resets when the page opens the port, that's the USB-Serial/JTAG
  reacting to the DTR/RTS lines.
- **OTA updates** (web upload and espota) have been built but not yet flashed on a real board.
- **Code blocks** (Lua). The engine is built in and the examples run against stubbed APIs on a computer, but the
  time budget, memory cap, LittleFS storage, the I2C/GPIO calls and the custom light effect haven't run on the
  board. Watch *Motor control* in Setup › System (advanced) stay near 1000 Hz with scripts running.
- **Navigation from the board** (`nav`, the Nav chip, `host.send`). The chip was checked in the demo and the
  Jetson side against a simulated board that sent `host_cmd`; the firmware's relay itself hasn't run on a board.
- **I2C slave timing** with a real master. The status block is prepared in advance, so reads don't wait on the main
  loop, but long master clock stretching hasn't been tried.
