# UGV

Unmanned ground vehicle: electronics and design files.

## Circuit

There are two versions of the controller. Both are single-sided boards with the same motor connectors, IMU, INA226
cable and expansion port; they differ in the ESP32-S3 board they carry and in size. The Glyph version also has a
NeoPixel port for two LED strips.

| Folder | ESP32-S3 board | Size | Wire links |
|---|---|---|---|
| [`circuits/UGV_Controller_Glyph`](circuits/UGV_Controller_Glyph) | PCBcupid **Glyph ESP32-S3** (GD004) | 100 x 70 mm | 2 |
| [`circuits/UGV_Controller_DevKitC`](circuits/UGV_Controller_DevKitC) | Espressif **ESP32-S3-DevKitC-1-N8R2** | 125 x 70 mm | 2 |

There's also a small [**bus rail**](#ugv-bus-rail-circuitsugv_bus_rail) board (`circuits/UGV_Bus_Rail`, 47 x 24 mm)
that spreads battery power to the motor drivers.

### UGV Controller, Glyph S3 (`circuits/UGV_Controller_Glyph`)

![3D render](circuits/UGV_Controller_Glyph/docs/render_iso.png)

| Component side | Copper side |
|---|---|
| ![Top](circuits/UGV_Controller_Glyph/docs/render_top.png) | ![Bottom](circuits/UGV_Controller_Glyph/docs/render_bottom.png) |

- **Schematic:** [`docs/UGV_Controller_Glyph_schematic.pdf`](circuits/UGV_Controller_Glyph/docs/UGV_Controller_Glyph_schematic.pdf)
- **3D model:** [`UGV_Controller_Glyph.step`](circuits/UGV_Controller_Glyph/UGV_Controller_Glyph.step)
- **Gerbers:** [`UGV_Controller_Glyph_gerbers.zip`](circuits/UGV_Controller_Glyph/UGV_Controller_Glyph_gerbers.zip)

**Board**
- 100 x 70 mm with 6 mm rounded corners and M3 holes 4.5 mm in. Same motor connectors and 5V / EN / GND bus as the
  DevKitC version.
- The Glyph sits on 1x16 + 1x12 female headers, flush with the left edge, so its USB-C port is right at the board
  edge.
- **Under the IMU:** no tracks and no parts, only the GND pour. The pour also runs under the Glyph's antenna, so the
  copper side has no bare islands.
- **2 wire links:**
  - **W1** takes 5V from the top-edge lane down to the expansion connector.
  - **W2** carries that 5V on from W1's lower end, down the gap between J6 and J7, to the NeoPixel connector J8.
- **Checks:** DRC 0 violations, 0 unconnected pads, schematic parity clean. ERC 0 errors and 0 warnings.

**What's different from the DevKitC version**
- **Every GPIO is used.** The Glyph brings out 20 GPIOs, and its ADC pins (needed for current sense) are all on the
  12-pin side. All 20 are used.
- **One I2C bus** (GPIO14 SDA, GPIO16 SCL) for the BNO055, the INA226 and the expansion port. The S3's I2C handles the
  BNO055's clock stretching.
- **No USB D+/D- on the expansion port:** the Glyph's only USB is its own USB-C. J6 is now 8-pin with a spare GPIO35.
- **J7 is VCC GND SDA SCL (4-pin).** SDA and SCL are swapped against the INA226 module's header (VCC GND SCL SDA ALE),
  so cross those two wires in the cable. ALE isn't wired, so poll the INA226 over I2C.
- **J8 drives two NeoPixel strips** on GPIO36 and GPIO37. Those two pins used to be the INA226 ALERT and the BNO055
  RST. The BNO055's RST is now left open, as in 7Semi's own wiring diagram; reset it over I2C if needed.
- **Power LED on 5V** (R1 1k). C1 / C2 sit across the top-edge 5V and GND lanes.
- **D1 feeds the Glyph's 5V (USB) pin,** so its USB-C can't back-power the board.

| Motor | LPWM | RPWM | IS (ADC1) |
|---|---|---|---|
| M1 (J1, top-left) | GPIO10 | GPIO9 | GPIO7 |
| M2 (J2, top-right) | GPIO4 | GPIO2 | GPIO1 |
| M3 (J3, bottom-left) | GPIO13 | GPIO15 | GPIO6 |
| M4 (J4, bottom-right) | GPIO43 | GPIO44 | GPIO5 |

| GPIO | Function | GPIO | Function |
|---|---|---|---|
| 8 | MOTOR_EN (all four) | 17 / 18 | CAN TX / RX |
| 14 / 16 | I2C SDA / SCL (BNO055, INA226, J6) | 35 | J6 spare |
| 36 | NeoPixel DATA1 (J8) | 37 | NeoPixel DATA2 (J8) |

- **GPIO43 / 44 are UART0.** GPIO43 prints the boot log, so M4's LPWM toggles while the ESP32 boots. MOTOR_EN is held
  low by R2 then, so the drivers stay off. Use the USB CDC serial, not UART0.
- **Motor connectors J1-J4:** same pinout and cabling as the DevKitC version below.

| J6 pin | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| Signal | 5V | 3V3 | GND | SDA | SCL | CAN_TX | CAN_RX | GPIO35 |

| J7 pin | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| Signal | VCC (3V3) | GND | SDA | SCL |

| J8 pin (NeoPixel) | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| Signal | 5V | GND | DATA1 (GPIO36) | DATA2 (GPIO37) |

- **J8** is a JST-XH 4P below J7. Its 5V comes from the 5V bus through W1 and W2, and its GND goes into the
  bottom-strip GND track.
- **3.3 V data:** the ESP32 drives the strips' data lines at 3.3 V. Most WS2812B strips read that fine at 5 V. If the
  first pixel flickers, add a level shifter (for example a 74AHCT125) at the strip end. A 330 R resistor in series at
  each strip's DIN is also good practice.

**Building it**
- Fit W1 and W2 first. Use solid wire of about 0.8 mm or thicker: all the strip current runs through them.
- R2 sits under the Glyph, so solder it before the female headers go on.
- **Glyph library:** the footprint (`UGV:Glyph_S3_GD004`) and symbol (`UGV:Glyph_S3`) are in the project library.
  - **Footprint:** pad positions come from PCBcupid's GD004 footprint, with 2 mm pads for laser etching and no
    mounting holes.
  - **Pin names:** taken from PCBcupid's pinout.
  - **3D model:** a placeholder built from stock KiCad parts, with a WROOM module standing in for the Glyph's MINI-1.

### UGV Controller, DevKitC (`circuits/UGV_Controller_DevKitC`)

A single-sided controller board built around an **ESP32-S3-DevKitC-1-N8R2**. It drives four **BTS7960 (IBT-2)**
motor drivers, carries a **7Semi BNO055** IMU, takes an **INA226** power monitor on a cable, and has an expansion port.
It's a KiCad 10 project made for in-house laser etching: copper on the back only, every part on the front.

![3D render](circuits/UGV_Controller_DevKitC/docs/render_iso.png)

| Component side | Copper side |
|---|---|
| ![Top](circuits/UGV_Controller_DevKitC/docs/render_top.png) | ![Bottom](circuits/UGV_Controller_DevKitC/docs/render_bottom.png) |

- **Schematic:** [`docs/UGV_Controller_schematic.pdf`](circuits/UGV_Controller_DevKitC/docs/UGV_Controller_schematic.pdf)
- **3D model:** [`UGV_Controller.step`](circuits/UGV_Controller_DevKitC/UGV_Controller.step)
- **Gerbers:** [`UGV_Controller_gerbers.zip`](circuits/UGV_Controller_DevKitC/UGV_Controller_gerbers.zip)

**Board**
- 125 x 70 mm with 6 mm rounded corners, single-sided (B.Cu).
- 4 x M3 holes 4.5 mm in from both edges. No non-GND copper comes within 4 mm of a hole, so a nut or metal standoff
  can't short anything.
- Tracks: 1.0 mm for signals, 1.5-2.0 mm for power. Every bend is 45 degrees. GND pour on the copper side.
- **Under the IMU:** no tracks and no parts under the BNO055 module (its magnetometer stays away from switching
  currents), only the GND pour.
- **Antenna:** the DevKit sits about 10 mm above the board on its sockets, so tracks and the GND pour run under its
  antenna too (no bare islands).
- **Checks:** DRC 0 violations, 0 unconnected pads, schematic parity clean. ERC 0 errors and 0 warnings.
- **2 wire links:** the only places where a crossing couldn't be avoided. They're marked W1 and W2 on the silkscreen.

#### What's on it

| Ref | Part | Notes |
|---|---|---|
| U1 | ESP32-S3-DevKitC-1-N8R2 | On 2 x 1x22 female headers, lying along the board. USB ports at the left edge |
| J1-J4 | JST-XH 6P, one per corner | One BTS7960 / IBT-2 each, all four with the same pinout |
| U2 | 7Semi BNO055 (ES-12149) | On 1x6 + 1x4 female headers, on its own I2C bus |
| J7 | JST-XH 5P | Cable to the INA226 module, same pin order as the module's header |
| J6 | JST-XH 10P expansion | I2C, CAN TX/RX, USB D+/D-, 5V, 3V3, GND |
| J5 | 2P 5.08 mm screw terminal | 5 V in, wires enter from the left edge |
| D1 | 1N5819 | Feeds the DevKit's 5V pin, so plugging in its USB doesn't back-power the board |
| R3-R6 / R7-R10 / C3-C6 | 10k / 15k / 100 nF | Current-sense dividers: IS 0-5 V becomes 0-3 V at the ADC |
| R2 | 10k | Holds MOTOR_EN low while the ESP32 boots or resets |
| C1, C2 | 470 uF (6.3 mm), 100 nF | 5 V bulk and decoupling |
| D2, R1 | LED, 470R | Power LED on 3V3 |

#### Motor connectors J1-J4 (JST-XH 6P)

| Pin | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| Signal | VCC (+5V) | EN | GND | LPWM | IS | RPWM |
| Goes to on the IBT-2 | VCC | R_EN **and** L_EN | GND | LPWM | R_IS **and** L_IS | RPWM |

- **EN:** one GPIO (`MOTOR_EN`, GPIO13) enables all four drivers. It works as a master enable or software E-stop.
  Join R_EN and L_EN in the cable at the IBT-2 end.
- **IS:** join R_IS and L_IS in the cable. Only the active half-bridge reports current, so one wire per motor is
  enough.
- **VCC:** the IBT-2's logic supply, 5 V from J5. Most IBT-2 boards read the ESP32's 3.3 V PWM fine at 5 V. If one
  doesn't, feed that board's VCC from 3.3 V.
- **Motor power:** B+/B- and M+/M- go straight to the IBT-2 boards, not through this PCB.

| Motor | LPWM | RPWM | IS (ADC1) |
|---|---|---|---|
| M1 (J1, top-left) | GPIO11 | GPIO9 | GPIO8 |
| M2 (J2, top-right) | GPIO4 | GPIO6 | GPIO5 |
| M3 (J3, bottom-left) | GPIO12 | GPIO18 | GPIO10 |
| M4 (J4, bottom-right) | GPIO1 | GPIO42 | GPIO2 |

Pin 1 of every motor connector faces its corner. That pin order is what lets the shared 5V / EN / GND lines run
round the board edge (top, right and bottom) on a single layer, so keep it if you remake the board.

#### Expansion J6 (JST-XH 10P)

| Pin | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| Signal | GND | USB D- | USB D+ | CAN_TX | CAN_RX | SDA | SCL | GND | 3V3 | 5V |

- **I2C:** I2C1 (GPIO39 SDA, GPIO40 SCL), shared with the INA226 on J7. The BNO055 has its own bus because it
  clock-stretches.
- **CAN:** 3.3 V logic TX/RX (GPIO35 / GPIO36) for an external transceiver module such as the **SN65HVD230**.
  Don't use a TJA1050 module: its RX output is 5 V.
- **USB D+/D-:** the ESP32-S3's native USB (GPIO20 / GPIO19). It's the same USB as the DevKit's `USB` port, so use
  one or the other.

#### INA226 cable J7 (JST-XH 5P)

| Pin | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| Signal | VCC (3V3) | GND | SCL | SDA | ALE (GPIO37) |

The order matches the first five pins of the INA226 module's header (VCC GND SCL SDA ALE), so a straight 5-wire
cable works. VBS, IN- and IN+ are wired on the module to the line you want to measure.

#### GPIO map

| GPIO | Function | GPIO | Function |
|---|---|---|---|
| 1 | M4 LPWM | 13 | MOTOR_EN (all four) |
| 2 | M4 IS | 15 / 16 | BNO055 SDA / SCL (I2C0) |
| 4 | M2 LPWM | 17 | BNO055 RST |
| 5 | M2 IS | 18 | M3 RPWM |
| 6 | M2 RPWM | 19 / 20 | USB D- / D+ |
| 8 | M1 IS | 35 / 36 | CAN TX / RX |
| 9 | M1 RPWM | 37 | INA226 ALERT |
| 10 | M3 IS | 39 / 40 | INA226 + J6 SDA / SCL (I2C1) |
| 11 | M1 LPWM | 42 | M4 RPWM |
| 12 | M3 LPWM | | |

**Free pins:** strapping pins 0, 3, 45 and 46; UART0 43/44 (wired to the DevKit's USB-serial); RGB LED 38/48; and
7, 14, 21, 41, 47.

- **BNO055:** VIN comes from 3V3, so its I2C pull-ups stay at 3.3 V. PS0, PS1 and ADD are left open, which gives I2C
  mode at address 0x28. INT isn't wired; read the sensor over I2C.

#### Building it

- **Fit the wire links first.**
  - **W1 (+5V):** from the right-edge 5V lane to C1 / C2 and J6's 5V pin.
  - **W2 (GND):** from the top-edge GND lane down to the BNO055's GND pin. It ends just outside the IMU.
- **R2 sits under the DevKit** (it stands on 8.5 mm sockets). Solder it before the sockets go on.
- **USB:** the DevKit's USB ports sit at the left edge, so the cable plugs in from the side.
- **Check the fit before etching.** Print the silkscreen at 1:1 and lay the BNO055 and the DevKit on it to check the
  pin rows.
- **Calibrate the current sense in firmware:** amps per ADC volt depends on the IBT-2's IS resistor and the
  10k / 15k divider.

### UGV Bus Rail (`circuits/UGV_Bus_Rail`)

A small power bus with two rows of six 5.08 mm screw terminals. The **top row is +BATT** and the **bottom row is
GND**. Feed each rail from one screw and take up to five outputs from the other five: the four BTS7960 boards and a
buck converter, for example.

![3D render](circuits/UGV_Bus_Rail/docs/render_iso.png)

| Component side | Copper side |
|---|---|
| ![Top](circuits/UGV_Bus_Rail/docs/render_top.png) | ![Bottom](circuits/UGV_Bus_Rail/docs/render_bottom.png) |

- **Schematic:** [`docs/UGV_Bus_Rail_schematic.pdf`](circuits/UGV_Bus_Rail/docs/UGV_Bus_Rail_schematic.pdf)
- **3D model:** [`UGV_Bus_Rail.step`](circuits/UGV_Bus_Rail/UGV_Bus_Rail.step)
- **Gerbers:** [`UGV_Bus_Rail_gerbers.zip`](circuits/UGV_Bus_Rail/UGV_Bus_Rail_gerbers.zip)

**Board**
- 47 x 24 mm with 3 mm rounded corners, single-sided (B.Cu), every part on the front.
- 4 x M3 holes 4 mm in from both edges. No copper comes within 4 mm of a hole centre.
- **J1 (+BATT) and J2 (GND):** 6-way 5.08 mm terminal blocks (footprint: Phoenix MKDS 1,5/6-5,08). The wires go in
  from the top and bottom edges. Cheap blue 5.08 mm blocks fit the same holes, and 2-way or 3-way blocks that slide
  together work too.
- **Rails:** each one is a solid pour about 10 mm wide with no thermal spokes on the pins. A 3 mm copper-free channel
  separates + from GND.
- **Bare copper strip:** the solder mask is left off a 6 mm strip along each pin row, so you can tin it or solder a
  wire onto it.
- **Checks:** DRC 0 violations, 0 unconnected pads, schematic parity clean. ERC 0 errors and 0 warnings.

**Current**
- The etched copper alone (35 um, 10 mm wide) carries about 10 A. That's not enough for four motors under load.
- **For motor current:** lay a bare solid copper wire (1.5-2.5 mm², for example stripped house wire) along each pin
  row on the copper side, and solder it to every pin. The wire then carries the current and the PCB just holds the
  terminals.
- **Feed in at a middle screw** (pin 3 or 4) so the current splits both ways along the rail.
- **Check the terminals' rating.** Typical 5.08 mm screw terminals are rated about 10-16 A per screw. Put a fuse
  between the battery and the +BATT feed.

### Files (in each board folder)

| Path | What |
|---|---|
| `*.kicad_pro`, `*.kicad_sch`, `*.kicad_pcb` | KiCad 10 project (schematic + PCB) |
| `lib/` | Controllers only. Project library: BNO055 symbol, footprint and STEP. The Glyph folder also has the Glyph S3 symbol, footprint and placeholder STEP |
| `*_gerbers.zip`, `gerbers/` | B.Cu, B.Mask, F.SilkS, Edge.Cuts, drill + map |
| `laser/` | Mirrored laser SVGs: `*_engrave.svg` (copper to remove) and `*_cut.svg` (outline + every hole, red hairlines) |
| `*.step` | 3D model of the assembled board |
| `docs/` | Renders and the schematic PDF |
| `drc.txt`, `erc.txt` | Check reports |

The ESP32-S3-DevKitC-1 symbol, footprint and STEP model (SnapEDA) are installed in KiCad's global libraries as
`ESP32-S3-DEVKITC-1-N8R2` from `~/Documents/KiCad/Custom Components/ESP32-S3-DEVKITC-1-N8R2/`. The footprint and
symbol are embedded in the board and schematic, so the project opens without that library. Only the DevKit's 3D model
needs it.

## Firmware

[`firmware/`](firmware/README.md) is PlatformIO firmware for the Glyph S3 controller. It drives the four motors with
ramping, a failsafe and over-current trips, reads the BNO055 and INA226, and runs the NeoPixel strips. The rover
serves a web interface for teleoperation, live motor current and H-bridge state, battery, and a 3D view of the IMU.
The same JSON protocol works over Wi-Fi, USB and a UART on J6, and J6's CAN pins can also be switched to CAN or an
I2C slave. It joins `HomeHub` by default and hosts its own `Tink` network when it can't. See
[`firmware/README.md`](firmware/README.md).

## Jetson teleop

[`jetson/teleop.py`](jetson/README.md) drives the rover from a terminal on the Jetson (the Glyph on USB) and records
the OAK-D's colour, depth and stereo pair together with the rover's telemetry to a Rerun `.rrd` file. Recording starts
and stops with a key, separately from driving. `jetson/teleop_web.py` is the same in a browser: a 1080p live view
while the OAK records 4K. See [`jetson/README.md`](jetson/README.md).

## Simulation

[`simulation/`](simulation/README.md) is an Isaac Sim 6.2 simulation of the UGV in a procedural city. The robot
has its real dimensions, and an OAK-D Lite stereo camera feeds stereo visual SLAM (cuVSLAM) and Nav2 to reach a goal
while avoiding obstacles. The same ROS 2 stack is meant to run on the Jetson Orin Nano, with the ESP32 taking
`/cmd_vel`. It runs on a Linux PC with an NVIDIA RTX GPU; see [`simulation/README.md`](simulation/README.md).
