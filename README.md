# UGV

Unmanned ground vehicle: electronics and design files.

## Circuit

### UGV Controller (`circuits/UGV_Controller`)

A single-sided controller board built around an **ESP32-S3-DevKitC-1-N8R2**. It drives four **BTS7960 (IBT-2)**
motor drivers, carries a **7Semi BNO055** IMU and an **INA226** power monitor, and has an expansion port.
It's a KiCad 10 project made for in-house laser etching: copper on the back only, every part on the front.

![3D render](circuits/UGV_Controller/docs/render_iso.png)

| Component side | Copper side |
|---|---|
| ![Top](circuits/UGV_Controller/docs/render_top.png) | ![Bottom](circuits/UGV_Controller/docs/render_bottom.png) |

- **Schematic:** [`docs/UGV_Controller_schematic.pdf`](circuits/UGV_Controller/docs/UGV_Controller_schematic.pdf)
- **3D model:** [`UGV_Controller.step`](circuits/UGV_Controller/UGV_Controller.step)
- **Gerbers:** [`UGV_Controller_gerbers.zip`](circuits/UGV_Controller/UGV_Controller_gerbers.zip)

**Board**
- 110 x 95 mm with 6 mm rounded corners, single-sided (B.Cu).
- 4 x M3 holes 4.5 mm in from both edges. No non-GND copper comes within 4.5 mm of a hole, so a nut or metal standoff can't short anything.
- Tracks: 1.0 mm for signals, 1.5-2.0 mm for power. Every bend is 45 degrees. GND pour on the copper side.
- **Checks:** DRC 0 violations, 0 unconnected pads, schematic parity clean. ERC 0 errors and 0 warnings.
- **3 wire links:** the only places where a crossing couldn't be avoided. They're marked W1-W3 on the silkscreen.

#### What's on it

| Ref | Part | Notes |
|---|---|---|
| U1 | ESP32-S3-DevKitC-1-N8R2 | On 2 x 1x22 female headers. USB ports at the top edge, antenna over a copper-free zone |
| J1-J4 | JST-XH 6P, one per corner | One BTS7960 / IBT-2 each, all four with the same pinout |
| U2 | 7Semi BNO055 (ES-12149) | On 1x6 + 1x4 female headers, on its own I2C bus |
| U3 | INA226 module | On a 1x8 female header. About 26 x 23 mm is kept free for the module (shown as a placeholder in the renders) |
| J6 | JST-XH 10P expansion | I2C, CAN TX/RX, USB D+/D-, 5V, 3V3, GND |
| J5 | 2P 5.08 mm screw terminal | 5 V in |
| D1 | 1N5819 | Feeds the DevKit's 5V pin, so plugging in its USB doesn't back-power the board |
| R3-R6 / R7-R10 / C3-C6 | 10k / 15k / 100 nF | Current-sense dividers: IS 0-5 V becomes 0-3 V at the ADC |
| R2 | 10k | Holds MOTOR_EN low while the ESP32 boots or resets |
| C1, C2 | 470 uF, 100 nF | 5 V input bulk and decoupling |
| D2, R1 | LED, 470R | Power LED on 3V3 |

#### Motor connectors J1-J4 (JST-XH 6P)

| Pin | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| Signal | VCC (+5V) | EN | GND | LPWM | IS | RPWM |
| Goes to on the IBT-2 | VCC | R_EN **and** L_EN | GND | LPWM | R_IS **and** L_IS | RPWM |

- **EN:** one GPIO (`MOTOR_EN`, GPIO14) enables all four drivers. It works as a master enable or software E-stop.
  Join R_EN and L_EN in the cable at the IBT-2 end.
- **IS:** join R_IS and L_IS in the cable. Only the active half-bridge reports current, so one wire per motor is
  enough.
- **VCC:** the IBT-2's logic supply, 5 V from J5. Most IBT-2 boards read the ESP32's 3.3 V PWM fine at 5 V. If one
  doesn't, feed that board's VCC from 3.3 V.
- **Motor power:** B+/B- and M+/M- go straight to the IBT-2 boards, not through this PCB.

| Motor | LPWM | RPWM | IS (ADC1) |
|---|---|---|---|
| M1 (J1, top-left) | GPIO13 | GPIO7 | GPIO8 |
| M2 (J2, top-right) | GPIO11 | GPIO9 | GPIO10 |
| M3 (J3, bottom-left) | GPIO1 | GPIO42 | GPIO2 |
| M4 (J4, bottom-right) | GPIO4 | GPIO6 | GPIO5 |

The pin order on the connectors is what lets the shared 5V / EN / GND lines run round the board edge on a single
layer, so keep it if you remake the board.

#### Expansion J6 (JST-XH 10P)

| Pin | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| Signal | SDA | SCL | CAN_TX | CAN_RX | GND | 3V3 | 5V | GND | USB D+ | USB D- |

- **I2C:** the INA226's bus, I2C1 (GPIO40 SDA, GPIO41 SCL). The BNO055 has its own bus because it clock-stretches.
- **CAN:** 3.3 V logic TX/RX (GPIO36 / GPIO35) for an external transceiver module such as the **SN65HVD230**.
  Don't use a TJA1050 module: its RX output is 5 V.
- **USB D+/D-:** the ESP32-S3's native USB (GPIO20 / GPIO19). It's the same USB as the DevKit's `USB` port, so use
  one or the other.

#### GPIO map

| GPIO | Function | GPIO | Function |
|---|---|---|---|
| 1 | M3 LPWM | 13 | M1 LPWM |
| 2 | M3 IS | 14 | MOTOR_EN (all four) |
| 4 | M4 LPWM | 16 / 17 | BNO055 SDA / SCL (I2C0) |
| 5 | M4 IS | 18 | BNO055 RST |
| 6 | M4 RPWM | 19 / 20 | USB D- / D+ |
| 7 | M1 RPWM | 35 / 36 | CAN RX / TX |
| 8 | M1 IS | 39 | INA226 ALERT |
| 9 | M2 RPWM | 40 / 41 | INA226 + J6 SDA / SCL (I2C1) |
| 10 | M2 IS | 42 | M3 RPWM |
| 11 | M2 LPWM | | |

**Free pins:** strapping pins 0, 3, 45 and 46; UART0 43/44 (wired to the DevKit's USB-serial); RGB LED 38/48; and
12, 15, 21, 37, 47.

- **BNO055:** VIN comes from 3V3, so its I2C pull-ups stay at 3.3 V. PS0, PS1 and ADD are left open, which gives I2C
  mode at address 0x28. INT isn't wired; read the sensor over I2C.
- **INA226:** VBS, IN- and IN+ are not connected on this board. Wire them on the module to the line you want to
  measure.

#### Building it

- **Fit the wire links first.** Some run under the DevKit or the BNO055 footprint.
  - **W1 (+5V):** top edge to J6's 5V pin.
  - **W2 (+3V3):** feeds the BNO055.
  - **W3 (GND):** goes to the INA226.
- **R3 sits under the DevKit** (it stands on 8.5 mm sockets). R10 and C6 sit under the edge of the BNO055. Solder
  them before the sockets go on.
- **Check the fit before etching.** Print the silkscreen at 1:1 and lay the BNO055, the INA226 and the DevKit on it
  to check the pin rows. The INA226 outline and its 3D model are placeholders (26 x 23 mm), so measure your module.
- **Calibrate the current sense in firmware:** amps per ADC volt depends on the IBT-2's IS resistor and the
  10k / 15k divider.

#### Files

| Path | What |
|---|---|
| `circuits/UGV_Controller/UGV_Controller.kicad_pro` | KiCad 10 project (schematic + PCB) |
| `circuits/UGV_Controller/lib/` | Project library: BNO055 and INA226 module symbols and footprints, plus the BNO055 STEP |
| `circuits/UGV_Controller/UGV_Controller_gerbers.zip`, `gerbers/` | B.Cu, B.Mask, F.SilkS, Edge.Cuts, drill + map |
| `circuits/UGV_Controller/laser/` | Mirrored laser SVGs: `*_engrave.svg` (copper to remove) and `*_cut.svg` (outline + every hole, red hairlines) |
| `circuits/UGV_Controller/UGV_Controller.step` | 3D model of the assembled board |
| `circuits/UGV_Controller/docs/` | Renders and the schematic PDF |
| `circuits/UGV_Controller/drc.txt`, `erc.txt` | Check reports |

The ESP32-S3-DevKitC-1 symbol, footprint and STEP model (SnapEDA) are installed in KiCad's global libraries as
`ESP32-S3-DEVKITC-1-N8R2` from `~/Documents/KiCad/Custom Components/ESP32-S3-DEVKITC-1-N8R2/`. The footprint and
symbol are embedded in the board and schematic, so the project opens without that library. Only the DevKit's 3D model
needs it.
