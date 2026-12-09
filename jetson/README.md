# Jetson teleop + recorder

`teleop.py` drives the rover from a terminal on the Jetson (directly or over SSH) and saves what the robot sees to a
[Rerun](https://rerun.io) `.rrd` file. The Glyph controller is plugged into the Jetson's USB, and so is the OAK-D.
Nothing is streamed. Driving and recording are separate: start and stop a recording with `r` at any time, whether
the rover is moving or not, and drive with or without a recording running.

```
  UGV TELEOP   22:19:43                                                                         ● REC 00:02
╭─ ROVER ─────────────────────────────────────╮╭─ DRIVE ─────────────────────────────────────────────╮
│ link  ● /dev/ttyACM0   20 Hz                ││ throttle ▕            ┃████████    ▏ +0.70          │
│ state  ARMED  driver usb  · allowed any     ││ turn     ▕            ┃████        ▏ +0.35          │
│ batt  ▰▰▰▰▰▰▰▱▱▱  71%  11.80 V    3.2 A     ││ speed     ▰▰▰▰▰▰▰▰▰▰▰▰▰▰▰▰▰▰▱▱▱▱▱▱▱   70%           │
│ imu   hdg  57.5°  roll  +0.5°  pitch  -1.2° ││ mode       HOLD  drives while a key is held         │
│ motor  duty                amps  state      ││    q    w    E      arrows work too                 │
│ M1        │██████ +1.00    5.2  run         ││    a    s    d      space = stop                    │
   ...  camera, recording, keys and log panels below
```

## Web version: `teleop_web.py`

The same panels and keys in a browser, with the live colour feed. Run it on the Jetson and open
`http://<jetson-address>:8000` on a laptop or phone on the same network:

```bash
python teleop_web.py                 # serves on port 8000
python teleop_web.py --record        # start recording straight away
python teleop_web.py --no-camera     # drive only
```

- **Smooth driving.** Browsers report real key presses and releases, so the rover drives exactly while a key is
  down. You can hold `w`+`a` / `w`+`d` to drive in an arc. The on-screen pad works by touch too. If a tab is
  closed, hidden or loses its connection, its keys are released within 0.5 s.
- **1080p to watch, 4K to keep.** The OAK's colour camera runs two outputs, and the OAK's own encoders do the video
  work. 3840x2160 goes to its H.264 encoder and is saved as is. 1920x1080 goes to its JPEG encoder and is sent to
  the browser. The Jetson never decodes or re-encodes a frame.
- **Nothing waits on anything else.** Each browser only ever gets the newest frame, so a slow Wi-Fi link shows
  fewer frames instead of falling behind. The recording is written on its own thread, and drive commands go out on
  another.
- **A recording** (`r`) is one `.rrd` file with the 4K video (`camera/rgb`, H.264 straight from the OAK) and all
  the rover telemetry. At the default 20 Mbit/s, 4K is about 2.5 MB/s.
- **Recordings panel:** every `.rrd` in `~/ugv_recordings`, newest first, with its date, start time, length and size,
  and a download button. Free disk space is shown next to it. The recording in progress shows *recording…* and
  becomes downloadable once it's saved.
- **If the OAK crashes** (X_LINK_ERROR, "Device … has crashed"), the script restarts it with lighter settings, one
  step at a time, and the Log says which: a 720p view, then 15 fps, then a 1080p recording. If the camera
  reconnects but sends nothing for 4 s, it's restarted as well. Driving and the page carry on throughout.
- Options: `--record-size 3840 2160`, `--preview-size 1920 1080` (`1280 720` for a weak Wi-Fi link),
  `--bitrate 20000` (kbit/s), `--fps 24`, `--http-port 8000`.
- **Can't open the page from another machine?** The script prints the addresses to use when it starts. On the
  Jetson, `curl -I http://localhost:8000` should answer `200 OK`. If it does but the laptop can't connect, check
  that the laptop is on the same network (`ping <jetson-address>`) and that no firewall blocks the port
  (`sudo ufw allow 8000/tcp` if `sudo ufw status` says active).
- The OAK on **USB 2** still works, because only compressed video crosses the cable. USB 3 gives more headroom.

Tested on a Mac with a simulated board and a software camera. That camera made real 4K H.264 and 1080p JPEG at
24 fps and fed them through the same code as the OAK. Results, while recording 4K and driving from a headless
browser, with a second very slow client also watching: the feed showed 24 fps, the recording kept every frame,
and drive commands went out every 50 ms (worst gap 60 ms). The OAK pipeline itself is not yet tested on hardware.

## Setup (once, on the Jetson)

```bash
cd jetson
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt

sudo usermod -aG dialout $USER     # serial port access; log out and in again
# OAK-D udev rule (same as camera/README.md)
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="03e7", MODE="0666"' | sudo tee /etc/udev/rules.d/80-movidius.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

If the port keeps disappearing right after you plug the Glyph in, ModemManager may be probing it:
`sudo systemctl disable --now ModemManager`.

## Run

```bash
python teleop.py                     # finds the Glyph (Espressif USB id) and the OAK-D
python teleop.py --record            # start a recording straight away
python teleop.py --no-camera         # drive only (and record telemetry)
python teleop.py --port /dev/ttyTHS1 --tel-hz 5    # over the J6 UART instead of USB
```

The terminal must be at least 84 x 31. The board starts disarmed: press `g` to arm.

| Keys | |
|---|---|
| `w a s d` / arrows | drive while held. `q e` forward arcs, `z c` backward arcs |
| `space` | stop (stays armed) |
| `g` / `b` / `x` | arm / disarm / emergency stop (`g` also clears an e-stop) |
| `1`-`9`, `0` | speed 10 %-90 %, 100 %. `-` `=` step it by 5 % |
| `l` | latch mode: a drive key keeps driving until `space` or another key |
| `r` | start / stop a recording. Each start makes a new file |
| `m` | drop a numbered marker into the recording's log |
| `Ctrl+C` | quit. Stops and disarms the rover, and closes the recording properly |

**How "hold" works.** The Drive panel's *input* line shows which of two modes the script is using:

- **● key press + release:** terminals that speak the kitty keyboard protocol (kitty, WezTerm, Ghostty, foot,
  iTerm2, Alacritty) report real key releases. The rover drives exactly while a key is down and stops the moment
  it's let go. You can hold two keys at once: `w`+`a` / `w`+`d` drive in an arc. Over SSH, it's your laptop's terminal
  that counts. The script turns this on by itself when the terminal answers; `--no-kitty` turns it off.
- **◐ auto-repeat:** other terminals (GNOME Terminal, macOS Terminal, tmux, the Linux console) only send key presses.
  A held key auto-repeats, and the rover drives while repeats keep arriving. The script learns how repeats really
  arrive and waits for the slowest recent gap, so lag over SSH or Wi-Fi doesn't break the motion. It waits from
  0.15 s to 0.7 s (`--hold-repeat`, `--hold-max`), and the panel shows the current value. A single tap drives for about
  the keyboard's repeat delay. If you want driving to be exact, use one of the terminals above.

Either way, the board stops by itself if no command arrives for 0.5 s (`ctrl.timeout`).

**If driving stutters,** the Drive panel's *health* line shows which part is at fault:

| Shows | Means | Fix |
|---|---|---|
| `key stalls` going up, with a *Key repeats paused ... ms* line in the log | key repeats from the terminal arrive late (SSH or Wi-Fi lag). The rover stops until they resume | a terminal with key releases (above), wired network or Jetson Wi-Fi power saving off (`sudo iw dev wlan0 set power_save off`), `--hold-max 1.0`, or latch mode (`l`) |
| `gap` above ~150 ms, or `cmd/s` well under 20 | the Jetson is too busy to send commands on time | lower `--fps`, `--no-depth`, close other programs |
| `failsafe` going up while `gap` stays small | commands reach the board late or not at all | check the USB cable / hub; flash the latest firmware |

Driving runs on its own thread, and recordings are written from a queue. A slow disk can't hold up driving: at worst
camera frames are dropped, and the Recording panel shows how many.


## Recordings

Files go to `~/ugv_recordings/teleop_YYYYmmdd_HHMMSS.rrd` (`--out` to change). Open them with `rerun FILE.rrd`. Everything
is on one wall-clock timeline, `time`. The camera's timestamps are the OAK's host-synced ones, so frames line up with the
rover telemetry.

| Entity | What |
|---|---|
| `world/rover` | orientation from the board's BNO055; the camera sits on it (`--cam-xyz` sets where) |
| `world/rover/camera/rgb`, `.../depth` | colour (JPEG) and depth aligned to it (16-bit mm, shown as a point cloud in 3D) |
| `stereo/left`, `stereo/right` | the mono pair, with their pinholes. JPEG by default, raw with `--lossless` |
| `oak/imu/accel`, `oak/imu/gyro` | the OAK's IMU at 200 Hz, if it has one |
| `rover/cmd` | throttle and turn sent |
| `rover/motors/{target,duty,amps}` | per motor |
| `rover/imu/*`, `rover/power/*`, `rover/state` | BNO055, INA226, armed / e-stop / failsafe |
| `log` | board log, acks, keys (arm, stop...), markers |
| `calibration` | the OAK's full calibration as JSON, for stereo / VSLAM work later |

Size at the defaults (24 fps, JPEG 90, depth on) is about 8-15 MB/s, mostly depth. `--no-depth` makes it much smaller.
`--lossless` makes it much bigger. The Recording panel shows the live size and rate. Other options: `--fps`, `--jpeg`
(0 = raw), `--preset ROBOTICS`, `--speed`, `--turn`. `python teleop.py -h` lists them all.

### "Failed to decode frame ... exceeds file size"

The file is cut off: it was copied while it was still recording, the copy didn't finish, or the script was killed
before it closed the file (power loss, `kill -9`). Copy a file only after the Recording panel says *not recording*.
Since the latest version, an SSH drop, a closed terminal or `kill` still close the file properly. Running the script
inside `tmux` also keeps a recording going through an SSH drop.

A cut-off file can be repaired. This keeps everything up to the cut:

```bash
rerun rrd filter broken.rrd -o fixed.rrd     # same on Windows: rerun rrd filter C:\path\broken.rrd -o C:\path\fixed.rrd
rerun rrd verify fixed.rrd
```

`rerun` comes with `pip install rerun-sdk`. Use the same version as the Jetson (`pip show rerun-sdk` there).

## ProxiMesh mesh relay (`--mesh-relay`, optional)

Off unless you pass the flag. With it, `teleop.py` and `teleop_web.py` also carry the messages of ProxiMesh's
`proximesh_ros` package to the Glyph, over the serial link they already hold (two programs can't open one port). That
package reads the UWB tag on the Jetson, and the Glyph's mesh link sends the rover's position on to the rest of the
mesh.

```bash
python teleop.py --mesh-relay
python teleop_web.py --mesh-relay
```

- **Loopback only.** The relay takes `{"t":"mesh","op":"pos",...}` and `{"t":"mesh","op":"status"}` on UDP
  `127.0.0.1:47830`, and sends the board's `{"t":"mesh",...}` answers to `127.0.0.1:47831`. Everything else is
  dropped: drive, arm, stop, settings and the mesh's own `on`, `off`, `hold`, `release`, `zone_on` and `zone_off`. It
  can't move the rover. At most 30 messages a second go through.
- **Driving comes first.** The relay has its own thread, never the drive thread, and writes one short line (about
  130 bytes) at a time. On quit it stops before the rover is stopped and disarmed, then prints its counters
  (`Mesh relay: {...}`). `slow_sends`, writes that took over 20 ms, should be 0.
- **Firmware.** The Glyph must run the `glyph_mesh_zone` environment (see
  [`firmware/MESH-LINK.md`](../firmware/MESH-LINK.md)). It holds the motors at zero until the mesh coordinator's
  `run_enable` arrives. To drive without a coordinator, send `{"t":"mesh","op":"zone_off"}` from another link, e.g.
  `curl -X POST http://ugv.local/api/cmd -d '{"t":"mesh","op":"zone_off"}'`; it lasts until the board restarts. On
  the stock firmware, every relayed message shows up in the Log as *mesh: refused Unknown command: mesh*.
- On the ProxiMesh side, launch `proximesh_ros` with `glyph_link:=relay` and no `glyph_port`.
  `teleop_mesh_relay.py` is a copy of ProxiMesh's `platform/ros2/proximesh_ros/integration/teleop_mesh_relay.py`
  (standard library only): update it from there rather than editing it here.

## Notes

- The camera always runs, so you can see its frame rate. It only encodes and saves frames while recording. If it's
  unplugged or busy (another program has it), the script retries every 3 s, and driving is not affected.
- The serial port reconnects on its own if the Glyph resets or is unplugged.
- The port is opened with DTR on and RTS off: on the ESP32-S3's USB-Serial/JTAG, RTS with DTR off resets the chip.
- Tested against a simulated board (drive, arm, e-stop, record, markers, quit). Not yet run on the real rover or with
  a real OAK.
