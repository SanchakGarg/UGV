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
python teleop_web.py --no-camera     # start with the camera off (turn it on from the page)
```

- **Smooth driving.** Browsers report real key presses and releases, so the rover drives exactly while a key is
  down. You can hold `w`+`a` / `w`+`d` to drive in an arc. The on-screen pad works by touch too. If a tab is
  closed, hidden or loses its connection, its keys are released within 0.5 s.
- **The camera only works when it has to**, because every job costs the OAK power, and on a weak port too much
  makes it brown out and crash:

  | situation | what the OAK does |
  |---|---|
  | nobody watching, not recording | nothing: the camera isn't running (it stops 10 s after the last viewer leaves) |
  | someone watching | one output, 2K (2560x1440) by default, into one H.264 encoder |
  | recording | the same H.264 stream, plus stereo depth (10 fps by default) |

  There's no second resolution and no JPEG encoder. The browser plays the **same H.264 frames** that get
  recorded: the Jetson repackages them as fragmented MP4 (no decoding or re-encoding, needs `pip install av`), and
  the browser decodes them itself (Media Source Extensions: Chrome, Edge, Firefox, Safari, iPhone on iOS 17.1+).
  Starting or stopping a recording restarts the camera to add or drop depth, so the view pauses for a few seconds.
- **`r` waits for the camera.** The camera may be resting or need that restart, which takes a few seconds, so `r`
  shows *waiting for camera…* and the file opens at the camera's first keyframe. Every recording starts with video
  and depth, never with seconds of telemetry only. Press `r` again to cancel. If the camera isn't up within
  20 s, the recording starts anyway without video, and the Log says so.
- **Nothing waits on anything else.** A browser on a slow link skips ahead to the next keyframe (one a second)
  instead of falling behind. The live view needs about the bitrate (12 Mbit/s by default) from the network; lower
  it in Settings for a weak Wi-Fi link. The recording is written on its own thread, and drive commands go out on
  another.
- **A recording** (`r`) is one `.rrd` file with the colour video (`camera/rgb`, H.264 straight from the OAK),
  stereo depth, and all the rover telemetry. The default is **2K (2560x1440) at 12 Mbit/s with depth at 15 fps**:
  less than half of 4K's pixels, so the OAK has headroom to run the encoder and the stereo together (4K plus
  15 fps depth stalled its encoder on USB 2). 4K is still in Settings.

  | resolution | video (at its bitrate) | + depth 15 fps | per minute | per hour |
  |---|---|---|---|---|
  | 3840x2160 (4K), 20 Mbit/s | 2.5 MB/s | 0.5 MB/s | ~180 MB | ~11 GB |
  | **2560x1440 (2K), 12 Mbit/s** | 1.5 MB/s | 0.5 MB/s | **~120 MB** | **~7 GB** |
  | 1920x1080, 8 Mbit/s | 1.0 MB/s | 0.5 MB/s | ~90 MB | ~5.5 GB |
  | 1280x720, 4 Mbit/s | 0.5 MB/s | 0.5 MB/s | ~60 MB | ~3.5 GB |

  Depth is about 35 kB a frame with the `DEFAULT` preset (measured); the noisy `*DENSITY` presets were about
  180 kB. The OAK's video can run over its bitrate in busy scenes (a 4K test came out at about 4.7 MB/s), so
  leave some room.
- **Record from the rover's own page.** With the latest firmware on the Glyph, its web page (the one the ESP
  serves over its Wi-Fi) shows a record chip in the top bar while `teleop_web.py` is running (in tmux or
  anywhere). It shows *Record · camera resting*, then *Starting… · waiting for the camera*, then a red
  *REC 01:23 · camera + depth*. Tapping it starts or stops the Jetson's recording exactly like `r` here: the board
  passes the tap to the Jetson over the USB cable (`rec` → `host_cmd`), and the Jetson reports back twice a second
  (`host`). If the Jetson stops answering, the chip greys out to *Jetson · not responding* within 3 s. Older
  firmware just doesn't show the chip; the Log here says once that it needs flashing.
- **Recordings panel:** every `.rrd` in `~/ugv_recordings`, newest first, with its date, start time, length and size,
  and a download button. Free disk space is shown next to it. The recording in progress shows *recording…* and
  becomes downloadable once it's saved.
- **Hide the live view** with `v` (or the button under the feed). That only stops the stream to *your* browser
  (remembered across reloads). A recording carries on as before. If nobody else is watching and nothing is
  recording, the camera rests.
- **Restart camera** starts the OAK again with the full settings. When frames stop, the feed is greyed out and says
  why (starting, or crashed and restarting). With `--no-camera` the camera starts off, and *turn camera on* starts it.
- **The OAK runs in its own process** (`oak_camera.py`). When the OAK crashes, depthai can abort the whole Python
  process ("Failed to boot device!", `terminate called…`, core dumped). Now only the camera process dies, and
  the web page, driving and the recording carry on. The camera is started again 3 s later.
- **If the OAK keeps crashing** (X_LINK_ERROR, "Device … has crashed", an abort), it's restarted with lighter
  settings, one step at a time, and the Log says which: colour 15 fps, then colour 1080p, then (last) no depth.
  Depth keeps its rate until that last step. If the
  camera connects but sends nothing for 4 s, it's restarted as well. A recording keeps going through a camera
  restart, and its video resumes at the next keyframe.
- **Depth.** A recording also has stereo depth: 640x360 16-bit millimetres, aligned to the colour camera
  (`world/rover/camera/depth`, lossless PNG), and the OAK's full calibration (`calibration`). The camera's pinhole
  and its mount on the rover (`--cam-xyz`, default 0.15 0 0.10 m) are logged too, so the *3D* view shows the depth
  as a point cloud in front of the rover box, turning with the IMU. The default is 15 fps, about 0.5 MB/s on top of the video. The stereo cameras only run while
  recording. Turn it off with `--no-depth` or in Settings. If the OAK keeps crashing, the last fallback step
  drops depth.
- **Settings panel.** Max fps, resolution, bitrate, depth and depth fps, speed,
  turn scale, command rate, key timeout, telemetry rate, whether the camera is on and recording starts at launch,
  and the recordings folder. *Save & apply* checks the values, applies them now (camera settings restart the
  camera), and saves them to `jetson/settings.json`. The next start uses that file as its defaults. A flag on the
  command line still wins for that run, and `--settings other.json` uses another file. Speed changes from the
  keys are saved too. The OAK does at most 30 fps above 1080p (2K, 4K) and 60 fps at 1080p and below.
- Options: `--record-size 2560 1440` (or `3840 2160`, `1920 1080`), `--bitrate 12000` (kbit/s), `--fps 24`,
  `--depth-fps 15`, `--no-depth`,
  `--http-port 8000`.
- **Can't open the page from another machine?** The script prints the addresses to use when it starts. On the
  Jetson, `curl -I http://localhost:8000` should answer `200 OK`. If it does but the laptop can't connect, check
  that the laptop is on the same network (`ping <jetson-address>`) and that no firewall blocks the port
  (`sudo ufw allow 8000/tcp` if `sudo ufw status` says active).
- **Crashes again and again? It's almost always power.** The log line `Camera: OAK-D-LITE USB HIGH` means USB 2,
  and a USB 2 port gives only 500 mA. The OAK can draw more than that when its camera, encoder and stereo run, browns
  out and resets: that is the "has crashed" / X_LINK_ERROR. Plug it into a **USB 3 (blue) port**, which should
  then say `USB SUPER`, or use a powered USB hub or a Y-cable with extra power. A short, good USB 3 cable helps
  too.

Tested on a Mac with a simulated board and a software camera that made real 4K H.264 (and depth) at 24 fps through
the same code as the OAK, watched in WebKit. Results: the camera stayed off until the page was opened, and stopped
10 s after the view was hidden. The 4K live view played about 0.2 s behind. Depth ran only while recording, and the
recording verified clean. A very slow viewer skipped to keyframes without the server buffering anything. Drive
commands went out every 50 ms. When the camera process was made to abort (as depthai does), the page and driving
carried on. The OAK pipeline itself is not yet tested on hardware.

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

### The video says "failed to decode" / "can't find ffmpeg"

The video in a recording is H.264, exactly as the OAK made it. Rerun's desktop viewer decodes H.264 with
**FFmpeg**, which has to be installed on the computer you watch on (not the Jetson):

- Windows: `winget install --id Gyan.FFmpeg -e`, then close and reopen the terminal and Rerun
- macOS: `brew install ffmpeg`
- Ubuntu: `sudo apt install ffmpeg`

Check with `ffmpeg -version`. If Rerun still can't find it, set the path to `ffmpeg.exe` in the viewer's Settings
(*Video* → *FFmpeg path*). Or open the file in the browser viewer, which decodes with the browser:
`rerun --web-viewer teleop_….rrd`.

### What's in a recording? `rrd_check.py`

```bash
python rrd_check.py ~/ugv_recordings/teleop_20261209_150000.rrd
```

For the video and the depth: number of frames, frame rate, and gaps. For the depth it also shows how many pixels
have a depth value, overall and per half of the picture (left/right/top/bottom), and the distances seen. Depth is
0 (missing) where it's closer than about 35 cm (the OAK-D Lite's minimum), on plain surfaces with no texture to
match (white walls, smooth floor), in bright sun or darkness, and in a strip at the left edge that only one mono
camera sees.

Two settings help: **depth style** (`--depth-preset`; the default `DEFAULT` is balanced; `ROBOTICS` and the
`*ACCURACY` presets keep only sure pixels; the `*DENSITY` presets fill more of the picture, but a test indoors gave
streaks and speckles on the floor and plain panels, and "distances" over 11 m: compare with `rrd_check.py`'s noise
figure) and **close range**
(`--depth-close`, extended disparity: depth from about 20 cm instead of 35 cm, at some extra work for the OAK).
Plain walls stay empty on an OAK-D Lite whatever the settings: it has no IR dot projector to give them texture.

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
