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

- **The Jetson's load in the header:** CPU, GPU, memory (shared by CPU and GPU on a Jetson), the hottest
  temperature sensor and the free disk space in the recordings folder, every 1.5 s, read from `/proc` and `/sys`.
  A chip turns amber when it's getting high (CPU or GPU 80 %, memory 80 %, 75 °C, 8 GB of disk left) and red when
  it's close to the limit. On a narrow screen GPU and disk are hidden.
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
  30 s, the recording starts anyway without video, and the Log says so.
- **Nothing waits on anything else.** A browser on a slow link skips ahead to the next keyframe (one a second)
  instead of falling behind: a frame that has waited on the Jetson for more than 0.35 s is dropped, and the
  Jetson keeps only 64 kB per viewer in its network buffer (Linux otherwise lets it grow to seconds of video).
  The tag on the video shows the delay; hover it to see where the time goes (camera to Jetson, waiting on the
  Jetson, buffered in the browser). If it says *skipping*, the link can't carry the bitrate (12 Mbit/s by
  default): lower it in Settings. The recording is written on its own thread, and drive commands go out on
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
- **Speed and turn speed:** the Drive panel has both. Click a gauge to set it, or use the keys: `1`-`9`, `0` and
  `-` `+` for speed, `[` `]` for turn speed (how hard `a`/`d` turn, 5 % a step, separate from the forward speed).
  Once navigation has measured the rover's turning, the turn speed also shows in °/s. Both are saved, and
  navigation never goes faster than either (`--turn-speed 0.4` at start).
- **Navigation:** *Navigate* panel, `n` to turn it on, then tap where the rover should go: it drives there in a
  line, round what the camera sees in the way (no map is kept); `h` drives back to where navigation started. The rover's own page has a *Nav* chip for it too. See
  [Navigation](#navigation-go-to-a-point-navpy) below.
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
- **IMUs.** Every recording has the OAK's own IMU (accelerometer m/s² and gyro rad/s at 200 Hz, on the camera's
  clock, `oak/imu/*`) and the board's BNO055 (`rover/imu/*`, orientation in `world/rover`). The calibration is in
  every file too, with the IMU-to-camera extrinsics.
- **Focus.** The OAK-D Lite's autofocus hunts while the rover moves, which blurs the video and changes the
  intrinsics under SLAM. So by default the lens is locked where the OAK was calibrated (sharp from about 1 m out).
  *Settings → focus* (or `--focus`) can also lock it at a lens position 0-255 (bigger is closer) or turn autofocus
  back on (`--focus auto`).
- **Choose what a recording keeps.** The *Video* and *Depth* switches in the Recording panel (or `--no-video`,
  `--no-depth`, or the Settings checkboxes) pick what goes in the file, and they're saved. The OAK only runs what's
  needed: depth only starts the stereo cameras, video only starts the colour camera and encoder, and with both off
  a recording is telemetry only and the camera isn't started for it. The live web view still works with video off.
- **Settings panel.** Max fps, resolution, bitrate, depth and depth fps, speed,
  turn speed, command rate, key timeout, telemetry rate, whether the camera is on and recording starts at launch,
  and the recordings folder. *Save & apply* checks the values, applies them now (camera settings restart the
  camera), and saves them to `jetson/settings.json`. The next start uses that file as its defaults. A flag on the
  command line still wins for that run, and `--settings other.json` uses another file. Speed and turn speed
  changes from the keys or the Drive panel are saved too. The OAK does at most 30 fps above 1080p (2K, 4K) and 60 fps at 1080p and below.
- Options: `--record-size 2560 1440` (or `3840 2160`, `1920 1080`), `--bitrate 12000` (kbit/s), `--fps 24`,
  `--depth-fps 15`, `--no-video`, `--no-depth`, `--cam-xyz X Y Z`, `--nav-turn 0.5` (navigation's steering
  strength), `--http-port 8000`.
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

## Navigation: go to a point (`nav.py`)

Tell the rover where to go and it drives there in a straight line. If the camera sees something in the way, it
works out a path round it, then goes back to the straight line. It keeps **no map**: obstacles are what the OAK's
stereo depth sees now and saw a few seconds ago, and nothing is saved. To know where the goal is as it moves, it
tracks its own position with the same visual SLAM as
[`vslam.py`](#3d-map-and-path-from-a-recording-vslampy) (camera, depth, the OAK's IMU and the board's compass).

**Using it**

1. Start `teleop_web.py` as usual and open its page. Arm the rover (`g`, or hold *arm* on the rover's own page).
2. Turn navigation on: **`n`**, *start navigation* in the *Navigate* panel, the **Nav** chip on the rover's own page
   (the ESP's), or a code block (`host.send("nav", "start")`). The OAK restarts with depth and a small extra
   stream for navigation; a few seconds later the panel says *ready*. Where navigation started is the origin:
   x straight ahead, y to the left.
3. **Tap the panel** where the rover should go, or type a goal under it: *go [2] m ahead [0.5] m left ▶ go*,
   measured from where the rover is and the way it faces. The panel is drawn with +y up, not the rover's heading:
   the orange box is the rover and its white arrow is the way it faces (at the start that's to the right). The
   blue line is the way it's going: **solid** when it's the straight line, **dashed** when it's going round
   something, and the panel says which. Grey is floor it can see, white is an obstacle, dark red is too close to
   one for the rover to fit. Out of view, they fade within about 15 s. *back to start* (`h`) drives back
   to where navigation started; *cancel goal* stops it. Drag to look around, the wheel or ＋ / － to zoom, ◎ to
   follow the rover again.
4. From the rover's own page or a code block, `host.send("nav", "goto", 3, 0)` goes 3 m ahead and
   `host.send("nav", "home")` goes back. The *Jetson navigation buttons* example on its Code page puts those on
   the Lights page and colours the front strip by what navigation is doing.

Navigation drives only while the rover is armed, and **lets go of its goal as soon as a person drives**: a key or
the pad on this page, or the rover's own page. It also stops, and says why in the panel, when:
- it **can't see enough** to know where it is (blank wall, dark, camera covered) for more than 0.5 s: *lost*. It
  goes on once it sees features again;
- something is **closer than 40 cm in front**, in the latest depth frame: *blocked*. It looks for a way round at
  once;
- there's **no way round** what it sees: *blocked*;
- the goal is **inside something** (a box, a wall): it drives as close as it can and says *arrived (as close as it
  can get)*;
- the board is **e-stopped** (goal dropped) or **disarmed** (*waiting: arm the rover to go*);
- the commands stop arriving: the board's own failsafe stops the motors after 0.5 s.

**Recording a navigation run** (to look at it afterwards, or share it): start navigation, then press **`r`** (the
camera restarts once to add the video; navigation carries on), set a goal, and press **`r`** again when it's done.
While navigating, the video is recorded at most at 1080p and 15 fps (720p at 10 fps if the OAK crashes even
so): navigation already has it running depth and a second colour output, and 2K on top is the likeliest load to
crash it.
Besides the video, depth and IMU, the recording then has what navigation thought, about 5 times a second:
`nav/state` (ready, driving, blocked, …, with the reason), `nav/pose` (x, y, heading), `nav/goal`, `nav/cmd`
(the throttle and turn it wanted, before the page's speed limit; `rover/cmd` is what was actually sent),
`nav/tracking` (features matched, ms per frame) and `nav/status` (all of it, path included, as JSON).

**How it works** (once per camera frame, about 10-20 a second on the Jetson; `nav.py` explains each step)

1. **Where am I.** vslam.py's tracker: ORB features on a 640x360 colour frame, put in 3D with the stereo depth,
   matched against recent keyframes (PnP + RANSAC), with the OAK's gyro predicting the rotation and its
   accelerometer keeping gravity down. That's all it keeps of the past: where it is, not what it saw.
2. **What's in the way.** Five times a second, a depth frame becomes points around the rover. Points at floor
   height are floor, points from 6 cm above the floor to the rover's height (30 cm) are obstacles, anything higher
   (table tops) is passed under. They go into a small grid (5 cm cells, 16 m across, `window`) that moves with the
   rover. Every cell fades back to "unknown" (by 1/e every 10 s, `forget`), and the rays from the camera clear what
   it sees has moved at once. So in view, it's what the camera sees now. Out of view (a wall beside it, a box it
   has turned away from), it remembers for about 15 s, enough not to turn back into what it has just gone round.
3. **Which way.** The straight line to the goal, if it passes at least 15 cm more than the rover's radius (30 cm)
   from everything it sees (`straight_clear`). If not, A* at 10 cm finds a way round: within the rover's radius of
   an obstacle is off limits, cells near obstacles cost a little more (so it keeps some room), and places it can't
   see are allowed at a small extra cost (`unknown_cost`): it heads into them and looks when it gets there. It
   checks every second, and at once when something is less than 1 m ahead. As soon as the straight line is clear
   again it takes it.
4. **Drive.** Pure pursuit: aim at a point 0.5 m along the path, turn on the spot when that's more than 50° off to
   one side. There are no wheel encoders: only the camera's pose closes the loop.

**Tested** (on a Mac, not yet on the rover). In a simulation with a camera that sees only its 70°, 4 m cone, it
drove straight on open floor; went round a single box, a 2 m wide box, a box just off the line and two boxes in a
slalom, then back to the line; went through a 1 m gap in a wall and down a 1.2 m corridor in a straight line;
coped with 0.3 s of command delay; and reached a goal 30 m away past a box. It always kept 0.46 m or more between
its middle and anything (about 20 cm at its corners). With no memory at all (`forget=0`) it turned back into the
2 m box after going half round it, over and over: that's why it remembers what's out of view for a while.
Replayed on the 2-minute corridor recording, it tracked every frame (about 13 ms each) and always found a way to
the goal. Fed that recording live through `NavLink` (the worker process, as `teleop_web.py` runs it), it went
*ready* → *driving* (straight-line commands at the speed limit) → *arrived* 0.21 m from a goal 3 m ahead (there the
recorded drive moved the camera, not its commands: a check of the plumbing, not of the steering).

**Before the first run**

- **Measure where the camera sits** on the rover and pass it: `--cam-xyz 0.15 0 0.10` (m: forward, left, up from
  the rover's middle). The camera's height above the floor is found on its own.
- **Lift the wheels**, turn navigation on, tap a point a metre ahead: the wheels should turn forward.
- **Turning on your rover:** navigation sends the same `drive` commands as the keys (`x` > 0 turns right, like
  `d`). Steering strength is *Settings → navigation → steering strength* (`--nav-turn`, default 0.5), changeable
  while it drives.
- **Turn delay, measured on its own.** The pose it steers by is a few tenths of a second old by the time the wheels
  act (camera, depth, tracking, the 20 Hz drive loop, the board's ramp), and steering from where the rover *was*
  overshoots: a 90° turn swings to 180° and back, and straight lines zigzag. So while it drives, navigation
  compares the turn it asked for with the turn the tracker saw and finds the delay and the turning rate; then it
  steers from where the heading *will be* once the commands already sent have acted. The panel's tracking line
  shows where the time goes: `delay: camera → Jetson 12 ms, waiting 3 ms, tracking 15 ms, command → wheels turning
  350 ms (170°/s at full)`. Until it has seen a few turns (or with `predict` off in `OPTIONS`) it steers from the
  last pose as before.
- **Compass against drift.** The camera's heading is right from moment to moment but drifts over minutes; the
  board's BNO055 compass doesn't drift but is noisy and gets pulled off near steel and motors. So navigation learns
  the angle between where it started facing and magnetic north (a few steady seconds after it starts), then
  turns its heading a little toward the compass's each frame (10 s to close a gap, `compass_tau`). A gap that
  grows faster than 3°/s is the compass being disturbed: it's ignored until it comes back (after a minute, north
  is learnt again), and so is a gap over 30° (`compass_gate`).
  The panel shows *compass: ok (camera 2° off)*, *disturbed*, or *not calibrated (0/3)*: it's used only once the
  BNO055's magnetometer is calibrated **3/3**. In a replay with 0.2°/s of drift added it kept the heading within
  2° (11° without), and a 25° disturbance for 20 s moved it by less than 5°. `compass=False` in `OPTIONS` turns it
  off.
  **Calibrating the compass:** on the board's page, IMU section, with the rover's electronics on: pick the rover up
  and turn it slowly through a figure of eight, and in each direction (nose up, down, on each side) until *mag*
  shows 3, then press *Save calibration*. Do it in the room it drives in, away from big steel; the board restores
  it at every start (the magnetometer often needs a turn or two before it says 3 again).
- **Camera, for tracking:** exposure is limited to 8 ms (`--max-exposure`, Settings), so a turn smears less (in
  dim light the picture gets noisier instead: more light helps), and navigation's frames come at 20 fps
  (`--nav-fps`, Settings). Raise that only while `ms/frame` stays under 1000/fps.
- **Camera focal length (`FOCAL_SCALE` in vslam.py: 1.03).** The OAK-D Lite's colour lens stretches the picture
  toward its edges and the tracker doesn't undo that, so every turn looked 2-3% bigger than it was. Turning on the
  spot five times at a corridor crossing, it lost 8.5° of heading per turn and drew each wall as a fan, and the
  drive back came out 35° off the drive there; with the focal length 3% longer, 0.3-0.8° per turn, and the two
  line up. Another camera or picture size: record it turning on the spot a few times and replay that with
  `python nav.py REC.rrd --focal-scale 1.0` (then 1.03, 1.06, ...) and compare the drawn walls in Rerun as it
  turns: the right value keeps each wall in one place instead of smearing it into a fan.
- **Driving straight.** It steers at the point `lookahead` (0.5 m) ahead of where it is on the path. (Before, that
  point was measured from the path's nearest corner and stood still while the rover drove up to it, so the
  steering got sharper until the next plan, and the rover weaved even with a perfect pose.) Going round something,
  it keeps the way it's on unless it has come 35 cm off it, a new one is clearly cheaper by A*'s cost (shorter, or
  further from obstacles), something now blocks it anywhere along it, or the straight line is clear again
  (`path_keep`), so a new plan every second doesn't shift the line. Heading errors under 2° (`straight_tol`) aren't steered at.
- **What's too close to see.** The OAK-D Lite's stereo measures nothing nearer than ~36 cm from the camera, and
  the floor right in front is below the picture: a foot it drives up to vanishes from the depth about a hand's
  width before the bumper reaches it. It used to take that for a clear way and push on, and each depth frame
  erased the foot from what it had seen too. Now what it saw clearly (5 cm beyond `depth_min`, in two depth frames running)
  is remembered while it's too close to see (or beside the rover, within 1.5 m), counts in the check in front and
  stays in the grid however long ago it was seen; it's forgotten once the camera could see the place again and
  doesn't, or the rover stands there. The rays no longer clear what's known to be an obstacle within that range.
  In a test approaching a 10 cm foot, the old code lost it at 37 cm and had erased it within a second of waiting
  in front of it; the new one stops and keeps it until it's touching. Something that appears already that close (a foot stepped in front of it) is never seen at all:
  turn on *depth close* (Settings → camera: extended disparity, down to ~20 cm; navigation then remembers less).
  Something removed while too close to see keeps it waiting: drive it back a little.
- **The page keeps up on slow Wi-Fi.** The page's state used to go ten times a second whatever the link carried:
  on a weak connection the states queued up and the page showed the rover seconds late (in a test with a 50 kB/s
  link, 2-3 s and growing), with the Jetson idle. Now a browser whose last state hasn't left gets none until it
  has, so it always shows the newest (80 ms in the same test), and a slow phone doesn't hold up the laptop; the
  trail, the longest part, goes once a second.
- **Kept short:** a frame is steered from as soon as the IMU has caught up with it (it no longer waits for its
  depth, which arrives later: only a new keyframe waits for that), only the newest frame is used if they queue
  up, and a new command goes to the board at once instead of at the next 20 Hz tick. Most of what's left is the
  board and the motors: the board's *ramp* (`ctrl.ramp`, default 4 duty/s: a turn command reaches the motors over
  ~0.1 s, a reversal over ~0.2 s), then the wheels getting a skid-steer rover to turn. Raise the ramp to 8-10 on
  the board's settings page for a quicker response; don't turn it off (a reversal at full current can trip the
  over-current stop, and jerks blur the camera).
- **Why not the GPU:** depth is computed on the OAK and tracking takes the `ms/frame` shown in the panel (tens of
  ms), so the delay is in the camera pipeline and the motors, not in computing; a GPU wouldn't shorten it. Only if
  `ms/frame` climbs past ~60 would OpenCV's CUDA build help.
- **Speed:** navigation drives at the **Drive panel's speed and turn speed** and never faster: forward up to the
  speed, turning up to the turn speed. Start slow (20 %) in an open space with the e-stop to hand. If the rover
  doesn't turn on the spot at all, raise the turn speed a little (skid steer needs a push to start turning:
  navigation turns with at least `min_turn` in `OPTIONS` at the top of `nav.py`, but never more than the turn
  speed allows); if it turns too fast or still overshoots, lower the turn speed or the steering strength.

**What it can't do**

- **No memory of places.** It doesn't learn the room: send it somewhere it went before and it plans as if it
  were the first time. A dead end it can't see the end of (a U-shaped corner) it drives into, sees, and backs
  out of; something it saw more than ~15 s ago and can't see now isn't avoided until it sees it again.
- **Position drifts slowly.** Without a map to check against, the camera's position drifts a little with
  distance (much less with the compass for heading). Over a few metres this doesn't matter; after 50 m, a goal
  or "back to start" may be off by a metre or so.
- **Blind spots.** The OAK-D Lite sees depth from about 35 cm, and the floor from about 0.5 m in front. Something
  low that appears right in front (a foot, a cable) can be missed. Glass, mirrors, black or very thin things give
  no depth.

**Try it on a recording.** `nav.py` replays a drive through the same code and, at every frame, plans the way to
a goal from wherever the rover was, so you can see when it would go straight and when round:

```
python nav.py ~/Downloads/teleop_20261209_205214.rrd            # opens Rerun: what it sees, the way it would take
python nav.py FILE.rrd --goal 8 -2                               # the goal: 8 m ahead of the start, 2 m right
python nav.py FILE.rrd --no-viewer                               # just print it, and write FILE_nav.png
```

It prints how often the way was straight, and writes `FILE_nav.rrd` (to look at in Rerun) and `FILE_nav.png`
(the last frame).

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
| `rover/imu/{euler,gyro,accel,linacc,mag,calib}` | the board's BNO055 at the telemetry rate (`tel_hz`, up to 50): heading/roll/pitch °, gyro °/s, accel and linear accel m/s², magnetometer µT, calibration 0-3 (system, gyro, accel, mag) |
| `rover/power/*`, `rover/state` | INA226, armed / e-stop / failsafe |
| `log` | board log, acks, keys (arm, stop...), markers |
| `calibration` | the OAK's full calibration as JSON, for stereo / VSLAM work later |

Size at the defaults (24 fps, JPEG 90, depth on) is about 8-15 MB/s, mostly depth. `--no-depth` makes it much smaller.
`--lossless` makes it much bigger. The Recording panel shows the live size and rate. Other options: `--fps`, `--jpeg`
(0 = raw), `--preset ROBOTICS`, `--speed`, `--turn`. `python teleop.py -h` lists them all.

### 3D map and path from a recording (`vslam.py`)

On the laptop (or any PC with Python), for a recording made with video and depth on:

```
pip install numpy opencv-python av rerun-sdk
python vslam.py teleop_20261209_170445.rrd              # opens Rerun and builds the map live
python vslam.py teleop_20261209_170445.rrd --realtime   # ...at the speed it was driven
```

Rerun shows the map growing (a coloured point cloud per keyframe), the rover as a red dot and box drawing its
path, the camera's picture in its frustum, and how well tracking went. It also writes `FILE_slam.rrd` (open it
again later), `FILE_map.ply` (the fused cloud, for MeshLab / CloudCompare / Blender) and `FILE_trajectory.csv`.

It's RGB-D visual odometry with the IMU: ORB features on the colour video, put into 3D with the stereo depth,
each frame's pose solved against the last few keyframes, and the IMU (the OAK's own when the file has it, else
the BNO055) predicting the rotation, keeping gravity down, and carrying the pose over blurred frames. A keyframe's
depth may be up to 35 ms from its colour frame (the two cameras aren't synchronised); the IMU's rotation in
between is corrected for. Vision tracked 98% of the frames of the office drive (57 s, ~31 m) and 99% of the
corridor drive (2 min, ~75 m). There's no loop closure, so a long drive drifts a little. Options:
`--imu oak|bno|none`, `--voxel 0.03`, `--kf-dist`, `--every 3` and `--feat-width 640` (track like the Jetson does
for navigation), `--no-viewer`, `-h` for all. [`nav.py`](#navigation-go-to-a-point-navpy) uses the same tracker
live.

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

## Notes

- The camera always runs, so you can see its frame rate. It only encodes and saves frames while recording. If it's
  unplugged or busy (another program has it), the script retries every 3 s, and driving is not affected.
- The serial port reconnects on its own if the Glyph resets or is unplugged.
- The port is opened with DTR on and RTS off: on the ESP32-S3's USB-Serial/JTAG, RTS with DTR off resets the chip.
- Tested against a simulated board (drive, arm, e-stop, record, markers, quit). Not yet run on the real rover or with
  a real OAK.
