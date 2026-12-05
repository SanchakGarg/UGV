# UGV simulation: stereo VSLAM navigation in a city (Isaac Sim)

The UGV drives itself to a target location through a procedural city. Its only sense of position is
**stereo visual SLAM** from the OAK-D Lite, and it avoids obstacles it sees in the stereo depth.
There is no wheel odometry, because the controller board has no encoder inputs. Everything on the ROS 2
side is what would run on the Jetson Orin Nano. Isaac Sim stands in for the OAK-D Lite camera and for the
ESP32 + motors.

![City layout, seed 0](docs/city_seed0.png)

*Seed 0, top down. Start (cyan) and goal (magenta) are joined by the default route (yellow). Orange/red
marks are obstacles that aren't in the street map. Green lines are pedestrian paths.*

```
Isaac Sim 6.2 (city + box UGV)                          ROS 2 Jazzy (= the Jetson's job)
  OAK-D Lite: stereo L/R 640x480 30 Hz + camera_info ──► cuVSLAM ──► TF map->odom->base_footprint
  depth (left cam) ──► oak_depth (OAK-like noise) ──► depth_image_proc ──► /oak/points
  IMU, /clock, /joint_states                                  │
  /ground_truth/odom (scoring only)                           ▼
  ESP32 + motors: /cmd_vel ──► skid steer ◄── Nav2: prior street map + camera obstacles, MPPI
                                                              ▲
                                     go_to_goal (NavigateToPose, tracking watchdog, drift report)
```

**What the robot knows and doesn't know:**
- **Known:** a 2D map of the building footprints, like a street map. It's exported from the same city.
- **Not known:** parked cars, cones, barriers, bins, benches, lamp posts and walking pedestrians. The robot
  only finds these through the stereo depth.
- **No map at all:** `prior_map:=false` turns the street map off, so the robot explores blind.

## The robot

Everything comes from [`config/robot.yaml`](config/robot.yaml), the single source of truth. Both the Isaac
robot and the ROS URDF are built from it.

| Part | Simulated as |
|---|---|
| Chassis | White box, 250 W × 360 L × 100 H mm, bottom 20 mm off the ground, 4 kg |
| Wheels | 4 × Ø140 mm, 45 mm wide, one per corner, skid steer. Overall size 360 × 350 mm |
| Camera | OAK-D Lite on the front-top edge, level. Two global-shutter 640×480 cameras, 75 mm baseline, 73° HFOV (fx 432.5 px), 30 Hz. IMU in the camera body |
| Depth | Simulated depth, made OAK-like by `oak_depth`: 0.35-10 m, error growing with distance², random dropouts |
| Motors / ESP32 | `/cmd_vel` -> wheel speeds with an effective track width (`skid_track_factor`), torque-limited velocity drives |
| Jetson | The ROS 2 stack: cuVSLAM, depth -> point cloud, Nav2 |

## Folder layout

| Path | What |
|---|---|
| `config/robot.yaml`, `config/world.yaml` | Robot geometry and sensors; city seed, sizes, obstacles, pedestrians, spawn, goal, lighting, sim rates |
| `isaac/run_sim.py` | Isaac Sim entry point |
| `isaac/ugv_isaac/` | `layout.py` (seeded city), `textures.py` (procedural textures), `city_usd.py` and `robot_usd.py` (plain USD), `ros_graph.py` (ROS 2 OmniGraph), `pedestrians.py` |
| `ros2_ws/src/ugv_sim/` | ROS 2 package: launch files, Nav2/cuVSLAM config, URDF, prior maps, `oak_depth`, `go_to_goal`, `rerun_bridge` |
| `tools/gen_urdf.py` | robot.yaml -> `urdf/ugv.urdf` + `config/robot_generated.yaml` (footprint, speed limits, depth model) |
| `tools/preview_city.py` | Top-down PNG of a city seed (and its prior map with `--write-map`); no Isaac needed |
| `tools/build_stage.py` | Builds the whole stage with `usd-core` (no Isaac) and checks UVs, materials, joints and the camera vs. URDF match |

## What you need

- **Computer:** a Linux PC with an NVIDIA RTX GPU, Ampere (RTX 30xx) or newer. Ubuntu 24.04, 32 GB RAM or more. Windows 11 + WSL2 also works, see [Running on Windows + WSL](#running-on-windows--wsl).
- **NVIDIA driver 595 or newer.** Isaac ROS 4.6 needs CUDA 13.2.
- **[Isaac Sim 6.2](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/index.html):** the workstation
  install, giving a folder with `python.sh`. Below it's assumed to be `~/isaacsim`.
- **ROS 2 Jazzy**, plus the packages used here:
  ```bash
  sudo apt install ros-jazzy-desktop ros-jazzy-navigation2 ros-jazzy-depth-image-proc ros-jazzy-rtabmap-ros
  ```
- **Isaac ROS Visual SLAM 4.6 (cuVSLAM).** This is the last release for Jazzy, and it also runs on the Jetson
  Orin Nano (JetPack 7.2+). NVIDIA recommends their Docker mode; `baremetal` installs the same apt packages
  straight onto the PC:
  ```bash
  k=/usr/share/keyrings/nvidia-isaac-ros.gpg
  curl -fsSL https://isaac.download.nvidia.com/isaac-ros/repos.key | sudo gpg --dearmor | sudo tee -a $k >/dev/null
  echo "deb [signed-by=$k] https://isaac.download.nvidia.com/isaac-ros/release-4.6 noble main" \
    | sudo tee -a /etc/apt/sources.list.d/nvidia-isaac-ros.list
  sudo apt update && sudo apt install isaac-ros-cli
  sudo isaac-ros init baremetal      # or: docker
  sudo apt install ros-jazzy-isaac-ros-visual-slam
  ```
  If this gets in the way, skip it and use `vslam:=rtabmap` (RTAB-Map on the CPU) until it works.

Build the ROS package from the repo root:

```bash
source /opt/ros/jazzy/setup.bash
cd simulation/ros2_ws && colcon build --symlink-install && source install/setup.bash && cd ../..
```

## Run it

Use three terminals. Each one needs `source /opt/ros/jazzy/setup.bash` and
`source simulation/ros2_ws/install/setup.bash`, and the same `ROS_DOMAIN_ID` (default 0).

```bash
# 1. the simulator (first run also generates ~7 MB of textures into simulation/.cache/)
~/isaacsim/python.sh simulation/isaac/run_sim.py            # add --headless to skip the window

# 2. VSLAM + depth + Nav2 + RViz
ros2 launch ugv_sim bringup.launch.py

# 3. drive to the default goal and score VSLAM
ros2 run ugv_sim go_to_goal
```

- **Goal frame:** goals are in the VSLAM `map` frame. The origin is where the robot started, x is its starting
  direction, and y is to its left.
- **Default goal:** 22 m ahead, then a left turn at the crossing and 50 m up that street (`--x 22 --y 50 --yaw 90`).
  For any other seed, `run_sim.py` prints the exact command.
- **Other goals:** pick any point with `--x --y --yaw`, or click **2D Goal Pose** in RViz.

### First-run checklist

| Check | Expect |
|---|---|
| `ros2 topic hz /oak/left/image_rect` | ~30 Hz in sim time. Isaac only publishes a topic once something subscribes |
| `ros2 topic echo --once /oak/right/camera_info` | `d` all 0, `r` identity, `p[3]` ≈ -32.4 (= -fx × 0.075) |
| `ros2 topic echo --once /visual_slam/status` | `vo_state: 1` (tracking) |
| `ros2 run tf2_ros tf2_echo map base_footprint` | Updates, starts at 0 0 0 |
| RViz | Robot, prior map, costmaps, green ground-truth arrows under the yellow VSLAM path, orange points on obstacles |

At the end of a run, `go_to_goal` prints how Nav2 finished, where the robot really is, the VSLAM position error,
and that error as a percentage of the distance driven. Add `--log run.csv` for the whole trajectory.

### Rerun viewer (optional)

[Rerun](https://rerun.io) can show the run next to RViz, or instead of it. It shows:
- a 3D view: the prior map, the robot at its VSLAM pose, the VSLAM path (yellow) against the true path
  (green), the depth points and the Nav2 plan;
- the left, right and depth images;
- time plots of the VSLAM error, `cmd_vel` and the tracking quality.

Everything is on the simulation clock, so you can scrub back through a run. `rerun_bridge` subscribes to the
topics and sends them to the viewer. The viewer can run on another machine, for example Windows when ROS
runs in WSL.

`rerun-sdk` needs numpy 2, and ROS Jazzy's Python packages use Ubuntu's numpy 1.26. Install it in a venv that
can still see ROS:

```bash
python3 -m venv --system-site-packages ~/rerun_venv
~/rerun_venv/bin/pip install rerun-sdk
~/rerun_venv/bin/rerun --version        # the viewer must be this same version
```

1. Start the bringup with the bridge:
   ```bash
   ros2 launch ugv_sim bringup.launch.py rerun:=true rerun_python:=$HOME/rerun_venv/bin/python
   ```
   - Add `rviz:=false` to use Rerun alone.
   - The bridge opens a viewer when none is running.
   - If a viewer is already listening on TCP 9876, the bridge connects to it instead. That viewer can be a
     same-version `rerun` on another machine, such as Windows.
2. To record a run to a file instead of streaming it, then open it later with `rerun run.rrd`:
   ```bash
   ~/rerun_venv/bin/python $(ros2 pkg prefix ugv_sim)/lib/ugv_sim/rerun_bridge --ros-args -p save:=run.rrd
   ```

## Running on Windows + WSL

Isaac Sim runs natively on Windows, and the ROS 2 side runs in WSL2 (Ubuntu 24.04). This was tested on
Windows 11, with Isaac Sim at `D:\isaacsim` and the repo at `D:\Makerspace\UGV`. Change those paths to match your
machine. NVIDIA doesn't support Isaac ROS on WSL, so use `vslam:=rtabmap`.

### One-time setup

**1. Mirrored networking.** Windows and WSL share localhost.

In PowerShell (as administrator):
```powershell
Set-Content -Path "$env:USERPROFILE\.wslconfig" -Value "[wsl2]`nnetworkingMode=mirrored"
Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Allow
wsl --shutdown
```
Check it with `wslinfo --networking-mode` in WSL. It should print `mirrored`.

**2. A Fast DDS profile both sides read** (`D:\ros\fastdds.xml`).

This profile works around two limits of mirrored mode:
- Multicast from Windows doesn't reach WSL. So discovery uses fixed peers on 127.0.0.1.
- UDP packets over about 1500 bytes are lost. So messages are cut into 1400-byte pieces; without that, camera
  images never arrive.

In WSL:
```bash
mkdir -p /mnt/d/ros && cat > /mnt/d/ros/fastdds.xml <<'EOF'
<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>udp_localhost</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList>
      <maxInitialPeersRange>32</maxInitialPeersRange>
      <sendBufferSize>16777216</sendBufferSize>
      <receiveBufferSize>16777216</receiveBufferSize>
      <maxMessageSize>1400</maxMessageSize>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="localhost_participant" is_default_profile="true">
    <rtps>
      <userTransports><transport_id>udp_localhost</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
      <builtin>
        <initialPeersList>
          <locator><udpv4><address>127.0.0.1</address></udpv4></locator>
        </initialPeersList>
      </builtin>
    </rtps>
  </participant>
</profiles>
EOF
```

**3. ROS settings in WSL**, plus bigger UDP buffers:
```bash
cat >> ~/.bashrc <<'EOF'
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
export FASTRTPS_DEFAULT_PROFILES_FILE=/mnt/d/ros/fastdds.xml
EOF
echo -e "net.core.rmem_max=33554432\nnet.core.wmem_max=33554432" | sudo tee /etc/sysctl.d/90-ros-udp.conf
sudo sysctl --system
```

**4. The same ROS settings on Windows.** In Command Prompt, then open a new window so they take effect:
```bat
setx RMW_IMPLEMENTATION rmw_fastrtps_cpp
setx ROS_DOMAIN_ID 0
setx ROS_DISTRO jazzy
setx FASTRTPS_DEFAULT_PROFILES_FILE D:\ros\fastdds.xml
```
Also install the latest Microsoft Visual C++ Redistributable (x64). Isaac warns if it's too old.

**5. Packages and workspace in WSL.** Install the ROS packages from [What you need](#what-you-need), with
RTAB-Map instead of Isaac ROS. Then build:
```bash
mkdir -p ~/ugv_ws/src && ln -s /mnt/d/Makerspace/UGV/simulation/ros2_ws/src/ugv_sim ~/ugv_ws/src/ugv_sim
cd ~/ugv_ws && colcon build --symlink-install
```
If you want the Rerun viewer, also create `~/rerun_venv` as described in
[Rerun viewer (optional)](#rerun-viewer-optional).

### Every run

**Terminal 1: simulator** (Windows Command Prompt, not PowerShell). Wait until it prints the `go_to_goal`
line:
```bat
set "PATH=D:\isaacsim\exts\isaacsim.ros2.core\jazzy\lib;%PATH%"
D:\isaacsim\python.bat D:\Makerspace\UGV\simulation\isaac\run_sim.py
```

**Terminal 2: VSLAM + Nav2 + Rerun** (WSL). Wait for the `Odom: quality=...` lines and for Nav2 to start
(about 10 s):
```bash
cd ~/ugv_ws && source install/setup.bash
ros2 daemon stop
ros2 launch ugv_sim bringup.launch.py vslam:=rtabmap rviz:=false rerun:=true rerun_python:=$HOME/rerun_venv/bin/python
```
- **RViz instead of Rerun:** drop `rviz:=false rerun:=true rerun_python:=...`.
- **Both:** drop only `rviz:=false`.

**Terminal 3: drive to the goal** (WSL):
```bash
cd ~/ugv_ws && source install/setup.bash
ros2 run ugv_sim go_to_goal
```

**To stop:** press Ctrl+C in terminals 3 and 2, then close the Isaac window.

**After a `git pull`** that adds new commands or files, run `cd ~/ugv_ws && colcon build --symlink-install` again.

### If something doesn't connect

| Symptom | Cause / fix |
|---|---|
| `ros2 topic list` in WSL shows only `/parameter_events`, `/rosout` | The two sides use different DDS settings. Check that `echo %FASTRTPS_DEFAULT_PROFILES_FILE%` in the Isaac Command Prompt prints `D:\ros\fastdds.xml` (open a new window after `setx`). Then run `ros2 daemon stop` |
| `/clock` and `camera_info` arrive but `/oak/left/image_rect` has no rate | `maxMessageSize 1400` is missing from the profile. Restart the sim and the bringup after adding it |
| RTAB-Map says "Did not receive data since 5 seconds" | Same as the row above. Also check the simulation is playing in the Isaac window |
| `The filename, directory name, or volume label syntax is incorrect` | A PowerShell command (`$env:...`) was typed into Command Prompt, or a Command Prompt command (`%...%`) into PowerShell |
| Isaac log shows `[ext: isaacsim.ros2.bridge…] shutdown` right after `[ugv] first app update`, then "Simulation App Shutting Down" | Isaac was started from PowerShell, so the `set "PATH=…"` line did nothing. Use Command Prompt, or in PowerShell run `$env:PATH = "D:\isaacsim\exts\isaacsim.ros2.core\jazzy\lib;$env:PATH"` first |

## Options

| Where | Option | Effect |
|---|---|---|
| `run_sim.py` | `--seed N` | Another city. Pass the printed `map:=` to bringup |
| `run_sim.py` | `--pedestrians N` | Number of walkers (0 = none) |
| `run_sim.py` | `--headless`, `--save-usd city.usd` | No window / save the built stage |
| bringup | `vslam:=cuvslam\|rtabmap` | GPU cuVSLAM (default) or CPU RTAB-Map |
| bringup | `prior_map:=false` | No street map, pure exploration |
| bringup | `rviz:=false`, `nav2_delay:=8.0` | No RViz / seconds VSLAM gets before Nav2 starts |
| bringup | `rerun:=true rerun_python:=...`, `rerun_url:=...` | Stream to a Rerun viewer (see above) |
| `world.yaml` | `traffic`, `pedestrians`, `city`, `lighting` | Obstacle counts, walkers, city size, sun |
| `world.yaml` | `sim.loop_hz` | 60 by default. Use 240 for a 240 Hz IMU (cuVSLAM `tracking_mode: 1`, also set its `calibration_frequency`) |
| `robot.yaml` | Dimensions, masses, camera pose/tilt, speeds | Re-run `python3 simulation/tools/gen_urdf.py`, then rebuild the workspace |
| `cuvslam.yaml` | `tracking_mode`, ground constraint, `enable_localization_n_mapping` | Stereo vs. visual-inertial, flat-ground assumption, SLAM vs. odometry only |

### Tuning
- **Turning:** the robot may turn slower than commanded. Skid steer has to scrub the wheels sideways. Command a
  spin (`ros2 topic pub -r 10 /cmd_vel geometry_msgs/Twist "{angular: {z: 0.5}}"`) and compare the yaw rate in
  `/ground_truth/odom`. Then adjust `wheels.skid_track_factor` (or `friction_*` and `max_torque`).
- **VSLAM losing track:** it happens mostly in fast on-the-spot turns and when facing blank walls. Lower
  `limits.max_angular_speed`, or tilt the camera less.
- **Ground showing up as obstacles:** raise `min_obstacle_height` (0.08 m) in `nav2_params.yaml`.
- **Speed:** the sim may run slower than real time. That's fine, because every node uses sim time. Use
  `--headless` or a smaller window to speed it up.

## Moving to the real robot

| In the sim | On the robot |
|---|---|
| Isaac cameras -> `/oak/left/image_rect`, `/oak/right/image_rect` + `camera_info` | depthai-ros (`depthai_ros_driver`) publishing rectified left/right mono. Remap to the same topics. Check `camera_info` has R = identity and D = 0: cuVSLAM folds R into the extrinsics, and DepthAI has been reported to publish a bad R |
| `oak_depth` | The OAK's on-chip stereo depth. Feed it to depth_image_proc (or Isaac ROS's GPU `PointCloudXyzNode`) with decimation 2-4 |
| `/cmd_vel` -> DifferentialController -> wheels | The ESP32: v, ω -> left/right speed with the same effective track -> PWM to the four BTS7960s (left pair, right pair). Stop when no command arrives for 0.5 s. Connect over micro-ROS or a small serial bridge node on the Jetson |
| PC running cuVSLAM + Nav2 | Jetson Orin Nano 8 GB: JetPack 7.2+, Isaac ROS 4.6 (`release-4.6 noble-jetpack` repo), MPPI `batch_size: 1000` |
| `urdf/ugv.urdf` (generated) | Your URDF. Keep the frame names `base_footprint`, `base_link`, `wheel_*_joint`, `oak`, `oak_left/right_camera_optical_frame`, `oak_imu_frame`, or change them in `cuvslam.yaml` / `nav2_params.yaml` |
| `/ground_truth/odom` | Nothing. Test drift with a measured course instead |

## Limits of the simulation
- **Not yet run in Isaac Sim.** The Isaac side (`run_sim.py`, `ros_graph.py`) was written against the Isaac Sim
  6.2.0 source and docs. On a Mac only its Python logic could be tested, with stubbed Isaac modules. Everything
  else here was checked on the Mac: the city, textures, USD stage, URDF and YAML. If Isaac reports an API error
  on the first run, that's where to look.
- **Cameras are ideal.** Rectified pinhole: no lens distortion, motion blur, auto-exposure or rolling noise.
  Depth is rendered and then noised, not computed by stereo matching.
- **Simplified world.** Flat ground with no curbs or slopes. Simple box cars and capsule pedestrians that walk
  back and forth.
