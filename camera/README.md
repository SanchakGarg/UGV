# OAK-D Lite → Rerun

Two scripts: `oak_rerun.py` streams the raw camera data, and `oak_reconstruct.py` builds a 3D model of a space.

## Live feed: `oak_rerun.py`

`oak_rerun.py` connects to a Luxonis OAK-D Lite over USB and streams it live to a [Rerun](https://rerun.io) viewer:
the colour image, depth aligned to it (also shown as a 3D point cloud), both mono cameras, the IMU (on units that have one),
and device health: chip temperature, CPU load, and the frame rate of each stream.

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt

python oak_rerun.py                      # opens the viewer
python oak_rerun.py --save run.rrd       # record instead; replay with `rerun run.rrd`
python oak_rerun.py --connect 192.168.1.20:9876   # send to a viewer on another machine
python oak_rerun.py --fps 15 --no-3d --jpeg 80    # lighter on a slow host / USB2 link
```

Other options: `--preset ROBOTICS` (stereo tuning), `--device <id>` (several OAKs connected). `python oak_rerun.py -h` lists all of them.

## 3D model of a space: `oak_reconstruct.py`

Walk the camera slowly around the room. The model grows live in Rerun, showing the coloured voxel map, the camera path,
and a tracking plot. Press Ctrl+C to stop, and the volume is turned into a mesh.

```bash
python oak_reconstruct.py --out room              # saves room.ply (mesh) + room_points.ply
python oak_reconstruct.py --voxel 0.01 --depth-max 2 --out desk   # finer, for a desk or an object
python oak_reconstruct.py --save scan.rrd         # keep the whole session as a Rerun recording
```

How it works: colour and depth are synced on the camera. Each frame is aligned to the latest keyframe with Open3D's
RGB-D odometry (colour + depth, at half resolution). A new keyframe is taken every 10 cm / 8°. Each frame is then fused into a
TSDF voxel volume (2 cm voxels, depth 0.25–3 m by default). No IMU is needed. It runs at about 15 fps on an Apple-silicon CPU.
Open the `.ply` files in MeshLab, Blender or CloudCompare.

Getting a good scan:
- Move slowly and smoothly, and keep textured surfaces 0.3–3 m away in view. Bare walls, glass, mirrors and sky give the
  stereo and the tracker nothing to lock on to.
- If the console or the "Tracking" plot shows LOST, point the camera back at an area you've already scanned and hold still.
  It relocks against one of the last 30 keyframes, and nothing is fused in the meantime. The console shows why each frame was
  rejected: moving too fast, view changed too much, or alignment doesn't fit.
- Debugging a bad scan: `--debug` prints the tracking numbers for every frame. `--dump scan1` also saves the raw frames
  (colour JPEG + 16-bit depth PNG), and `--replay scan1 --debug` re-runs the reconstruction on them later, without the camera.
- Drift adds up over long loops, since there's no loop closure. For a whole floor of a building, use RTAB-Map
  (as in `simulation/`) rather than this.
- Tuning: `--preset HIGH_DETAIL` or `ROBOTICS` changes the stereo depth, `--track-scale 1.0` is slower but more accurate,
  and `--kf-dist` / `--kf-deg` set how often a keyframe is taken.

## Raw frame-rate test: `oak_fps.py`

No viewer and no windows, so it works over SSH. It counts the frames per second each stream delivers, the frames lost, and the
USB data rate. Use it to tell whether the camera/USB link or the host is the bottleneck.

```bash
python oak_fps.py                      # rgb + left + right + depth at 30 fps, 10 s
python oak_fps.py --streams rgb        # one stream at a time
python oak_fps.py --usb2               # force USB2 to compare
```

## Notes
- Written for depthai v3. The v2 API is different, so don't install `depthai<3`.
- On Linux, add the Luxonis udev rule once or the device won't open:
  `echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="03e7", MODE="0666"' | sudo tee /etc/udev/rules.d/80-movidius.rules && sudo udevadm control --reload-rules && sudo udevadm trigger`
- Use a USB3 port and cable. On USB2 the streams arrive at a lower frame rate. The script prints which link speed it got.
