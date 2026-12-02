# OAK-D Lite → Rerun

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

Notes
- Written for depthai v3. The v2 API is different, so don't install `depthai<3`.
- On Linux, add the Luxonis udev rule once or the device won't open:
  `echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="03e7", MODE="0666"' | sudo tee /etc/udev/rules.d/80-movidius.rules && sudo udevadm control --reload-rules && sudo udevadm trigger`
- Use a USB3 port and cable. On USB2 the streams arrive at a lower frame rate. The script prints which link speed it got.
