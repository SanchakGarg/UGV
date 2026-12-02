"""Stream a Luxonis OAK-D Lite to a Rerun viewer (https://rerun.io).

    python oak_rerun.py                    # opens a viewer (or connects to one already on port 9876)
    python oak_rerun.py --save run.rrd     # record to a file instead; open later with `rerun run.rrd`
    python oak_rerun.py --fps 15 --no-3d   # lighter: lower rate, skip the depth point cloud
    python oak_rerun.py --debug            # print what each stream sends and what Rerun receives
    python oak_rerun.py --no-blueprint     # let Rerun pick the layout (rules out a stale/broken layout)

What it shows, all on the camera's own clock (timeline "device"):
  world/camera/rgb      colour image (CAM_A), with the camera's calibrated pinhole in 3D
  world/camera/depth    stereo depth aligned to the colour image, also shown as a 3D point cloud
  mono/left, mono/right the two global-shutter mono cameras that feed the stereo
  imu/accel, imu/gyro   accelerometer and gyroscope, when the unit has an IMU (not all Lites do)
  device/               chip temperature, CPU load, and the rate each stream actually arrives at

Needs depthai v3 and rerun-sdk: `pip install -r requirements.txt`.
"""
import argparse
import time
from collections import defaultdict

import depthai as dai
import numpy as np
import rerun as rr
import rerun.blueprint as rrb

W, H = 640, 480  # colour + aligned depth size; OAK-D Lite mono sensors are 640x480 too


def blueprint(show_3d: bool, has_imu: bool) -> rrb.Blueprint:
    images = rrb.Vertical(
        rrb.Spatial2DView(origin="world/camera/rgb", name="RGB"),
        rrb.Spatial2DView(origin="world/camera/depth", name="Depth"),
    )
    monos = rrb.Horizontal(
        rrb.Spatial2DView(origin="mono/left", name="Left"),
        rrb.Spatial2DView(origin="mono/right", name="Right"),
    )
    plots = [rrb.TimeSeriesView(origin="device", name="Device")]
    if has_imu:
        plots = [rrb.TimeSeriesView(origin="imu/accel", name="Accel (m/s²)"),
                 rrb.TimeSeriesView(origin="imu/gyro", name="Gyro (rad/s)")] + plots
    left = [rrb.Spatial3DView(origin="world", name="3D")] if show_3d else []
    return rrb.Blueprint(
        rrb.Horizontal(*left, rrb.Vertical(images, monos), rrb.Vertical(*plots)),
        collapse_panels=True,
    )


_last_t = 0.0  # latest device time seen, so host-side stats line up with the streams


def set_time(msg) -> None:
    global _last_t
    _last_t = msg.getTimestampDevice().total_seconds()
    rr.set_time("device", duration=_last_t)


_debug = False
_first_seen = set()
_last_ts = {}  # stream -> latest device time, s


def describe(name: str, msg, arr: np.ndarray) -> None:
    """--debug: print a stream's first frame in detail, and remember its latest timestamp."""
    ts = msg.getTimestampDevice().total_seconds()
    _last_ts[name] = ts
    if _debug and name not in _first_seen:
        _first_seen.add(name)
        print(f"[debug] first {name:5s}: type={msg.getType().name} shape={arr.shape} dtype={arr.dtype} "
              f"contiguous={arr.flags['C_CONTIGUOUS']} min={arr.min()} max={arr.max()} "
              f"nonzero={np.count_nonzero(arr) / arr.size:.0%} device_t={ts:.3f}s")


def safe_log(path: str, obj) -> None:
    """Log to Rerun; with --debug, report every failure instead of letting Rerun drop it quietly."""
    try:
        rr.log(path, obj)
    except Exception as e:
        if _debug:
            print(f"[debug] rr.log({path!r}) FAILED: {type(e).__name__}: {e}")
        else:
            raise


def main() -> None:
    global _debug
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fps", type=float, default=30, help="camera frame rate (default 30)")
    ap.add_argument("--save", metavar="FILE.rrd", help="write a recording instead of opening a viewer")
    ap.add_argument("--connect", metavar="HOST:PORT", help="send to a viewer on another machine")
    ap.add_argument("--device", metavar="ID", help="device id/IP when more than one OAK is connected")
    ap.add_argument("--no-3d", action="store_true", help="skip the 3D view (depth point cloud)")
    ap.add_argument("--jpeg", type=int, metavar="Q", help="JPEG-compress colour frames (e.g. 80) to shrink recordings")
    ap.add_argument("--preset", default="DEFAULT", choices=list(dai.node.StereoDepth.PresetMode.__members__),
                    help="stereo depth preset (default DEFAULT; ROBOTICS / FAST_DENSITY are worth trying)")
    ap.add_argument("--debug", action="store_true",
                    help="print each stream's format and timestamps, and every Rerun logging error")
    ap.add_argument("--no-blueprint", action="store_true", help="don't send a layout; let Rerun choose views")
    args = ap.parse_args()
    _debug = args.debug
    if _debug:
        rr.set_strict_mode(True)  # Rerun raises on bad data instead of only warning
        print(f"[debug] rerun-sdk {rr.__version__}, depthai {dai.__version__}, numpy {np.__version__}")

    device = dai.Device(dai.DeviceInfo(args.device)) if args.device else dai.Device()
    print(f"Connected: {device.getDeviceName()} ({device.getDeviceId()}), USB {device.getUsbSpeed().name}")
    try:
        imu_name = device.getConnectedIMU()
    except Exception:
        imu_name = ""
    has_imu = bool(imu_name) and imu_name.upper() != "NONE"
    print(f"IMU: {imu_name if has_imu else 'none'}")

    bp = None if args.no_blueprint else blueprint(not args.no_3d, has_imu)
    rr.init("oak_d_lite")
    if args.save:
        rr.save(args.save, default_blueprint=bp)
    elif args.connect:
        rr.connect_grpc(f"rerun+http://{args.connect}/proxy", default_blueprint=bp)
    else:
        rr.spawn(default_blueprint=bp)
    if bp is not None:
        # Force this layout even if the viewer remembers one from an earlier run.
        rr.send_blueprint(bp, make_active=True, make_default=True)

    # Calibration -> pinhole for the colour camera at the size we stream (depth is aligned to it).
    calib = device.readCalibration()
    K = np.array(calib.getCameraIntrinsics(dai.CameraBoardSocket.CAM_A, W, H))
    rr.log("world", rr.ViewCoordinates.RDF, static=True)  # camera frame: x right, y down, z forward
    rr.log("world/camera", rr.Pinhole(image_from_camera=K, resolution=[W, H],
                                      camera_xyz=rr.ViewCoordinates.RDF, image_plane_distance=0.3), static=True)
    try:
        print(f"Stereo baseline: {calib.getBaselineDistance():.2f} cm")
    except Exception:
        pass

    with dai.Pipeline(device) as pipeline:
        rgb_cam = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        left_cam = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
        right_cam = pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
        rgb_out = rgb_cam.requestOutput((W, H), dai.ImgFrame.Type.NV12, fps=args.fps)
        left_out = left_cam.requestOutput((640, 480), fps=args.fps)
        right_out = right_cam.requestOutput((640, 480), fps=args.fps)

        stereo = pipeline.create(dai.node.StereoDepth).build(
            left_out, right_out, presetMode=dai.node.StereoDepth.PresetMode.__members__[args.preset])
        stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)
        stereo.setOutputSize(W, H)
        stereo.setLeftRightCheck(True)
        stereo.setSubpixel(True)

        queues = {
            "rgb": rgb_out.createOutputQueue(maxSize=4, blocking=False),
            "depth": stereo.depth.createOutputQueue(maxSize=4, blocking=False),
            "left": left_out.createOutputQueue(maxSize=4, blocking=False),
            "right": right_out.createOutputQueue(maxSize=4, blocking=False),
        }
        if has_imu:
            imu = pipeline.create(dai.node.IMU)
            imu.enableIMUSensor([dai.IMUSensor.ACCELEROMETER_RAW, dai.IMUSensor.GYROSCOPE_RAW], 200)
            imu.setBatchReportThreshold(5)
            imu.setMaxBatchReports(20)
            queues["imu"] = imu.out.createOutputQueue(maxSize=50, blocking=False)

        pipeline.start()
        print("Streaming — Ctrl+C to stop.")

        counts = defaultdict(int)
        last_stats = time.monotonic()
        try:
            while pipeline.isRunning():
                got_any = False

                if (f := queues["rgb"].tryGet()) is not None:
                    got_any = True; counts["rgb"] += 1
                    set_time(f)
                    arr = f.getCvFrame()
                    describe("rgb", f, arr)
                    img = rr.Image(arr, color_model="BGR")
                    safe_log("world/camera/rgb", img.compress(jpeg_quality=args.jpeg) if args.jpeg else img)

                if (f := queues["depth"].tryGet()) is not None:
                    got_any = True; counts["depth"] += 1
                    set_time(f)
                    arr = f.getFrame()
                    describe("depth", f, arr)
                    safe_log("world/camera/depth", rr.DepthImage(arr, meter=1000.0,
                                                                  colormap="turbo", depth_range=[200, 8000]))

                for side in ("left", "right"):
                    if (f := queues[side].tryGet()) is not None:
                        got_any = True; counts[side] += 1
                        set_time(f)
                        arr = f.getCvFrame()
                        describe(side, f, arr)
                        safe_log(f"mono/{side}", rr.Image(arr, color_model="L" if arr.ndim == 2 else "BGR"))

                if "imu" in queues:
                    for msg in queues["imu"].tryGetAll():
                        got_any = True
                        for p in msg.packets:
                            a, g = p.acceleroMeter, p.gyroscope
                            counts["imu"] += 1
                            rr.set_time("device", duration=a.getTimestampDevice().total_seconds())
                            rr.log("imu/accel", rr.Scalars([a.x, a.y, a.z]))
                            rr.set_time("device", duration=g.getTimestampDevice().total_seconds())
                            rr.log("imu/gyro", rr.Scalars([g.x, g.y, g.z]))

                now = time.monotonic()
                if now - last_stats >= 1.0:
                    dt = now - last_stats
                    rr.set_time("device", duration=_last_t)
                    rr.log("device/temperature_C", rr.Scalars(device.getChipTemperature().average))
                    rr.log("device/cpu_css_pct", rr.Scalars(device.getLeonCssCpuUsage().average * 100))
                    rr.log("device/cpu_mss_pct", rr.Scalars(device.getLeonMssCpuUsage().average * 100))
                    for name in ("rgb", "depth", "left", "right"):
                        rr.log(f"device/fps/{name}", rr.Scalars(counts[name] / dt))
                    if _debug:  # timestamps of all streams should stay within a fraction of a second
                        print("[debug] " + "  ".join(f"{k} {v / dt:4.1f}/s t={_last_ts.get(k, float('nan')):.2f}"
                                                     for k, v in sorted(counts.items())))
                    else:
                        print("  ".join(f"{k} {v / dt:5.1f}/s" for k, v in sorted(counts.items())), end="\r")
                    counts.clear()
                    last_stats = now

                if not got_any:
                    time.sleep(0.002)
        except KeyboardInterrupt:
            print("\nStopping.")


if __name__ == "__main__":
    main()
