"""The OAK camera, run in its own process by teleop_web.py.

depthai can abort the whole process when the OAK crashes (a C++ exception in its own threads). Running the camera
here means that only this process dies; the web page and driving carry on, and teleop_web.py starts a new one.

The OAK is asked for as little as possible, because every job costs it power:
  - only when pf["colour"] (someone watching, or recording video): ONE colour output at the recording size into
    ONE H.264 encoder. The same frames are recorded and shown in the browser; nothing else is scaled or encoded;
  - only when pf["depth"] (teleop_web asks for it only while recording): the two mono cameras and stereo depth;
  - its IMU (if it has one), accelerometer and gyro at 200 Hz: tiny, and on the camera's own clock, which is what
    visual-inertial SLAM wants. The parent only keeps it while recording or navigating;
  - only when pf["nav"] (navigation on): a second, small colour output, 640x360 NV12 at pf["nav_fps"], sent raw
    for the SLAM in nav.py (decoding the big H.264 stream would cost the Jetson far more).

One call to run() is one camera session with one set of settings. Everything goes back to the parent as tuples on
`out` (a multiprocessing queue):
    ("status", text)                     what the camera is doing
    ("log", text, level)                 a line for the log
    ("video", bytes, is_keyframe, t)     one H.264 frame (t: host monotonic seconds)
    ("depth", png_bytes, t)              one 16-bit PNG depth frame (mm), aligned to the colour camera
    ("nav", nv12_bytes, w, h, t)          one small raw colour frame for navigation
    ("imu", [[t, ax, ay, az, gx, gy, gz], ...])   IMU samples (m/s², rad/s), a batch at a time
    ("calib", K, [w, h], calib_json)     once: the depth image's pinhole, and the OAK's calibration
    ("fps", {"video": f, "depth": f})    once a second
    ("error", text, frames_seen)         the session failed; the process exits after sending it
"""
import queue
import signal
import time

DEPTH_SIZE = (640, 360)  # 16:9 like the colour camera, from the 640x480 mono pair
NAV_SIZE = (640, 360)    # navigation's own small colour frames (raw NV12), the depth's size


def run(pf: dict, bitrate: int, out, stop, *_) -> None:
    # Ctrl+C and SSH hangups are the parent's to handle: it stops this process through `stop`.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    frames = 0
    try:
        frames = _session(pf, bitrate, out, stop)
    except Exception as e:  # anything Python can still catch: report it and exit
        _put(out, ("error", str(e), frames), wait=1.0)


def _put(out, msg, wait: float = 0.0) -> bool:
    try:
        if wait:
            out.put(msg, timeout=wait)
        else:
            out.put_nowait(msg)
        return True
    except queue.Full:
        return False


def _session(pf: dict, bitrate: int, out, stop) -> int:
    import depthai as dai

    _put(out, ("status", "searching for the OAK on USB…"))
    device = dai.Device()
    usb = device.getUsbSpeed()
    name = f"{device.getDeviceName()} USB {usb.name}"
    _put(out, ("log", f"Camera: {name}", "i"))
    if usb not in (dai.UsbSpeed.SUPER, dai.UsbSpeed.SUPER_PLUS):
        _put(out, ("log", "Camera is on USB 2 (500 mA): the OAK can brown out and crash. "
                          "Use a USB 3 port, or a powered hub / Y-cable", "w"))
    fps = pf["fps"]
    size = tuple(pf["rec"])
    depth_on = bool(pf.get("depth"))
    colour_on = pf.get("colour", True)
    nav_on = bool(pf.get("nav"))
    if depth_on:
        import cv2
    calib = None
    try:  # every recording carries the calibration (intrinsics, stereo and IMU extrinsics), for SLAM later
        import json
        calib = device.readCalibration()
        K = calib.getCameraIntrinsics(dai.CameraBoardSocket.CAM_A, *DEPTH_SIZE)
        try:
            cj = json.dumps(calib.eepromToJson(), indent=1)
        except Exception:
            cj = ""
        _put(out, ("calib", [list(map(float, r)) for r in K], list(DEPTH_SIZE), cj), wait=1.0)
    except Exception as e:
        _put(out, ("log", f"Camera: no calibration ({e})", "w"))
    try:
        imu_name = device.getConnectedIMU()
    except Exception:
        imu_name = ""
    imu_on = pf.get("imu", True) and bool(imu_name) and imu_name.upper() != "NONE"
    frames = 0
    with dai.Pipeline(device) as p:
        vq = dq = nq = None
        if colour_on or nav_on:
            cam = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
            # Small frame pools: a 4K NV12 frame is 12 MB, and the OAK's memory is shared by everything below.
            cam.setRawNumFramesPool(2)
            cam.setOutputsNumFramesPool(3)
            # Autofocus hunts as the rover moves (blur, and the intrinsics change with it): lock the lens unless
            # asked not to. "calib" is the position the OAK was calibrated at, so its intrinsics stay right.
            focus = pf.get("focus", "calib")
            if focus != "auto":
                lens = None
                if focus == "calib" and calib is not None:
                    try:
                        lens = int(calib.getLensPosition(dai.CameraBoardSocket.CAM_A))
                    except Exception:
                        lens = None
                if focus != "calib":
                    lens = int(focus)
                if not lens:  # no position stored (fixed-focus camera, or old calibration): a far-ish default
                    lens = 120
                cam.initialControl.setManualFocus(lens)
                _put(out, ("log", f"Camera: focus locked at lens position {lens}"
                                  + (" (as calibrated)" if focus == "calib" else ""), "i"))
            exp_us = int(float(pf.get("max_exposure") or 0) * 1000)
            if exp_us > 0:  # short exposures: less blur when the rover turns (the OAK raises the gain instead)
                try:
                    cam.initialControl.setAutoExposureLimit(exp_us)
                except Exception as e:
                    _put(out, ("log", f"Camera: couldn't limit the exposure: {e}", "w"))
        if colour_on:
            rgb = cam.requestOutput(size, dai.ImgFrame.Type.NV12, fps=fps)  # the one and only colour output
            venc = p.create(dai.node.VideoEncoder).build(rgb, frameRate=fps,
                                                         profile=dai.VideoEncoderProperties.Profile.H264_MAIN,
                                                         keyframeFrequency=max(1, int(round(fps))))
            venc.setBitrateKbps(bitrate)
            venc.setNumFramesPool(3)
            venc.setMaxOutputFrameSize(3 * 1024 * 1024)  # a 4K keyframe at 20 Mbit/s is well under 1 MB
            # Never block the OAK: about a second of video.
            vq = venc.out.createOutputQueue(maxSize=max(8, int(fps)), blocking=False)
        if nav_on:  # same camera, same crop (16:9), so the depth and the calibration's pinhole line up with it
            try:
                small = cam.requestOutput(NAV_SIZE, dai.ImgFrame.Type.NV12, fps=pf.get("nav_fps", 15))
            except Exception:  # an output can't run slower than the sensor here: take every frame
                small = cam.requestOutput(NAV_SIZE, dai.ImgFrame.Type.NV12)
            nq = small.createOutputQueue(maxSize=2, blocking=False)  # only the newest matters
        if depth_on:
            dfps = pf["depth_fps"]
            lcam = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
            rcam = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
            exp_us = int(float(pf.get("max_exposure") or 0) * 1000)
            for c in (lcam, rcam) if exp_us > 0 else ():
                try:
                    c.initialControl.setAutoExposureLimit(exp_us)
                except Exception:
                    pass
            left = lcam.requestOutput((640, 480), fps=dfps)
            right = rcam.requestOutput((640, 480), fps=dfps)
            preset = dai.node.StereoDepth.PresetMode.__members__.get(pf.get("depth_preset", "FAST_DENSITY"),
                                                                     dai.node.StereoDepth.PresetMode.DEFAULT)
            stereo = p.create(dai.node.StereoDepth).build(left, right, presetMode=preset)
            stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)  # depth pixels line up with the colour image
            stereo.setOutputSize(*DEPTH_SIZE)
            stereo.setLeftRightCheck(True)
            stereo.setSubpixel(True)
            if pf.get("depth_close"):  # extended disparity: sees down to ~20 cm instead of ~35 cm, costs more work
                stereo.setExtendedDisparity(True)
            dq = stereo.depth.createOutputQueue(maxSize=4, blocking=False)
        iq = None
        if imu_on:
            imu = p.create(dai.node.IMU)
            imu.enableIMUSensor([dai.IMUSensor.ACCELEROMETER_RAW, dai.IMUSensor.GYROSCOPE_RAW], 200)
            imu.setBatchReportThreshold(10)
            imu.setMaxBatchReports(20)
            iq = imu.out.createOutputQueue(maxSize=20, blocking=False)
        p.start()
        _put(out, ("status", name))
        what = ([f"{size[0]}x{size[1]} H.264 at {fps:g} fps"] if colour_on else []) \
            + ([f"navigation frames {NAV_SIZE[0]}x{NAV_SIZE[1]} at {pf.get('nav_fps', 15):g} fps"] if nav_on else []) \
            + ([f"depth {DEPTH_SIZE[0]}x{DEPTH_SIZE[1]} at {pf['depth_fps']:g} fps"] if depth_on else []) \
            + ([f"IMU {imu_name} at 200 Hz"] if imu_on else [])
        _put(out, ("log", "Camera: " + ", ".join(what), "i"))
        offset = None
        counts = ({"video": 0} if colour_on else {}) | ({"depth": 0} if depth_on else {}) \
            | ({"nav": 0} if nav_on else {}) \
            | ({"imu": 0} if imu_on else {})

        def stamp(msg) -> float:  # host-synced clock; same as time.monotonic() on Linux
            nonlocal offset
            t = msg.getTimestamp().total_seconds()
            if offset is None:
                gap = time.monotonic() - t
                offset = gap if abs(gap) > 0.5 else 0.0
            return t + offset

        count_t = last_frame = last_video = time.monotonic()
        while not stop.is_set() and p.isRunning():
            got = False
            for f in vq.tryGetAll() if vq is not None else ():
                got = True
                last_video = time.monotonic()
                frames += 1
                counts["video"] += 1
                # The recording must not lose frames: wait (briefly) for room rather than drop.
                _put(out, ("video", bytes(f.getData()), f.getFrameType() == dai.EncodedFrame.FrameType.I,
                           stamp(f)), wait=1.0)
            if nq is not None:
                for f in nq.tryGetAll():
                    got = True
                    counts["nav"] += 1
                    _put(out, ("nav", bytes(f.getData()), f.getWidth(), f.getHeight(), stamp(f)))  # dropped if full
            if dq is not None:
                for f in dq.tryGetAll():
                    got = True
                    counts["depth"] += 1
                    t = stamp(f)
                    ok, png = cv2.imencode(".png", f.getFrame(), [cv2.IMWRITE_PNG_COMPRESSION, 1])
                    if ok:  # 16-bit PNG: lossless, about a third of the raw size
                        _put(out, ("depth", png.tobytes(), t), wait=1.0)
            if iq is not None:  # not counted as "frames": a camera that only sends IMU is still wedged
                batch = []
                for msg in iq.tryGetAll():
                    for pk in msg.packets:
                        ac, gy = pk.acceleroMeter, pk.gyroscope
                        batch.append([stamp(gy), ac.x, ac.y, ac.z, gy.x, gy.y, gy.z])
                if batch:
                    counts["imu"] += len(batch)
                    _put(out, ("imu", batch), wait=0.2)
            now = time.monotonic()
            if now - count_t >= 1.0:
                _put(out, ("fps", {k: v / (now - count_t) for k, v in counts.items()}))
                counts = {k: 0 for k in counts}
                count_t = now
            if got:
                last_frame = now
            elif now - last_frame > 4.0:  # reconnected but silent, or wedged
                raise RuntimeError("no frames from the OAK for 4 s (it may have crashed)")
            if colour_on and now - last_video > 5.0:  # depth still coming, but the colour encoder has stalled
                raise RuntimeError("no colour video from the OAK for 5 s, only depth (its encoder stalled)")
            else:
                time.sleep(0.003)
    return frames
