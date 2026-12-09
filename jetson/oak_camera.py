"""The OAK camera, run in its own process by teleop_web.py.

depthai can abort the whole process when the OAK crashes (a C++ exception in its own threads). Running the camera
here means that only this process dies; the web page and driving carry on, and teleop_web.py starts a new one.

One call to run() is one camera session with one set of settings. Everything goes back to the parent as tuples on
`out` (a multiprocessing queue):
    ("status", text)                     what the camera is doing
    ("log", text, level)                 a line for the log
    ("video", bytes, is_keyframe, t)     one H.264 frame of the recording stream (t: host monotonic seconds)
    ("preview", bytes)                   one JPEG for the browser (only while `view` is set: someone is watching)
    ("depth", png_bytes, t)              one 16-bit PNG depth frame (mm), aligned to the colour camera; only while
                                         `recording` is set
    ("calib", K, [w, h], calib_json)     once: the depth image's pinhole intrinsics, and the OAK's calibration
    ("fps", {"4k": f, "preview": f, "depth": f})   once a second
    ("error", text, frames_seen)         the session failed; the process exits after sending it
"""
import queue
import signal
import time


def run(pf: dict, bitrate: int, out, stop, view=None, recording=None) -> None:
    # Ctrl+C and SSH hangups are the parent's to handle: it stops this process through `stop`.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    frames = 0
    try:
        frames = _session(pf, bitrate, out, stop, view, recording)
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


DEPTH_SIZE = (640, 360)  # 16:9 like the colour camera, from the 640x480 mono pair


def _session(pf: dict, bitrate: int, out, stop, view, recording) -> int:
    import depthai as dai

    _put(out, ("status", "searching for the OAK on USB…"))
    device = dai.Device()
    usb = device.getUsbSpeed()
    name = f"{device.getDeviceName()} USB {usb.name}"
    _put(out, ("log", f"Camera: {name}", "i"))
    if usb not in (dai.UsbSpeed.SUPER, dai.UsbSpeed.SUPER_PLUS):
        _put(out, ("log", "Camera is on USB 2 (500 mA): the OAK can brown out and crash while encoding. "
                          "Use a USB 3 port, or a powered hub / Y-cable", "w"))
    fps = pf["fps"]
    depth_on = pf.get("depth", False)
    if depth_on:
        import cv2
        import json
        calib = device.readCalibration()
        K = calib.getCameraIntrinsics(dai.CameraBoardSocket.CAM_A, *DEPTH_SIZE)
        try:
            cj = json.dumps(calib.eepromToJson(), indent=1)
        except Exception:
            cj = ""
        _put(out, ("calib", [list(map(float, r)) for r in K], list(DEPTH_SIZE), cj), wait=1.0)
    H264 = dai.VideoEncoderProperties.Profile.H264_MAIN
    MJPEG = dai.VideoEncoderProperties.Profile.MJPEG
    frames = 0
    with dai.Pipeline(device) as p:
        cam = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        # Small frame pools: a 4K NV12 frame is 12 MB, and the OAK's memory is shared by everything below.
        cam.setRawNumFramesPool(2)
        cam.setOutputsNumFramesPool(3)
        rec_out = cam.requestOutput(tuple(pf["rec"]), dai.ImgFrame.Type.NV12, fps=fps)
        prev_out = cam.requestOutput(tuple(pf["prev"]), dai.ImgFrame.Type.NV12, fps=fps)
        venc = p.create(dai.node.VideoEncoder).build(rec_out, frameRate=fps, profile=H264,
                                                     keyframeFrequency=max(1, int(round(fps))))
        venc.setBitrateKbps(bitrate)
        venc.setNumFramesPool(4)
        venc.setMaxOutputFrameSize(3 * 1024 * 1024)  # a 4K keyframe at 20 Mbit/s is well under 1 MB
        penc = p.create(dai.node.VideoEncoder).build(prev_out, frameRate=fps, profile=MJPEG, quality=pf["q"])
        penc.setNumFramesPool(3)
        penc.setMaxOutputFrameSize(2 * 1024 * 1024)
        # Never block the OAK: about a second of 4K, and only the newest preview is worth sending.
        dq = None
        if depth_on:
            dfps = pf["depth_fps"]
            left = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B).requestOutput((640, 480), fps=dfps)
            right = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C).requestOutput((640, 480), fps=dfps)
            stereo = p.create(dai.node.StereoDepth).build(left, right,
                                                          presetMode=dai.node.StereoDepth.PresetMode.DEFAULT)
            stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)  # depth pixels line up with the colour image
            stereo.setOutputSize(*DEPTH_SIZE)
            stereo.setLeftRightCheck(True)
            stereo.setSubpixel(True)
            dq = stereo.depth.createOutputQueue(maxSize=4, blocking=False)
        vq = venc.out.createOutputQueue(maxSize=max(8, int(fps)), blocking=False)
        pq = penc.out.createOutputQueue(maxSize=2, blocking=False)
        p.start()
        _put(out, ("status", name))
        _put(out, ("log", f"Camera: recording {pf['rec'][0]}x{pf['rec'][1]} H.264, view {pf['prev'][0]}x"
                          f"{pf['prev'][1]}, {fps:g} fps"
                          + (f", depth {DEPTH_SIZE[0]}x{DEPTH_SIZE[1]} at {pf['depth_fps']:g} fps" if depth_on
                             else ", no depth"), "i"))
        offset = None
        counts = {"4k": 0, "preview": 0, "depth": 0} if depth_on else {"4k": 0, "preview": 0}
        count_t = last_frame = time.monotonic()
        while not stop.is_set() and p.isRunning():
            got = False
            for f in vq.tryGetAll():
                got = True
                frames += 1
                counts["4k"] += 1
                t = f.getTimestamp().total_seconds()
                if offset is None:  # host-synced clock; same as time.monotonic() on Linux
                    gap = time.monotonic() - t
                    offset = gap if abs(gap) > 0.5 else 0.0
                # The recording must not lose frames: wait (briefly) for room rather than drop.
                _put(out, ("video", bytes(f.getData()), f.getFrameType() == dai.EncodedFrame.FrameType.I,
                           t + offset), wait=1.0)
            pf_frames = pq.tryGetAll()
            if pf_frames:
                got = True
                if view is None or view.is_set():  # nobody watching: don't copy JPEGs to the parent for nothing
                    counts["preview"] += 1
                    _put(out, ("preview", bytes(pf_frames[-1].getData())))  # dropped if the parent is behind
            if dq is not None:
                for f in dq.tryGetAll():
                    got = True
                    counts["depth"] += 1
                    if recording is None or recording.is_set():  # PNG-encode only what gets saved
                        t = f.getTimestamp().total_seconds() + (offset or 0.0)
                        ok, png = cv2.imencode(".png", f.getFrame(), [cv2.IMWRITE_PNG_COMPRESSION, 1])
                        if ok:  # 16-bit PNG: lossless, about a third of the raw size
                            _put(out, ("depth", png.tobytes(), t), wait=1.0)
            now = time.monotonic()
            if now - count_t >= 1.0:
                _put(out, ("fps", {k: v / (now - count_t) for k, v in counts.items()}))
                counts = {k: 0 for k in counts}
                count_t = now
            if got:
                last_frame = now
            elif now - last_frame > 4.0:  # reconnected but silent, or wedged
                raise RuntimeError("no frames from the OAK for 4 s (it may have crashed)")
            else:
                time.sleep(0.003)
    return frames
