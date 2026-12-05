"""Raw frame-rate test: no Rerun, no windows, no image conversion. Counts the frames that arrive from
each stream, the frames lost on the way (gaps in sequence numbers), and the data rate over USB.
Use it to tell whether the camera/USB link or the host is the bottleneck. Works over SSH.

    python oak_fps.py                          # rgb + left + right + depth at 30 fps, for 10 s
    python oak_fps.py --streams rgb            # one stream only
    python oak_fps.py --streams left right --fps 60
    python oak_fps.py --usb2                   # force USB2, to compare
"""
import argparse
import time

import depthai as dai

ALL = ["rgb", "left", "right", "depth"]

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--streams", nargs="+", default=ALL, choices=ALL, help="streams to test (default: all)")
ap.add_argument("--fps", type=float, default=30, help="requested camera frame rate (default 30)")
ap.add_argument("--seconds", type=float, default=10, help="test length (default 10)")
ap.add_argument("--rgb-size", default="640x480", help="colour resolution WxH (default 640x480)")
ap.add_argument("--usb2", action="store_true", help="limit the link to USB2 (HIGH)")
args = ap.parse_args()
rw, rh = (int(v) for v in args.rgb_size.lower().split("x"))

device = dai.Device(dai.UsbSpeed.HIGH) if args.usb2 else dai.Device()
print(f"Connected: {device.getDeviceName()} ({device.getDeviceId()}), USB {device.getUsbSpeed().name}")
print(f"Requested {args.fps:g} fps, streams: {' '.join(args.streams)}, {args.seconds:g} s\n")

with dai.Pipeline(device) as p:
    outs = {}
    if "rgb" in args.streams:
        cam = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        outs["rgb"] = cam.requestOutput((rw, rh), dai.ImgFrame.Type.NV12, fps=args.fps)
    if {"left", "right", "depth"} & set(args.streams):
        left = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B).requestOutput((640, 480), fps=args.fps)
        right = p.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C).requestOutput((640, 480), fps=args.fps)
        if "left" in args.streams:
            outs["left"] = left
        if "right" in args.streams:
            outs["right"] = right
        if "depth" in args.streams:
            outs["depth"] = p.create(dai.node.StereoDepth).build(left, right).depth

    qs = {n: o.createOutputQueue(maxSize=8, blocking=False) for n, o in outs.items()}
    stats = {n: {"frames": 0, "bytes": 0, "lost": 0, "last_seq": None} for n in qs}
    window = {n: [0, 0] for n in qs}  # frames, bytes since the last print

    p.start()
    t0 = t_print = time.monotonic()
    while p.isRunning():
        now = time.monotonic()
        if now - t0 >= args.seconds:
            break
        got = False
        for n, q in qs.items():
            f = q.tryGet()
            if f is None:
                continue
            got = True
            s, size = stats[n], f.getData().nbytes
            seq = f.getSequenceNum()
            if s["last_seq"] is not None and seq > s["last_seq"] + 1:
                s["lost"] += seq - s["last_seq"] - 1
            s["last_seq"] = seq
            s["frames"] += 1
            s["bytes"] += size
            window[n][0] += 1
            window[n][1] += size
        if now - t_print >= 1.0:
            dt = now - t_print
            mb = sum(b for _, b in window.values()) / dt / 1e6
            print("  ".join(f"{n} {fr / dt:5.1f}/s" for n, (fr, _) in window.items()) + f"   | {mb:5.1f} MB/s")
            window = {n: [0, 0] for n in qs}
            t_print = now
        if not got:
            time.sleep(0.001)

    dt = time.monotonic() - t0
    print(f"\nAverage over {dt:.1f} s (USB {device.getUsbSpeed().name}):")
    total = 0
    for n, s in stats.items():
        total += s["bytes"]
        print(f"  {n:5s} {s['frames'] / dt:5.1f} fps   {s['bytes'] / dt / 1e6:5.1f} MB/s   lost {s['lost']}")
    print(f"  total {total / dt / 1e6:5.1f} MB/s  (USB2 tops out around 35-40 MB/s in practice)")
