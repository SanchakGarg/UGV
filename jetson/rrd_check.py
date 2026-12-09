"""Check what's in a teleop recording: frames, rates and gaps per stream, and how much of each depth image is valid.

    python rrd_check.py ~/ugv_recordings/teleop_20261209_150000.rrd

Depth is checked on up to 60 frames spread over the recording: the share of pixels with a depth, overall and in
each half of the picture, and the distances seen. 0 mm means "no depth here": too close (under ~35 cm for the
OAK-D Lite), too far, no texture to match (plain walls, floor), or outside the overlap of the two mono cameras.
"""
import sys

import numpy as np

STREAMS = {  # entity -> blob column
    "/camera/rgb": "VideoStream:sample",
    "/world/rover/camera/depth": "EncodedDepthImage:blob",
    "/depth/image": "EncodedDepthImage:blob",  # recordings made before the 3D fix
}


def main(path: str) -> None:
    import cv2
    import rerun.chunk as rc

    times = {}
    blobs = {}
    logs = []
    has_video_codec = False
    for ch in rc.RrdReader(path).stream():
        e = ch.entity_path
        if e == "/camera/rgb" and ch.is_static:
            has_video_codec = True
        if e == "/log" and not ch.is_static:
            rb = ch.to_record_batch()
            if "TextLog:text" in rb.schema.names:
                t = rb.column("time").cast("int64").to_numpy() / 1e9
                lv = rb.column("TextLog:level").to_pylist() if "TextLog:level" in rb.schema.names else [None] * len(t)
                logs += [(ti, (l or ["?"])[0], x[0]) for ti, l, x in zip(t, lv, rb.column("TextLog:text").to_pylist())]
            continue
        if ch.is_static or e not in STREAMS:
            continue
        rb = ch.to_record_batch()
        if "time" not in rb.schema.names:
            continue
        t = rb.column("time").cast("int64").to_numpy() / 1e9
        times.setdefault(e, []).append(t)
        if "depth" in e and STREAMS[e] in rb.schema.names:
            col = rb.column(STREAMS[e]).to_pylist()
            blobs.setdefault(e, []).extend(zip(t, col))
    if has_video_codec and "/camera/rgb" not in times:
        print("!! NO COLOUR VIDEO: the recording expected it (camera/rgb is set up) but holds no frames\n")
    if not times:
        print("no camera or depth data in this file")
    if logs:
        logs.sort()
        print("log:")
        for t, lv, x in logs[:40]:
            print(f"  {lv[:1]} {x}")
        print()
    if not times:
        return
    t0 = min(np.concatenate(v).min() for v in times.values())
    t1 = max(np.concatenate(v).max() for v in times.values())
    print(f"{path}\n  span {t1 - t0:.1f} s\n")
    for e, ts in times.items():
        t = np.sort(np.concatenate(ts))
        gaps = np.diff(t)
        big = int((gaps > 0.5).sum()) if len(gaps) else 0
        print(f"{e}\n  {len(t)} frames, {t[0] - t0:.1f}–{t[-1] - t0:.1f} s, "
              f"{len(t) / max(t[-1] - t[0], 1e-9):.1f} fps, worst gap {gaps.max() if len(gaps) else 0:.2f} s, "
              f"{big} gaps over 0.5 s")
        if e in blobs:
            items = sorted(blobs[e], key=lambda x: x[0])
            pick = [items[i] for i in np.linspace(0, len(items) - 1, min(60, len(items))).astype(int)]
            valid, halves, near, speck = [], [], [], []
            for _, b in pick:
                raw = b[0] if b and isinstance(b[0], list) else b
                img = cv2.imdecode(np.frombuffer(bytes(raw), np.uint8), cv2.IMREAD_UNCHANGED)
                if img is None:
                    continue
                ok = img > 0
                h, w = ok.shape
                valid.append(ok.mean())
                halves.append([ok[:, : w // 2].mean(), ok[:, w // 2:].mean(), ok[: h // 2].mean(), ok[h // 2:].mean()])
                if ok.any():
                    near.append(np.percentile(img[ok], [5, 50, 95]))
                    # noise: valid pixels more than 10% away from their 5x5 neighbourhood's median
                    med = cv2.medianBlur(img, 5).astype(np.float32)
                    m = ok & (med > 0)
                    speck.append((np.abs(img[m].astype(np.float32) - med[m]) > 0.1 * med[m]).mean())
            if valid:
                hv = np.mean(halves, axis=0) * 100
                print(f"  {img.shape[1]}x{img.shape[0]} {img.dtype}; pixels with depth: {np.mean(valid) * 100:.0f}% "
                      f"(frames from {np.min(valid) * 100:.0f}% to {np.max(valid) * 100:.0f}%)")
                print(f"  by half: left {hv[0]:.0f}%  right {hv[1]:.0f}%  top {hv[2]:.0f}%  bottom {hv[3]:.0f}%")
                if speck:
                    print(f"  noise: {np.mean(speck) * 100:.1f}% of depth pixels disagree with their neighbours "
                          "(clean depth: under ~5%)")
                if near:
                    p = np.mean(near, axis=0)
                    print(f"  distances: 5% {p[0] / 1000:.2f} m, median {p[1] / 1000:.2f} m, 95% {p[2] / 1000:.2f} m")
        print()


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
