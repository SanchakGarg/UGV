"""Which camera combinations does this OAK run? Starts the same camera worker teleop_web.py uses (oak_camera.run)
with one combination at a time for a few seconds, and reports what each stream delivered, or how it failed.

    python oak_check.py                  # stop teleop_web.py first: only one program can have the OAK
    python oak_check.py --secs 12        # longer per combination

The combinations: depth alone; navigation (its small colour frames + depth); recording (colour + depth); and
recording while navigating (colour + navigation + depth) at 1080p and 2K. Depth uses the preset and "close range"
setting from settings.json (or --preset / --close), plus a run with the plain defaults to compare.
"""
import argparse
import json
import multiprocessing as mp
import os
import queue
import time

import oak_camera

HERE = os.path.dirname(os.path.abspath(__file__))


def one(name, pf, secs):
    ctx = mp.get_context("spawn")
    q, stop = ctx.Queue(maxsize=256), ctx.Event()
    p = ctx.Process(target=oak_camera.run, args=(pf, 8000, q, stop), daemon=True)
    p.start()
    t0 = time.monotonic()
    counts, errors, logs, last_fps = {}, [], [], {}
    while time.monotonic() - t0 < secs and p.is_alive():
        try:
            m = q.get(timeout=0.2)
        except queue.Empty:
            continue
        counts[m[0]] = counts.get(m[0], 0) + 1
        if m[0] == "fps":
            last_fps = m[1]
        elif m[0] == "error":
            errors.append(str(m[1]))
        elif m[0] == "log" and m[2] in ("e", "w"):
            logs.append(m[1])
    alive = p.is_alive()
    stop.set()
    p.join(5)
    if p.is_alive():
        p.terminate()
    ok = alive and not errors and all(last_fps.get(k, 0) > 1 for k in
                                      (["video"] if pf["colour"] else []) + (["depth"] if pf["depth"] else [])
                                      + (["nav"] if pf["nav"] else []))
    fps = ", ".join(f"{k} {v:.1f}" for k, v in last_fps.items()) or "nothing"
    print(f"{'OK    ' if ok else 'FAILED'} {name:44s} fps: {fps}", flush=True)
    if not alive:
        print(f"       camera process ended (exit code {p.exitcode})")
    for e in errors + logs:
        print(f"       {e}")
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--secs", type=float, default=10, help="seconds per combination (default 10)")
    ap.add_argument("--preset", help="depth preset (default: settings.json's, else DEFAULT)")
    ap.add_argument("--close", action=argparse.BooleanOptionalAction, default=None,
                    help="extended disparity, close range (default: settings.json's)")
    a = ap.parse_args()
    s = {}
    try:
        with open(os.path.join(HERE, "settings.json")) as f:
            s = json.load(f)
    except (OSError, ValueError):
        pass
    preset = a.preset or s.get("depth_preset", "DEFAULT")
    close = a.close if a.close is not None else bool(s.get("depth_close", False))
    focus = s.get("focus", "calib")
    print(f"depth preset {preset}, close range {'on' if close else 'off'}, focus {focus}"
          f"{' (from settings.json)' if s else ''}\n", flush=True)

    def pf(colour, depth, nav, size=(1920, 1080), fps=15, preset=preset, close=close):
        return dict(rec=list(size), fps=fps, colour=colour, depth=depth, depth_fps=15, depth_preset=preset,
                    depth_close=close, focus=focus, nav=nav, nav_fps=15, why="oak_check")

    cases = [
        ("depth alone", pf(False, True, False)),
        ("navigation (nav frames + depth)", pf(False, True, True)),
        ("recording 1080p 15 (colour + depth)", pf(True, True, False)),
        ("recording 1080p 15 while navigating", pf(True, True, True)),
        ("recording 2K 24 while navigating", pf(True, True, True, size=(2560, 1440), fps=24)),
        ("recording 1080p 15 + navigating, no depth", pf(True, False, True)),
    ]
    if preset != "DEFAULT" or close:
        cases.append(("recording 1080p 15 while navigating, plain depth",
                      pf(True, True, True, preset="DEFAULT", close=False)))
    results = []
    for name, p in cases:
        results.append((name, one(name, p, a.secs)))
        time.sleep(4)  # a crashed OAK needs a moment to boot again
    print("\nfailed:", ", ".join(n for n, ok in results if not ok) or "none")


if __name__ == "__main__":
    main()
