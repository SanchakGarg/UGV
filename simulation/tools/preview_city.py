#!/usr/bin/env python3
"""Top-down preview of the procedural city, and (optionally) the Nav2 prior map for it.

Runs anywhere with numpy + Pillow (no Isaac Sim):
    python3 simulation/tools/preview_city.py                 # -> simulation/.cache/city_seed0.png
    python3 simulation/tools/preview_city.py --seed 3 --write-map
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "isaac"))

from ugv_isaac import layout, params  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=None, help="override world.yaml seed")
    ap.add_argument("--out", default=None, help="PNG path (default simulation/.cache/city_seed<N>.png)")
    ap.add_argument("--ppm", type=float, default=5.0, help="pixels per metre")
    ap.add_argument("--write-map", action="store_true",
                    help="also write the Nav2 prior map into ros2_ws/src/ugv_sim/maps/")
    a = ap.parse_args()

    world = params.load_world(seed=a.seed)
    lay = layout.build_layout(world)
    out = a.out or os.path.join(params.CACHE_DIR, f"city_seed{world.seed}.png")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    layout.draw_preview(lay, out, a.ppm)
    kinds = {}
    for p in lay.props:
        kinds[p.kind] = kinds.get(p.kind, 0) + 1
    print(f"seed {world.seed}: {len(lay.blocks)} blocks, {len(lay.buildings)} buildings, "
          f"{len(lay.plazas)} plazas, {len(lay.walkers)} pedestrians")
    print("props:", ", ".join(f"{k} {v}" for k, v in sorted(kinds.items())))
    print("route:", " -> ".join(f"({x:.0f}, {y:.0f})" for x, y in lay.route))
    gx, gy, gyaw = world.goal_in_map()
    print(f"goal in the VSLAM map frame: x {gx:g}  y {gy:g}  yaw {gyaw:g} deg")
    print("preview:", out)
    if a.write_map:
        y = layout.export_map(lay, os.path.join(params.ROS_PKG_DIR, "maps", f"city_seed{world.seed}.yaml"))
        print("map:", y)


if __name__ == "__main__":
    main()
