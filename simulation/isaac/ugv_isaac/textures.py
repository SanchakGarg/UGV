"""Procedural textures (numpy + Pillow), generated once into simulation/.cache/textures/.

Visual SLAM tracks corners and texture, and loses its place on blank walls or repeating patterns,
so every surface gets detail: noisy asphalt, paving slabs, brick/concrete/glass facades with a
different interior behind every window, shopfronts with signs, and ~100 unique posters.

Each texture covers a known real-world size (TEX_SIZE_M) so city_usd.py can scale UVs in metres.
"""
from __future__ import annotations

import math
import os
import random

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

from .layout import N_FACADE_STYLES, N_POSTERS, N_SHOPFRONTS, N_WALL_STYLES
from .params import CACHE_DIR

VERSION = "v1"
FLOOR_M = 3.2

# texture name -> (width m, height m) of one tile
TEX_SIZE_M = {
    "asphalt": (4.0, 4.0),
    "paving": (3.0, 3.0),
    "facade": (12.0, 4 * FLOOR_M),
    "shopfront": (8.0, 4.0),
    "wall": (8.0, 2.0),
    "roof": (6.0, 6.0),
    "barrier": (1.8, 0.5),
    "cardboard": (1.0, 1.0),
    "poster": (1.0, 1.0),  # stretched over the whole poster quad
}


def _font(size: int):
    try:
        return ImageFont.load_default(size=size)
    except TypeError:  # Pillow < 10.1
        return ImageFont.load_default()


def _noise(rng: np.random.Generator, h: int, w: int, octaves=(4, 16, 64, 256), weights=None) -> np.ndarray:
    """Smooth value noise in [-1, 1] by summing upsampled random grids."""
    weights = weights or [1.0 / (i + 1) for i in range(len(octaves))]
    out = np.zeros((h, w), np.float32)
    for o, wt in zip(octaves, weights):
        g = rng.random((max(2, h * o // max(h, w)), max(2, w * o // max(h, w)))).astype(np.float32)
        img = Image.fromarray((g * 255).astype(np.uint8)).resize((w, h), Image.BICUBIC)
        out += (np.asarray(img, np.float32) / 127.5 - 1.0) * wt
    return out / sum(weights)


def _to_img(a: np.ndarray) -> Image.Image:
    return Image.fromarray(np.clip(a * 255.0, 0, 255).astype(np.uint8), "RGB")


def _rand_text(rng: random.Random, n: int) -> str:
    return "".join(rng.choice("ABCDEFGHJKLMNOPRSTUVWXYZ") for _ in range(n))


# ------------------------------------------------------------------------------------- generators
def asphalt(seed: int, px: int = 1024) -> Image.Image:
    nr = np.random.default_rng(seed)
    base = 0.27 + 0.05 * _noise(nr, px, px) + 0.035 * nr.standard_normal((px, px)).astype(np.float32)
    speck = nr.random((px, px))
    base[speck > 0.985] += 0.18
    base[speck < 0.01] -= 0.12
    a = np.repeat(base[..., None], 3, 2) * np.array([1.0, 1.0, 1.03], np.float32)
    img = _to_img(a)
    d = ImageDraw.Draw(img)
    r = random.Random(seed)
    for _ in range(6):  # cracks
        x, y = r.uniform(0, px), r.uniform(0, px)
        pts = [(x, y)]
        for _ in range(r.randint(8, 25)):
            x += r.uniform(-20, 20)
            y += r.uniform(-20, 20)
            pts.append((x, y))
        d.line(pts, fill=(28, 28, 30), width=r.randint(1, 3))
    for _ in range(4):  # stains
        x, y, s = r.uniform(0, px), r.uniform(0, px), r.uniform(20, 80)
        d.ellipse([x - s, y - s * 0.6, x + s, y + s * 0.6], fill=(52, 50, 50))
    return img.filter(ImageFilter.GaussianBlur(0.6))


def paving(seed: int, px: int = 1024) -> Image.Image:
    nr = np.random.default_rng(seed)
    r = random.Random(seed)
    slabs = 6
    s = px // slabs
    tone = np.zeros((px, px), np.float32)
    for i in range(slabs):
        for j in range(slabs):
            tone[j * s:(j + 1) * s, i * s:(i + 1) * s] = r.uniform(-0.06, 0.06)
    g = 0.58 + tone + 0.05 * _noise(nr, px, px) + 0.03 * nr.standard_normal((px, px)).astype(np.float32)
    for k in range(slabs + 1):
        g[max(0, k * s - 2):k * s + 2, :] = 0.33
        g[:, max(0, k * s - 2):k * s + 2] = 0.33
    a = np.repeat(g[..., None], 3, 2) * np.array([1.02, 1.0, 0.95], np.float32)
    img = _to_img(a)
    d = ImageDraw.Draw(img)
    for _ in range(5):
        x, y, rr = r.uniform(0, px), r.uniform(0, px), r.uniform(10, 40)
        d.ellipse([x - rr, y - rr, x + rr, y + rr], fill=(110, 105, 98))
    return img


FACADE_STYLES = [  # wall kind, wall colour, window columns per tile, window width m, frame colour
    ("brick", (0.55, 0.25, 0.18), 4, 1.3, (0.92, 0.92, 0.9)),
    ("brick", (0.72, 0.6, 0.42), 5, 1.1, (0.25, 0.25, 0.27)),
    ("concrete", (0.62, 0.62, 0.6), 4, 1.8, (0.3, 0.3, 0.32)),
    ("plaster", (0.86, 0.8, 0.66), 4, 1.2, (0.95, 0.95, 0.95)),
    ("plaster", (0.55, 0.62, 0.66), 3, 1.5, (0.9, 0.9, 0.9)),
    ("glass", (0.3, 0.4, 0.48), 8, 1.4, (0.75, 0.77, 0.8)),
    ("stone", (0.7, 0.66, 0.58), 4, 1.2, (0.35, 0.3, 0.25)),
    ("brick", (0.35, 0.2, 0.17), 4, 1.4, (0.85, 0.85, 0.8)),
]


def _window(d: ImageDraw.ImageDraw, r: random.Random, x0, y0, x1, y1, frame):
    """One window with its own interior: curtains, blinds, lights, plants, reflections."""
    glass = tuple(int(c) for c in (r.uniform(25, 60), r.uniform(35, 70), r.uniform(45, 90)))
    d.rectangle([x0, y0, x1, y1], fill=tuple(int(c * 255) for c in frame))
    f = 4
    gx0, gy0, gx1, gy1 = x0 + f, y0 + f, x1 - f, y1 - f
    if r.random() < 0.18:  # lit room
        glass = (int(r.uniform(190, 240)), int(r.uniform(160, 200)), int(r.uniform(90, 130)))
    d.rectangle([gx0, gy0, gx1, gy1], fill=glass)
    w, h = gx1 - gx0, gy1 - gy0
    kind = r.random()
    if kind < 0.35:  # curtains from the sides
        col = tuple(r.randint(60, 230) for _ in range(3))
        cw = w * r.uniform(0.15, 0.45)
        d.rectangle([gx0, gy0, gx0 + cw, gy1], fill=col)
        if r.random() < 0.7:
            d.rectangle([gx1 - cw * r.uniform(0.5, 1.2), gy0, gx1, gy1], fill=col)
    elif kind < 0.55:  # blinds
        col = tuple(r.randint(170, 235) for _ in range(3))
        down = h * r.uniform(0.2, 1.0)
        for yy in range(int(gy0), int(gy0 + down), 4):
            d.line([gx0, yy, gx1, yy], fill=col, width=2)
    elif kind < 0.65:  # plant on the sill
        cx = r.uniform(gx0 + 10, gx1 - 10)
        d.ellipse([cx - 14, gy1 - 30, cx + 14, gy1 - 2], fill=(40, int(r.uniform(90, 140)), 40))
    if r.random() < 0.5:  # reflection streak
        sx = gx0 + w * r.uniform(0.1, 0.7)
        d.polygon([(sx, gy0), (sx + w * 0.15, gy0), (sx - w * 0.1, gy1), (sx - w * 0.25, gy1)],
                  fill=tuple(min(255, c + 45) for c in glass))
    # mullion cross
    mc = tuple(int(c * 255) for c in frame)
    d.line([(gx0 + gx1) / 2, gy0, (gx0 + gx1) / 2, gy1], fill=mc, width=3)
    if r.random() < 0.6:
        d.line([gx0, gy0 + h * 0.35, gx1, gy0 + h * 0.35], fill=mc, width=3)


def facade(style: int, px: int = 1024) -> Image.Image:
    kind, wall, cols, win_w, frame = FACADE_STYLES[style % len(FACADE_STYLES)]
    nr = np.random.default_rng(1000 + style)
    r = random.Random(1000 + style)
    W_m, H_m = TEX_SIZE_M["facade"]
    ppm = px / W_m
    hpx = int(round(H_m * ppm))
    wall_a = np.array(wall, np.float32)
    n = _noise(nr, hpx, px)
    a = wall_a * (1.0 + 0.10 * n[..., None]) + 0.02 * nr.standard_normal((hpx, px, 1)).astype(np.float32)
    if kind == "brick":  # running bond with per-brick colour and mortar lines
        bh, bw = int(0.075 * ppm), int(0.25 * ppm)
        rows = hpx // bh + 1
        for row in range(rows):
            off = (bw // 2) * (row % 2)
            y0 = row * bh
            for x0 in range(-off, px, bw):
                a[y0:y0 + bh, max(0, x0):x0 + bw] *= r.uniform(0.82, 1.15)
            a[y0:y0 + 1, :] = 0.75 * np.array([0.85, 0.83, 0.78])
            for x0 in range(-off, px, bw):
                if x0 >= 0:
                    a[y0:y0 + bh, x0:x0 + 1] = 0.75 * np.array([0.85, 0.83, 0.78])
    elif kind in ("concrete", "stone"):  # panels / ashlar blocks with seams
        pw, ph = (1.5, 1.6) if kind == "concrete" else (0.6, 0.3)
        for yy in np.arange(0, H_m, ph):
            for xx in np.arange(0, W_m, pw):
                y0, x0 = int(yy * ppm), int((xx + (pw / 2 if kind == "stone" and int(yy / ph) % 2 else 0)) * ppm)
                a[y0:y0 + int(ph * ppm), max(0, x0):x0 + int(pw * ppm)] *= r.uniform(0.9, 1.1)
                a[y0:y0 + 2, :] *= 0.7
                a[y0:y0 + int(ph * ppm), max(0, x0):x0 + 2] *= 0.7
    elif kind == "plaster":  # rain streaks
        for _ in range(40):
            x = r.randrange(px)
            a[:, x:x + r.randint(2, 8)] *= r.uniform(0.9, 0.97)
    img = _to_img(a)
    d = ImageDraw.Draw(img)
    floors = int(round(H_m / FLOOR_M))
    fpx = hpx / floors
    for f in range(floors):
        top = hpx - (f + 1) * fpx
        if kind != "glass":
            d.rectangle([0, top, px, top + 0.12 * ppm], fill=tuple(int(c * 200) for c in wall))  # floor band
        for cidx in range(cols):
            cx = (cidx + 0.5) * px / cols
            if kind == "glass":
                x0, x1 = cx - px / cols / 2 + 3, cx + px / cols / 2 - 3
                y0, y1 = top + 4, top + fpx - 4
            else:
                x0, x1 = cx - win_w * ppm / 2, cx + win_w * ppm / 2
                y1 = top + fpx - 0.9 * ppm
                y0 = y1 - 1.5 * ppm
            _window(d, r, x0, y0, x1, y1, frame)
            if kind != "glass":
                d.rectangle([x0 - 6, y1, x1 + 6, y1 + 8], fill=(200, 198, 192))  # sill
                if r.random() < 0.12:  # AC unit
                    d.rectangle([x1 - 50, y1 + 14, x1 - 5, y1 + 50], fill=(215, 215, 210), outline=(90, 90, 90))
    return img


def shopfront(k: int, px: int = 1024) -> Image.Image:
    r = random.Random(2000 + k)
    W_m, H_m = TEX_SIZE_M["shopfront"]
    ppm = px / W_m
    hpx = int(H_m * ppm)
    base = tuple(r.randint(30, 120) for _ in range(3))
    img = Image.new("RGB", (px, hpx), base)
    d = ImageDraw.Draw(img)
    sign_h = 0.8 * ppm
    sign_col = tuple(r.randint(0, 255) for _ in range(3))
    d.rectangle([0, 0.25 * ppm, px, 0.25 * ppm + sign_h], fill=sign_col)
    txt_col = tuple(255 - c for c in sign_col)
    font = _font(int(sign_h * 0.65))
    x = 0.3 * ppm
    while x < px:
        word = _rand_text(r, r.randint(4, 8))
        d.text((x, 0.25 * ppm + sign_h * 0.12), word, fill=txt_col, font=font)
        x += r.uniform(3.5, 4.5) * ppm
    top = 0.25 * ppm + sign_h + 0.15 * ppm
    door_x = r.uniform(1.0, W_m - 2.0) * ppm
    for x0, x1 in ((0.2 * ppm, door_x - 0.2 * ppm), (door_x + 1.3 * ppm, px - 0.2 * ppm)):
        if x1 - x0 < 20:
            continue
        d.rectangle([x0, top, x1, hpx - 0.5 * ppm], fill=(40, 50, 60), outline=(200, 200, 200), width=6)
        for _ in range(int((x1 - x0) / 25)):  # goods on display
            gx, gy = r.uniform(x0 + 10, x1 - 40), r.uniform(top + 30, hpx - 0.5 * ppm - 40)
            s = r.uniform(12, 45)
            d.rectangle([gx, gy, gx + s, gy + s * r.uniform(0.6, 1.6)], fill=tuple(r.randint(40, 255) for _ in range(3)))
    d.rectangle([door_x, top, door_x + 1.1 * ppm, hpx], fill=(70, 55, 40), outline=(220, 220, 220), width=5)
    d.rectangle([door_x + 0.15 * ppm, top + 0.2 * ppm, door_x + 0.95 * ppm, top + 1.6 * ppm], fill=(50, 60, 75))
    return img


def poster(i: int, size=(384, 512)) -> Image.Image:
    r = random.Random(3000 + i)
    w, h = size
    c1 = tuple(r.randint(0, 255) for _ in range(3))
    c2 = tuple(r.randint(0, 255) for _ in range(3))
    t = np.linspace(0, 1, h, dtype=np.float32)[:, None, None]
    a = (np.array(c1, np.float32) * (1 - t) + np.array(c2, np.float32) * t) / 255.0
    img = _to_img(np.broadcast_to(a, (h, w, 3)).copy())
    d = ImageDraw.Draw(img)
    for _ in range(r.randint(3, 9)):
        col = tuple(r.randint(0, 255) for _ in range(3))
        x, y, s = r.uniform(0, w), r.uniform(0, h), r.uniform(20, 160)
        shape = r.random()
        if shape < 0.4:
            d.ellipse([x - s, y - s, x + s, y + s], fill=col)
        elif shape < 0.75:
            d.rectangle([x - s, y - s / 2, x + s, y + s / 2], fill=col)
        else:
            d.polygon([(x, y - s), (x + s, y + s), (x - s, y + s)], fill=col)
    for k in range(r.randint(1, 3)):
        font = _font(r.randint(36, 80))
        d.text((r.uniform(5, w * 0.3), r.uniform(10, h - 90)), _rand_text(r, r.randint(3, 7)),
               fill=tuple(r.randint(0, 255) for _ in range(3)), font=font, stroke_width=2, stroke_fill=(0, 0, 0))
    if r.random() < 0.5:  # QR-like block
        cell = 10
        ox, oy = w - 15 * cell, h - 15 * cell
        d.rectangle([ox - 5, oy - 5, ox + 13 * cell + 5, oy + 13 * cell + 5], fill=(255, 255, 255))
        for gy in range(13):
            for gx in range(13):
                if r.random() < 0.5:
                    d.rectangle([ox + gx * cell, oy + gy * cell, ox + (gx + 1) * cell - 1, oy + (gy + 1) * cell - 1],
                                fill=(0, 0, 0))
    d.rectangle([0, 0, w - 1, h - 1], outline=(240, 240, 240), width=6)
    return img


def wall(k: int, px: int = 1024) -> Image.Image:
    nr = np.random.default_rng(4000 + k)
    r = random.Random(4000 + k)
    W_m, H_m = TEX_SIZE_M["wall"]
    ppm = px / W_m
    hpx = int(H_m * ppm)
    g = 0.6 + 0.07 * _noise(nr, hpx, px) + 0.03 * nr.standard_normal((hpx, px)).astype(np.float32)
    bw, bh = int(0.4 * ppm), int(0.2 * ppm)
    for row in range(hpx // bh + 1):
        g[row * bh:row * bh + 2, :] *= 0.75
        for x0 in range((bw // 2) * (row % 2), px, bw):
            g[row * bh:(row + 1) * bh, x0:x0 + 2] *= 0.75
    img = _to_img(np.repeat(g[..., None], 3, 2))
    d = ImageDraw.Draw(img)
    for _ in range(r.randint(3, 7)):  # graffiti strokes
        col = tuple(r.randint(0, 255) for _ in range(3))
        x, y = r.uniform(0, px), r.uniform(hpx * 0.2, hpx * 0.8)
        pts = []
        for _ in range(r.randint(5, 14)):
            x += r.uniform(-60, 60)
            y = min(hpx - 5, max(5, y + r.uniform(-50, 50)))
            pts.append((x, y))
        d.line(pts, fill=col, width=r.randint(6, 18), joint="curve")
    font = _font(int(hpx * 0.3))
    d.text((r.uniform(0, px * 0.6), hpx * 0.3), _rand_text(r, r.randint(3, 6)),
           fill=tuple(r.randint(0, 255) for _ in range(3)), font=font, stroke_width=4, stroke_fill=(0, 0, 0))
    return img


def roof(px: int = 512) -> Image.Image:
    nr = np.random.default_rng(5000)
    g = 0.42 + 0.06 * _noise(nr, px, px) + 0.06 * nr.standard_normal((px, px)).astype(np.float32)
    return _to_img(np.repeat(g[..., None], 3, 2))


def barrier(px: int = 512) -> Image.Image:
    w, h = px, int(px * TEX_SIZE_M["barrier"][1] / TEX_SIZE_M["barrier"][0])
    img = Image.new("RGB", (w, h), (235, 235, 235))
    d = ImageDraw.Draw(img)
    s = h
    for x in range(-h, w + h, 2 * s):
        d.polygon([(x, h), (x + s, h), (x + 2 * s, 0), (x + s, 0)], fill=(205, 20, 20))
    return img


def cardboard(px: int = 256) -> Image.Image:
    nr = np.random.default_rng(6000)
    g = _noise(nr, px, px)
    a = np.array([0.6, 0.45, 0.28], np.float32) * (1 + 0.08 * g[..., None])
    img = _to_img(a)
    d = ImageDraw.Draw(img)
    d.rectangle([px * 0.45, 0, px * 0.55, px], fill=(190, 170, 120))
    d.text((px * 0.1, px * 0.15), "THIS SIDE UP", fill=(40, 30, 20), font=_font(18))
    return img


# ------------------------------------------------------------------------------------- cache
def ensure_textures(verbose: bool = True) -> dict:
    """Generate any missing textures; returns {name: absolute path}."""
    out = os.path.join(CACHE_DIR, "textures", VERSION)
    os.makedirs(out, exist_ok=True)
    jobs = {"asphalt": lambda: asphalt(1), "paving": lambda: paving(2), "roof": roof,
            "barrier": barrier, "cardboard": cardboard}
    for k in range(N_FACADE_STYLES):
        jobs[f"facade_{k}"] = (lambda k=k: facade(k))
    for k in range(N_SHOPFRONTS):
        jobs[f"shopfront_{k}"] = (lambda k=k: shopfront(k))
    for k in range(N_WALL_STYLES):
        jobs[f"wall_{k}"] = (lambda k=k: wall(k))
    for k in range(N_POSTERS):
        jobs[f"poster_{k}"] = (lambda k=k: poster(k))
    paths, made = {}, 0
    for name, fn in jobs.items():
        p = os.path.join(out, name + ".jpg")
        if not os.path.exists(p):
            fn().save(p, quality=90)
            made += 1
        paths[name] = p.replace("\\", "/")  # forward slashes: safe USD asset paths on Windows
    if verbose and made:
        print(f"[ugv_isaac] generated {made} textures in {out}")
    return paths


def contact_sheet(paths: dict, out: str, thumb: int = 160) -> str:
    names = [n for n in paths if not n.startswith("poster_")] + [f"poster_{k}" for k in range(12)]
    cols = 8
    rows = math.ceil(len(names) / cols)
    sheet = Image.new("RGB", (cols * thumb, rows * (thumb + 14)), (30, 30, 30))
    d = ImageDraw.Draw(sheet)
    for i, n in enumerate(names):
        im = Image.open(paths[n])
        im.thumbnail((thumb, thumb))
        x, y = (i % cols) * thumb, (i // cols) * (thumb + 14)
        sheet.paste(im, (x, y + 14))
        d.text((x + 2, y), n, fill=(255, 255, 255))
    sheet.save(out)
    return out
