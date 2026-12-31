#!/usr/bin/env python3
"""Generate a clearly-labelled synthetic XYZ PNG pack for Offline Map V0.8.0.

These tiles are NOT OpenStreetMap data. They exist only to exercise the LCD UI,
pan/zoom math, PNG decoder, PSRAM LRU cache and missing-tile handling on hardware.
"""

from __future__ import annotations

import argparse
import json
import math
import random
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


CENTER_LON = 114.5149
CENTER_LAT = 38.0428
TILE = 256
SCALE = 2
SIZE = TILE * SCALE
FULL_BOUNDS = {"west": 113.3, "south": 37.4, "east": 115.5, "north": 38.9}
CITY_BOUNDS = {"west": 113.7, "south": 37.7, "east": 114.9, "north": 38.4}


def world_x(lon: float, z: int) -> float:
    return (lon + 180.0) / 360.0 * (TILE * (1 << z))


def world_y(lat: float, z: int) -> float:
    lat = max(-85.05112878, min(85.05112878, lat))
    rad = math.radians(lat)
    return (1.0 - math.log(math.tan(rad) + 1.0 / math.cos(rad)) / math.pi) * 0.5 * (TILE * (1 << z))


def font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = [
        Path("C:/Windows/Fonts/arialbd.ttf" if bold else "C:/Windows/Fonts/arial.ttf"),
        Path("C:/Windows/Fonts/segoeuib.ttf" if bold else "C:/Windows/Fonts/segoeui.ttf"),
        Path("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"),
    ]
    for p in candidates:
        if p.exists():
            return ImageFont.truetype(str(p), size)
    return ImageFont.load_default()


F_SMALL = font(20 * SCALE // 2, bold=True)
F_TINY = font(16 * SCALE // 2, bold=False)
F_LABEL = font(18 * SCALE // 2, bold=True)
F_BADGE = font(19 * SCALE // 2, bold=True)


def hash2(a: int, b: int, c: int = 0) -> int:
    v = (a * 73856093) ^ (b * 19349663) ^ (c * 83492791) ^ 0x5A17C3
    v ^= v >> 13
    v *= 0x5BD1E995
    v ^= v >> 15
    return v & 0xFFFFFFFF


def draw_synthetic_tile(z: int, x: int, y: int) -> Image.Image:
    rng = random.Random(hash2(z, x, y))
    w = SIZE
    gx0, gy0 = x * w, y * w
    land = (237, 239, 230) if ((x + y) & 1) == 0 else (232, 236, 226)
    img = Image.new("RGB", (w, w), land)
    d = ImageDraw.Draw(img, "RGBA")

    # Parks are derived from global world-pixel cells so adjacent tiles line up.
    cell = 320
    cx0, cy0 = gx0 // cell, gy0 // cell
    for cy in range(cy0 - 1, cy0 + 3):
        for cx in range(cx0 - 1, cx0 + 3):
            h = hash2(z, cx, cy)
            if h % 3 != 0:
                continue
            px = cx * cell + 28 + (h % 35)
            py = cy * cell + 30 + ((h >> 7) % 35)
            pw = 120 + ((h >> 12) % 95)
            ph = 90 + ((h >> 17) % 80)
            d.rounded_rectangle(
                (px - gx0, py - gy0, px + pw - gx0, py + ph - gy0),
                radius=28,
                fill=(198, 225, 188, 255),
                outline=(170, 205, 160, 255),
                width=2 * SCALE,
            )

    # A continuous sinusoidal river in global pixel space.
    river_color = (158, 207, 232, 255)
    river_bank = (130, 188, 219, 255)
    river_period = 640 * SCALE
    river_offset = 330 * SCALE
    pts = []
    for sx in range(0, w + 1, 8 * SCALE):
        gx = gx0 + sx
        gy = (river_offset + math.sin(gx / river_period) * 120 * SCALE) - gy0
        pts.append((sx, gy))
    if any(-180 * SCALE <= py <= w + 180 * SCALE for _, py in pts):
        d.line(pts, fill=river_bank, width=int(34 * SCALE), joint="curve")
        d.line(pts, fill=river_color, width=int(28 * SCALE), joint="curve")

    # Seamless major and minor road grids (global coordinates).
    major_step = (768 if z <= 11 else 512) * SCALE
    minor_step = (256 if z <= 11 else 160 if z <= 13 else 128) * SCALE
    for step, minor in ((minor_step, True), (major_step, False)):
        ox = (hash2(z, 7, 11) % step)
        oy = (hash2(z, 13, 17) % step)
        start_x = ((gx0 - ox) // step) * step + ox
        start_y = ((gy0 - oy) // step) * step + oy
        for vx in range(start_x, gx0 + w + step, step):
            sx = vx - gx0
            if minor:
                d.line([(sx, 0), (sx, w)], fill=(208, 211, 205, 255), width=2 * SCALE)
                d.line([(sx, 0), (sx, w)], fill=(252, 252, 248, 255), width=1 * SCALE)
            else:
                d.line([(sx, 0), (sx, w)], fill=(176, 178, 170, 255), width=8 * SCALE)
                d.line([(sx, 0), (sx, w)], fill=(255, 249, 218, 255), width=5 * SCALE)
                d.line([(sx, 0), (sx, w)], fill=(255, 255, 246, 255), width=1 * SCALE)
        for vy in range(start_y, gy0 + w + step, step):
            sy = vy - gy0
            if minor:
                d.line([(0, sy), (w, sy)], fill=(208, 211, 205, 255), width=2 * SCALE)
                d.line([(0, sy), (w, sy)], fill=(252, 252, 248, 255), width=1 * SCALE)
            else:
                d.line([(0, sy), (w, sy)], fill=(176, 178, 170, 255), width=8 * SCALE)
                d.line([(0, sy), (w, sy)], fill=(255, 249, 218, 255), width=5 * SCALE)
                d.line([(0, sy), (w, sy)], fill=(255, 255, 246, 255), width=1 * SCALE)

    # Sparse deterministic building blocks, avoiding the river band.
    for _ in range(16):
        bx = rng.randint(20, 210) * SCALE
        by = rng.randint(35, 200) * SCALE
        bw = rng.randint(12, 30) * SCALE
        bh = rng.randint(9, 22) * SCALE
        d.rectangle((bx, by, bx + bw, by + bh), fill=(216, 206, 191, 210), outline=(188, 176, 160, 180), width=SCALE)

    # Labels and explicit non-OSM demo marks.
    d.rounded_rectangle((12 * SCALE, 12 * SCALE, 236 * SCALE, 48 * SCALE), radius=8 * SCALE, fill=(16, 26, 40, 218))
    d.text((22 * SCALE, 20 * SCALE), "SYNTHETIC TEST MAP", font=F_SMALL, fill=(255, 224, 140, 255))
    d.text((22 * SCALE, 148 * SCALE), f"DEMO AREA  Z{z}", font=F_LABEL, fill=(26, 48, 70, 235))
    d.text((22 * SCALE, 172 * SCALE), f"tile {x}/{y}", font=F_TINY, fill=(64, 88, 108, 235))

    d.rectangle((0, 210 * SCALE, w, w), fill=(170, 24, 54, 236))
    badge = "DEMO TILE  -  NOT AN OSM MAP"
    box = d.textbbox((0, 0), badge, font=F_BADGE)
    tw = box[2] - box[0]
    th = box[3] - box[1]
    d.text(((w - tw) / 2, 210 * SCALE + (46 * SCALE - th) / 2 - 2 * SCALE), badge, font=F_BADGE, fill=(255, 255, 255, 255))

    return img.resize((TILE, TILE), Image.Resampling.LANCZOS)


def make_map_json() -> dict:
    return {
        "format": "offline-xyz-png-v1",
        "name": "Shijiazhuang DEMO (synthetic, not OSM)",
        "name_short": "Shijiazhuang DEMO",
        "data_kind": "demo_synthetic",
        "demo": True,
        "scheme": "xyz",
        "projection": "web_mercator",
        "tile_size": 256,
        "tile_format": "png",
        "path_template": "osm/{z}/{x}/{y}.png",
        "bounds": FULL_BOUNDS,
        "zoom": {"min": 8, "max": 16},
        "default_view": {"lon": CENTER_LON, "lat": CENTER_LAT, "zoom": 12},
        "regions": [
            {"id": "full", "bounds": FULL_BOUNDS, "zoom": {"min": 8, "max": 14}},
            {"id": "city_detail", "bounds": CITY_BOUNDS, "zoom": {"min": 15, "max": 16}},
        ],
        "layers": [
            {"id": "osm", "name": "OSM Raster", "type": "xyz_png", "path": "osm", "active": True}
        ],
        "attribution": (
            "SYNTHETIC DEMO TILES - NOT AN OSM MAP. Generated for UI/decoder/cache testing. "
            "Production data must credit (c) OpenStreetMap contributors (ODbL 1.0) or the licensed provider."
        ),
        "attribution_short": "SYNTHETIC DEMO - NOT OSM",
        "license": "Project-generated synthetic tiles; not derived from OpenStreetMap or any map service.",
        "source_note": "Coverage: 3x3 tiles around default center at every zoom Z8-Z16 (81 tiles).",
        "demo_coverage": {
            "mode": "center_3x3_each_zoom",
            "center": {"lon": CENTER_LON, "lat": CENTER_LAT},
            "zoom": {"min": 8, "max": 16},
            "tiles_per_zoom": 9,
        },
    }


def build_preview(pack_root: Path, out_png: Path) -> None:
    z = 12
    cx = int(world_x(CENTER_LON, z) // TILE)
    cy = int(world_y(CENTER_LAT, z) // TILE)
    mosaic = Image.new("RGB", (TILE * 3, TILE * 3), (18, 25, 36))
    for dy in range(3):
        for dx in range(3):
            p = pack_root / "maps" / "shijiazhuang" / "osm" / str(z) / str(cx + dx - 1) / f"{cy + dy - 1}.png"
            if p.exists():
                mosaic.paste(Image.open(p).convert("RGB"), (dx * TILE, dy * TILE))
    mosaic.save(out_png, optimize=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--output", type=Path, default=Path("map_pack"), help="Pack root (contains maps/shijiazhuang)")
    ap.add_argument("--preview", type=Path, default=Path("docs/demo_preview_z12.png"))
    args = ap.parse_args()

    pack_root = args.output.resolve()
    data_root = pack_root / "maps" / "shijiazhuang"
    tiles_root = data_root / "osm"
    tiles_root.mkdir(parents=True, exist_ok=True)

    total = 0
    for z in range(8, 17):
        cx = int(world_x(CENTER_LON, z) // TILE)
        cy = int(world_y(CENTER_LAT, z) // TILE)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                x, y = cx + dx, cy + dy
                out_dir = tiles_root / str(z) / str(x)
                out_dir.mkdir(parents=True, exist_ok=True)
                img = draw_synthetic_tile(z, x, y)
                img.save(out_dir / f"{y}.png", optimize=True)
                total += 1

    (data_root / "map.json").write_text(json.dumps(make_map_json(), ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    if args.preview:
        args.preview.parent.mkdir(parents=True, exist_ok=True)
        build_preview(pack_root, args.preview.resolve())
    print(f"Generated {total} synthetic demo tiles in {data_root}")
    print("These tiles are DEMO ONLY and are not OpenStreetMap data.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
