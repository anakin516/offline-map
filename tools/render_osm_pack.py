#!/usr/bin/env python3
"""Render a real offline OSM-derived XYZ PNG map pack for Offline Map V0.8.0.

The renderer is a self-contained local cartographic rasterizer: it reads the
offline pickle produced by extract_osm_features.py, projects features to Web
Mercator, bins them into XYZ tiles, draws a street-map style and writes
256x256 RGB PNG tiles. No network access is performed.
"""

from __future__ import annotations

import argparse
import io
import json
import math
import pickle
import time
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


TILE = 256
FULL_BOUNDS = {"west": 113.3, "south": 37.4, "east": 115.5, "north": 38.9}
CITY_BOUNDS = {"west": 113.7, "south": 37.7, "east": 114.9, "north": 38.4}
DEFAULT_LON, DEFAULT_LAT, DEFAULT_ZOOM = 114.5149, 38.0428, 12

LAND = (243, 240, 231)
WATER = (168, 208, 222)
WATER_LINE = (122, 180, 204)
LAND_COLORS = {
    "farmland": ((245, 238, 214), None),
    "residential": ((235, 230, 220), None),
    "commercial": ((246, 225, 220), None),
    "industrial": ((229, 226, 232), None),
    "civic": ((247, 238, 203), None),
    "military": ((245, 222, 217), None),
    "cemetery": ((220, 231, 211), None),
    "aerodrome": ((232, 232, 236), (202, 202, 210)),
    "sand": ((247, 236, 197), None),
    "grass": ((215, 235, 198), None),
    "park": ((205, 230, 190), (184, 214, 169)),
    "wood": ((198, 224, 185), (176, 207, 164)),
    "water": (WATER, (137, 190, 210)),
}
AREA_LAYERS = {
    "farmland": 0, "residential": 0, "commercial": 0, "industrial": 0, "civic": 0,
    "military": 0, "cemetery": 0, "aerodrome": 0, "sand": 0,
    "grass": 1, "park": 1, "wood": 1,
    "water": 2,
}

# subtype -> (fill, casing, width by zoom 8..16)
ROAD_STYLE = {
    0: ((247, 178, 100), (174, 112, 54),  [2, 2, 3, 3, 4, 4, 5, 7, 9, 11]),   # motorway
    1: ((250, 204, 129), (178, 130, 75),  [2, 2, 2, 3, 3, 4, 5, 6, 8, 10]),    # trunk
    2: ((253, 226, 158), (176, 146, 96),  [1, 1, 2, 2, 3, 3, 4, 5, 6, 8]),      # primary
    3: ((253, 243, 188), (175, 169, 148), [1, 1, 1, 2, 2, 3, 3, 4, 5, 6]),      # secondary
    4: ((255, 255, 255), (188, 186, 176), [1, 1, 1, 1, 2, 2, 3, 3, 4, 5]),      # tertiary
    5: ((255, 255, 255), (200, 198, 190), [1, 1, 1, 1, 1, 2, 2, 2, 3, 4]),      # unclassified/road
    6: ((255, 255, 255), (201, 199, 192), [1, 1, 1, 1, 1, 1, 2, 2, 3, 4]),      # residential/pedestrian
    7: ((252, 252, 249), None,            [1, 1, 1, 1, 1, 1, 1, 2, 2, 3]),      # service
    8: ((250, 207, 138), (178, 130, 75),  [1, 1, 2, 2, 2, 3, 3, 4, 5, 6]),      # links
}
MAX_HIGHWAY_SUB = {8: 3, 9: 3, 10: 4, 11: 5, 12: 6, 13: 8, 14: 8, 15: 8, 16: 8}

_FONT_PATHS = {False: r"C:/Windows/Fonts/msyh.ttc", True: r"C:/Windows/Fonts/msyhbd.ttc"}
_FONTS: dict[tuple[bool, int], ImageFont.FreeTypeFont] = {}
_MEASURE = ImageDraw.Draw(Image.new("RGB", (2, 2)))
_EMPTY_PNG: bytes | None = None


def get_font(bold: bool, size: int):
    key = (bold, size)
    if key not in _FONTS:
        _FONTS[key] = ImageFont.truetype(_FONT_PATHS[bold], size)
    return _FONTS[key]


def clamp_lat(lat: float) -> float:
    return max(-85.05112878, min(85.05112878, lat))


def world_size(z: int) -> float:
    return float(TILE * (1 << z))


def lon_to_wx(lon: float, z: int) -> float:
    return (lon + 180.0) / 360.0 * world_size(z)


def lat_to_wy(lat: float, z: int) -> float:
    rad = math.radians(clamp_lat(lat))
    return (1.0 - math.asinh(math.tan(rad)) / math.pi) * 0.5 * world_size(z)


def world_to_lonlat(wx: float, wy: float, z: int) -> tuple[float, float]:
    ws = world_size(z)
    lon = wx / ws * 360.0 - 180.0
    n = math.pi - (2.0 * math.pi * wy) / ws
    lat = math.degrees(math.atan(math.sinh(n)))
    return lon, clamp_lat(lat)


def tile_range(bounds: dict, z: int) -> tuple[int, int, int, int]:
    x0 = lon_to_wx(bounds["west"], z) / TILE
    x1 = lon_to_wx(bounds["east"], z) / TILE
    y0 = lat_to_wy(bounds["north"], z) / TILE
    y1 = lat_to_wy(bounds["south"], z) / TILE
    max_tile = (1 << z) - 1
    return (
        max(0, math.floor(x0)),
        min(max_tile, math.ceil(x1) - 1),
        max(0, math.floor(y0)),
        min(max_tile, math.ceil(y1) - 1),
    )


def project_flat(coords: list[float], z: int) -> list[float]:
    ws = world_size(z)
    out = [0.0] * len(coords)
    scale = ws / 360.0
    half = ws * 0.5
    for i in range(0, len(coords), 2):
        out[i] = (coords[i] + 180.0) * scale
        rad = math.radians(clamp_lat(coords[i + 1]))
        out[i + 1] = half - math.asinh(math.tan(rad)) / math.pi * half
    return out


def simplify_ring(coords: list[float], z: int) -> list[float]:
    if len(coords) <= 160:
        return coords
    try:
        from shapely.geometry import LineString
        tol = 0.45 * 360.0 / world_size(z)
        pts = list(zip(coords[0::2], coords[1::2]))
        simp = LineString(pts).simplify(tol, preserve_topology=False)
        flat: list[float] = []
        for lon, lat in simp.coords:
            flat.extend((lon, lat))
        return flat if len(flat) >= 8 else coords
    except Exception:
        return coords


def line_tile_cells(px: list[float], rx0: int, rx1: int, ry0: int, ry1: int) -> set[tuple[int, int]]:
    cells: set[tuple[int, int]] = set()
    n = len(px) // 2
    if n == 0:
        return cells
    for i in range(n - 1):
        x0, y0 = px[2 * i] / TILE, px[2 * i + 1] / TILE
        x1, y1 = px[2 * i + 2] / TILE, px[2 * i + 3] / TILE
        cx, cy = math.floor(x0), math.floor(y0)
        ex, ey = math.floor(x1), math.floor(y1)
        if rx0 <= cx <= rx1 and ry0 <= cy <= ry1:
            cells.add((cx, cy))
        if cx == ex and cy == ey:
            continue
        dx, dy = x1 - x0, y1 - y0
        sx = 1 if dx > 0 else (-1 if dx < 0 else 0)
        sy = 1 if dy > 0 else (-1 if dy < 0 else 0)
        t_max_x = ((cx + 1 - x0) / dx) if dx > 0 else ((x0 - cx) / -dx if dx < 0 else float("inf"))
        t_max_y = ((cy + 1 - y0) / dy) if dy > 0 else ((y0 - cy) / -dy if dy < 0 else float("inf"))
        t_delta_x = abs(1.0 / dx) if dx != 0 else float("inf")
        t_delta_y = abs(1.0 / dy) if dy != 0 else float("inf")
        safety = 0
        while (cx != ex or cy != ey) and safety < 4096:
            safety += 1
            if t_max_x < t_max_y:
                cx += sx
                t_max_x += t_delta_x
            else:
                cy += sy
                t_max_y += t_delta_y
            if rx0 <= cx <= rx1 and ry0 <= cy <= ry1:
                cells.add((cx, cy))
    return cells


def label_style(rank: int, pop: int, place: str, z: int):
    if rank == 0:
        return None
    if rank == 1:
        if pop >= 1000000:
            if z < 8: return None
            size = 14 if z <= 10 else (15 if z <= 13 else 16)
            bold = True; color = (37, 46, 62)
        else:
            if z < 8: return None
            size = 9 if z == 8 else (10 if z == 9 else 11 if z == 10 else (12 if z <= 13 else 13))
            bold = True; color = (48, 58, 75)
    elif rank == 2:
        if z < 10: return None
        size = 10 if z == 10 else (11 if z <= 12 else 12)
        bold = False; color = (60, 70, 86)
    elif rank == 3:
        if z < 11: return None
        size = 10 if z <= 12 else (11 if z <= 14 else 12)
        bold = True; color = (66, 77, 94)
    elif rank == 4:
        if z < 13: return None
        size = 9 if z <= 14 else 10
        bold = False; color = (78, 89, 105)
    elif rank == 5:
        if z < 13: return None
        size = 9 if z <= 14 else 10
        bold = False; color = (88, 98, 112)
    elif rank == 6:
        if z < 15: return None
        size = 9
        bold = False; color = (104, 114, 128)
    elif rank == 7:
        if z < 11: return None
        size = 9
        bold = False; color = (96, 88, 74)
    else:
        return None
    return size, bold, color


def prepare_zoom(data: dict, z: int, bounds: dict, rows: tuple[int, int] | None = None):
    rx0, rx1, ry0, ry1 = tile_range(bounds, z)
    if rows:
        ry0 = max(ry0, rows[0])
        ry1 = min(ry1, rows[1])
    area_bins: dict[tuple[int, int], list[list]] = defaultdict(lambda: [[], [], []])
    line_bins: dict[tuple[int, int], list] = defaultdict(list)
    label_bins: dict[tuple[int, int], list] = defaultdict(list)
    road_label_candidates: list[tuple[float, float, str]] = []

    # Areas: project once, bin by bbox tile range.
    for cat, sub, name, outers, inners, minlon, minlat, maxlon, maxlat in data["areas"]:
        if cat == "water":
            sub = "water"
        layer = AREA_LAYERS.get(sub)
        if layer is None:
            continue
        fill, outline = LAND_COLORS[sub]
        px_out = []
        px_in = []
        all_x: list[float] = []
        all_y: list[float] = []
        for ring in outers:
            ring2 = simplify_ring(ring, z) if z <= 14 else ring
            px = project_flat(ring2, z)
            if len(px) < 8:
                continue
            px_out.append(px)
            all_x.extend(px[0::2]); all_y.extend(px[1::2])
        if not px_out:
            continue
        for ring in inners:
            px = project_flat(ring, z)
            if len(px) >= 8:
                px_in.append(px)
        tx0 = max(rx0, math.floor(min(all_x) / TILE))
        tx1 = min(rx1, math.floor(max(all_x) / TILE))
        ty0 = max(ry0, math.floor(min(all_y) / TILE))
        ty1 = min(ry1, math.floor(max(all_y) / TILE))
        if tx0 > tx1 or ty0 > ty1:
            continue
        geom = (px_out, px_in, fill, outline)
        for ty in range(ty0, ty1 + 1):
            for tx in range(tx0, tx1 + 1):
                area_bins[(tx, ty)][layer].append(geom)

    # Lines: project once and assign only actually crossed tiles for z>=13.
    max_sub = MAX_HIGHWAY_SUB.get(z, 8)
    for kind, sub, name, coords, minlon, minlat, maxlon, maxlat in data["lines"]:
        if kind == "highway" and sub > max_sub:
            continue
        if kind == "waterway" and z <= 11 and sub >= 2:
            continue
        if kind == "boundary" and z <= 10 and sub >= 6:
            continue
        if kind == "boundary" and z <= 12 and sub >= 8:
            continue
        if kind == "boundary" and z >= 14 and sub >= 8:
            continue
        if kind == "railway" and sub >= 2 and z <= 11:
            continue
        ring = coords
        if kind == "boundary" and len(ring) > 1000:
            ring = ring[::2] + ring[-2:]
        px = project_flat(ring, z)
        xs = px[0::2]; ys = px[1::2]
        bx0 = min(xs); bx1 = max(xs); by0 = min(ys); by1 = max(ys)
        tx0 = math.floor(bx0 / TILE); tx1 = math.floor(bx1 / TILE)
        ty0 = math.floor(by0 / TILE); ty1 = math.floor(by1 / TILE)
        if tx1 < rx0 or tx0 > rx1 or ty1 < ry0 or ty0 > ry1:
            continue
        if z >= 13 and (tx1 - tx0 > 1 or ty1 - ty0 > 1):
            cells = line_tile_cells(px, rx0, rx1, ry0, ry1)
        else:
            cx0 = max(rx0, tx0); cx1 = min(rx1, tx1)
            cy0 = max(ry0, ty0); cy1 = min(ry1, ty1)
            cells = {(tx, ty) for ty in range(cy0, cy1 + 1) for tx in range(cx0, cx1 + 1)}
        if not cells:
            continue
        geom = (kind, sub, px)
        for cell in cells:
            line_bins[cell].append(geom)
        if z >= 14 and kind == "highway" and sub <= 4 and name:
            best_d2 = 0.0
            best_mid = None
            wx0, wx1 = rx0 * TILE, (rx1 + 1) * TILE
            wy0, wy1 = ry0 * TILE, (ry1 + 1) * TILE
            for i in range(0, len(px) - 2, 2):
                x0, y0, x1, y1 = px[i], px[i + 1], px[i + 2], px[i + 3]
                mx, my = (x0 + x1) * 0.5, (y0 + y1) * 0.5
                if mx < wx0 or mx > wx1 or my < wy0 or my > wy1:
                    continue
                d2 = (x1 - x0) ** 2 + (y1 - y0) ** 2
                if d2 > best_d2:
                    best_d2 = d2
                    best_mid = (mx, my)
            min_len = 70 if z == 14 else (100 if z == 15 else 140)
            if best_mid is not None and best_d2 >= min_len * min_len:
                road_label_candidates.append((best_mid[0], best_mid[1], name))

    # Place labels with global collision check, then assign to all overlapped tiles.
    candidates = []
    for lon, lat, rank, pop, name, place in data["places"]:
        if not name:
            continue
        style = label_style(rank, pop, place, z)
        if not style:
            continue
        size, bold, color = style
        font = get_font(bold, size)
        text = ("▲ " + name) if rank == 7 else name
        wx, wy = lon_to_wx(lon, z), lat_to_wy(lat, z)
        bbox = _MEASURE.textbbox((0, 0), text, font=font, anchor="mm", stroke_width=2)
        priority = (rank, -pop, len(text), name)
        candidates.append((priority, wx, wy, text, size, bold, color, bbox))
    candidates.sort(key=lambda x: x[0])
    for wx, wy, name in road_label_candidates:
        font = get_font(False, 9)
        bbox = _MEASURE.textbbox((0, 0), name, font=font, anchor="mm", stroke_width=2)
        candidates.append(((10, 0, len(name), name), wx, wy, name, 9, False, (92, 80, 62), bbox))
    candidates.sort(key=lambda x: x[0])

    grid: dict[tuple[int, int], list[tuple[float, float, float, float]]] = defaultdict(list)
    cell_px = 64.0
    accepted = 0
    for priority, wx, wy, text, size, bold, color, bbox in candidates:
        rx0l, ry0l, rx1l, ry1l = wx + bbox[0] - 2, wy + bbox[1] - 2, wx + bbox[2] + 2, wy + bbox[3] + 2
        gx0, gx1 = math.floor(rx0l / cell_px), math.floor(rx1l / cell_px)
        gy0, gy1 = math.floor(ry0l / cell_px), math.floor(ry1l / cell_px)
        collision = False
        for gy in range(gy0, gy1 + 1):
            for gx in range(gx0, gx1 + 1):
                for ex0, ey0, ex1, ey1 in grid.get((gx, gy), ()):
                    if not (rx1l < ex0 or rx0l > ex1 or ry1l < ey0 or ry0l > ey1):
                        collision = True; break
                if collision: break
            if collision: break
        if collision:
            continue
        for gy in range(gy0, gy1 + 1):
            for gx in range(gx0, gx1 + 1):
                grid[(gx, gy)].append((rx0l, ry0l, rx1l, ry1l))
        txs = range(max(rx0, math.floor(rx0l / TILE)), min(rx1, math.floor(rx1l / TILE)) + 1)
        tys = range(max(ry0, math.floor(ry0l / TILE)), min(ry1, math.floor(ry1l / TILE)) + 1)
        if not txs or not tys:
            continue
        accepted += 1
        geom = (wx, wy, text, size, bold, color)
        for ty in tys:
            for tx in txs:
                label_bins[(tx, ty)].append(geom)

    return {
        "z": z, "rx0": rx0, "rx1": rx1, "ry0": ry0, "ry1": ry1,
        "area_bins": area_bins, "line_bins": line_bins, "label_bins": label_bins,
        "labels_accepted": accepted,
    }


def width_for(table: list[int], z: int) -> int:
    return table[max(0, min(len(table) - 1, z - 8))]


def render_tile(prep, tx: int, ty: int) -> bytes:
    key = (tx, ty)
    ab = prep["area_bins"].get(key)
    lb = prep["line_bins"].get(key)
    pb = prep["label_bins"].get(key)
    if not ab and not lb and not pb:
        global _EMPTY_PNG
        if _EMPTY_PNG is None:
            buf = io.BytesIO()
            Image.new("RGB", (TILE, TILE), LAND).save(buf, format="PNG", compress_level=6)
            _EMPTY_PNG = buf.getvalue()
        return _EMPTY_PNG

    z = prep["z"]
    ox, oy = tx * TILE, ty * TILE
    img = Image.new("RGB", (TILE, TILE), LAND)
    draw = ImageDraw.Draw(img)

    # Areas: landuse, green, water.
    if ab:
        for layer in range(3):
            for px_out, px_in, fill, outline in ab[layer]:
                for px in px_out:
                    pts = [(px[i] - ox, px[i + 1] - oy) for i in range(0, len(px), 2)]
                    if len(pts) >= 3:
                        draw.polygon(pts, fill=fill)
                        if outline and z >= 10:
                            draw.line(pts + [pts[0]], fill=outline, width=1)
                if px_in:
                    for px in px_in:
                        pts = [(px[i] - ox, px[i + 1] - oy) for i in range(0, len(px), 2)]
                        if len(pts) >= 3:
                            draw.polygon(pts, fill=LAND)

    if not lb:
        # Still draw labels if present.
        lb = []

    # Boundaries (under roads), waterways, railways.
    for kind, sub, px in lb:
        if kind != "boundary":
            continue
        pts = [(px[i] - ox, px[i + 1] - oy) for i in range(0, len(px), 2)]
        if len(pts) < 2:
            continue
        col = (150, 126, 168) if sub <= 4 else ((174, 156, 190) if sub == 6 else (193, 181, 205))
        draw.line(pts, fill=col, width=1)

    for kind, sub, px in lb:
        if kind != "waterway":
            continue
        if z <= 10 and sub >= 1:
            continue
        pts = [(px[i] - ox, px[i + 1] - oy) for i in range(0, len(px), 2)]
        if len(pts) < 2:
            continue
        w = (2 if z <= 10 else 3 if z <= 12 else 4 if z <= 14 else 5) if sub == 0 else ((1 if z <= 12 else 2 if z <= 14 else 3) if sub == 1 else (1 if z <= 13 else 2))
        draw.line(pts, fill=WATER_LINE, width=w, joint="curve")

    for kind, sub, px in lb:
        if kind != "railway":
            continue
        pts = [(px[i] - ox, px[i + 1] - oy) for i in range(0, len(px), 2)]
        if len(pts) < 2:
            continue
        w = 1 if z <= 11 else (2 if z <= 14 else 3)
        draw.line(pts, fill=(105, 105, 112), width=w)

    # Roads: casing pass then fill pass, minor -> major.
    max_sub = MAX_HIGHWAY_SUB[z]
    roads = []
    for kind, sub, px in lb:
        if kind != "highway" or sub > max_sub:
            continue
        roads.append((sub, px))
    if roads:
        roads.sort(key=lambda x: -x[0])
        for sub, px in roads:
            fill, casing, widths = ROAD_STYLE[sub]
            if casing is None:
                continue
            w = width_for(widths, z)
            ew = 2 if (w >= 4 or sub <= 1) else (1 if w >= 2 else 0)
            if ew == 0:
                continue
            pts = [(px[i] - ox, px[i + 1] - oy) for i in range(0, len(px), 2)]
            if len(pts) >= 2:
                draw.line(pts, fill=casing, width=w + 2 * ew, joint="curve" if w >= 4 else None)
        for sub, px in roads:
            fill, casing, widths = ROAD_STYLE[sub]
            w = width_for(widths, z)
            pts = [(px[i] - ox, px[i + 1] - oy) for i in range(0, len(px), 2)]
            if len(pts) >= 2:
                draw.line(pts, fill=fill, width=w, joint="curve" if w >= 4 else None)

    # Labels.
    for wx, wy, text, size, bold, color in pb or ():
        font = get_font(bold, size)
        draw.text((wx - ox, wy - oy), text, font=font, fill=color, anchor="mm", stroke_width=2, stroke_fill=(255, 255, 253))

    buf = io.BytesIO()
    img.save(buf, format="PNG", compress_level=6)
    return buf.getvalue()


def render_zoom_job(job: dict) -> dict:
    t0 = time.time()
    z = job["z"]
    rows = tuple(job["rows"]) if job.get("rows") else None
    with open(job["features"], "rb") as f:
        data = pickle.load(f)
    t_load = time.time() - t0
    bounds = CITY_BOUNDS if z >= 15 else FULL_BOUNDS
    prep = prepare_zoom(data, z, bounds, rows)
    t_prep = time.time() - t0
    out_root = Path(job["out"]) / "maps" / "shijiazhuang" / "osm" / str(z)
    out_root.mkdir(parents=True, exist_ok=True)
    total = 0; written = 0; total_bytes = 0; empty = 0
    t_render = time.time()
    for ty in range(prep["ry0"], prep["ry1"] + 1):
        for tx in range(prep["rx0"], prep["rx1"] + 1):
            data_png = render_tile(prep, tx, ty)
            out_dir = out_root / str(tx)
            out_dir.mkdir(parents=True, exist_ok=True)
            (out_dir / f"{ty}.png").write_bytes(data_png)
            total += 1; written += len(data_png)
            if len(data_png) <= 300:
                empty += 1
    return {
        "z": z, "rows": job.get("rows"), "tiles": total, "bytes": written, "empty_like": empty,
        "labels": prep["labels_accepted"], "load_s": round(t_load, 2), "prep_s": round(t_prep - t_load, 2),
        "render_s": round(time.time() - t_render, 2), "total_s": round(time.time() - t0, 2),
    }


def preview(features: Path, out_dir: Path) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    with features.open("rb") as f:
        data = pickle.load(f)
    specs = [(8, DEFAULT_LON, DEFAULT_LAT, "z8_center"), (12, DEFAULT_LON, DEFAULT_LAT, "z12_center"),
             (14, DEFAULT_LON, DEFAULT_LAT, "z14_center"), (15, 114.5149, 38.0428, "z15_city"),
             (16, 114.5149, 38.0428, "z16_city"), (13, 114.5149, 38.0428, "z13_city")]
    for z, lon, lat, name in specs:
        bounds = CITY_BOUNDS if z >= 15 else FULL_BOUNDS
        prep = prepare_zoom(data, z, bounds)
        cx, cy = math.floor(lon_to_wx(lon, z) / TILE), math.floor(lat_to_wy(lat, z) / TILE)
        mosaic = Image.new("RGB", (TILE * 3, TILE * 3), LAND)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                tx, ty = cx + dx, cy + dy
                if not (prep["rx0"] <= tx <= prep["rx1"] and prep["ry0"] <= ty <= prep["ry1"]):
                    continue
                raw = render_tile(prep, tx, ty)
                tile = Image.open(io.BytesIO(raw)).convert("RGB")
                mosaic.paste(tile, ((dx + 1) * TILE, (dy + 1) * TILE))
        mosaic.save(out_dir / f"preview_{name}.png", optimize=True)
        print("preview", name, "center tile", cx, cy, "labels", prep["labels_accepted"], flush=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--features", type=Path, default=Path("factory_input/features.pkl"))
    ap.add_argument("--out", type=Path, default=Path("formal_map_pack"))
    ap.add_argument("--preview-dir", type=Path, default=Path("factory_input/preview"))
    ap.add_argument("--preview-only", action="store_true")
    ap.add_argument("--zooms", default="8,9,10,11,12,13,14,15,16")
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--split16", type=int, default=2, help="Split Z16 rows into N jobs")
    args = ap.parse_args()

    if args.preview_only:
        preview(args.features, args.preview_dir)
        return 0

    zooms = [int(x) for x in args.zooms.split(",") if x.strip()]
    jobs = []
    for z in sorted(zooms, reverse=True):
        if z == 16 and args.split16 > 1:
            _, _, y0, y1 = tile_range(CITY_BOUNDS, 16)
            n = args.split16
            for k in range(n):
                a = y0 + (y1 - y0 + 1) * k // n
                b = y0 + (y1 - y0 + 1) * (k + 1) // n - 1
                if a <= b:
                    jobs.append({"z": z, "rows": [a, b], "features": str(args.features), "out": str(args.out)})
        else:
            jobs.append({"z": z, "rows": None, "features": str(args.features), "out": str(args.out)})

    t0 = time.time()
    results = []
    if args.workers <= 1:
        for job in jobs:
            r = render_zoom_job(job); results.append(r); print(json.dumps(r), flush=True)
    else:
        with ProcessPoolExecutor(max_workers=args.workers) as ex:
            futs = [ex.submit(render_zoom_job, job) for job in jobs]
            for fut in as_completed(futs):
                r = fut.result(); results.append(r); print(json.dumps(r), flush=True)
    summary = {"total_seconds": round(time.time() - t0, 2), "tiles": sum(r["tiles"] for r in results), "bytes": sum(r["bytes"] for r in results), "jobs": sorted(results, key=lambda r: (-r["z"], r["rows"] or []))}
    (args.out / "render_summary.json").parent.mkdir(parents=True, exist_ok=True)
    (args.out / "render_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print("SUMMARY", json.dumps({k: summary[k] for k in ("total_seconds", "tiles", "bytes")}), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
