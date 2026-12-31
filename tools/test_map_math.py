#!/usr/bin/env python3
"""Reference tests for the same Web Mercator math used by src/map_math.cpp."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path


PI = math.pi
TILE = 256.0
ANCHOR_X = 240
ANCHOR_Y = 152
CENTER_LON = 114.5149
CENTER_LAT = 38.0428
FULL = {"west": 113.3, "south": 37.4, "east": 115.5, "north": 38.9}
CITY = {"west": 113.7, "south": 37.7, "east": 114.9, "north": 38.4}


def clamp_lat(lat: float) -> float:
    return max(-85.05112878, min(85.05112878, lat))


def world_size(z: int) -> float:
    return TILE * (1 << z)


def lon_to_x(lon: float, z: int) -> float:
    return (max(-180.0, min(180.0, lon)) + 180.0) / 360.0 * world_size(z)


def lat_to_y(lat: float, z: int) -> float:
    lat = clamp_lat(lat)
    rad = math.radians(lat)
    merc = math.log(math.tan(rad) + 1.0 / math.cos(rad))
    return (1.0 - merc / PI) * 0.5 * world_size(z)


def lonlat_to_world(lon: float, lat: float, z: int) -> tuple[float, float]:
    return lon_to_x(lon, z), lat_to_y(lat, z)


def world_to_lonlat(wx: float, wy: float, z: int) -> tuple[float, float]:
    ws = world_size(z)
    lon = wx / ws * 360.0 - 180.0
    n = PI - (2.0 * PI * wy) / ws
    lat = math.degrees(math.atan(math.sinh(n)))
    return max(-180.0, min(180.0, lon)), clamp_lat(lat)


def tile_range(bounds: dict, z: int) -> tuple[int, int, int, int]:
    x0 = lon_to_x(bounds["west"], z) / TILE
    x1 = lon_to_x(bounds["east"], z) / TILE
    y0 = lat_to_y(bounds["north"], z) / TILE
    y1 = lat_to_y(bounds["south"], z) / TILE
    max_tile = (1 << z) - 1
    return (
        max(0, math.floor(x0)),
        min(max_tile, math.ceil(x1) - 1),
        max(0, math.floor(y0)),
        min(max_tile, math.ceil(y1) - 1),
    )


def visible_range(lon: float, lat: float, z: int, vx: int, vy: int, vw: int, vh: int) -> tuple[int, int, int, int]:
    cwx, cwy = lonlat_to_world(lon, lat, z)
    left = cwx + (vx - ANCHOR_X)
    right = cwx + (vx + vw - ANCHOR_X)
    top = cwy + (vy - ANCHOR_Y)
    bottom = cwy + (vy + vh - ANCHOR_Y)
    eps = 1e-6
    max_tile = (1 << z) - 1
    return (
        max(0, math.floor(left / TILE)),
        min(max_tile, math.floor((right - eps) / TILE)),
        max(0, math.floor(top / TILE)),
        min(max_tile, math.floor((bottom - eps) / TILE)),
    )


def lonlat_to_screen(lon: float, lat: float, clon: float, clat: float, z: int) -> tuple[float, float]:
    cwx, cwy = lonlat_to_world(clon, clat, z)
    wx, wy = lonlat_to_world(lon, lat, z)
    return ANCHOR_X + wx - cwx, ANCHOR_Y + wy - cwy


def screen_to_lonlat(sx: int, sy: int, clon: float, clat: float, z: int) -> tuple[float, float]:
    cwx, cwy = lonlat_to_world(clon, clat, z)
    return world_to_lonlat(cwx + sx - ANCHOR_X, cwy + sy - ANCHOR_Y, z)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--json-out", type=Path, default=Path("docs/map_math_test.json"))
    args = ap.parse_args()

    tests = []
    failures = []

    def check(name: str, condition: bool, detail: str) -> None:
        tests.append({"name": name, "pass": bool(condition), "detail": detail})
        if not condition:
            failures.append(f"{name}: {detail}")

    check("origin_z0", abs(lon_to_x(0, 0) - 128) < 1e-12 and abs(lat_to_y(0, 0) - 128) < 1e-12,
          f"(0,0) Z0 -> ({lon_to_x(0, 0):.6f}, {lat_to_y(0, 0):.6f})")

    z = 12
    wx, wy = lonlat_to_world(CENTER_LON, CENTER_LAT, z)
    rlon, rlat = world_to_lonlat(wx, wy, z)
    err_lon = abs(rlon - CENTER_LON)
    err_lat = abs(rlat - CENTER_LAT)
    check("world_roundtrip_z12", err_lon < 1e-11 and err_lat < 1e-11,
          f"world=({wx:.6f},{wy:.6f}) roundtrip err=({err_lon:.3e},{err_lat:.3e}) deg")

    cwx, cwy = lonlat_to_world(CENTER_LON, CENTER_LAT, z)
    tx0 = math.floor(cwx / TILE)
    tx1 = tx0 + 1
    check("tile_screen_alignment", abs((tx1 * TILE - cwx) - (tx0 * TILE - cwx) - TILE) < 1e-9,
          f"center tile=({tx0},{math.floor(cwy // TILE)}), adjacent tile origin offset = {((tx1 * TILE - cwx) - (tx0 * TILE - cwx)):.6f} px")

    sx, sy = 240 + 37, 152 - 21
    lon1, lat1 = screen_to_lonlat(sx, sy, CENTER_LON, CENTER_LAT, z)
    sx2, sy2 = lonlat_to_screen(lon1, lat1, CENTER_LON, CENTER_LAT, z)
    check("screen_roundtrip", abs(sx2 - sx) < 1e-6 and abs(sy2 - sy) < 1e-6,
          f"screen({sx},{sy}) -> geo({lon1:.7f},{lat1:.7f}) -> screen({sx2:.6f},{sy2:.6f})")

    # Simulate one drag frame: panByPixels(dx=+37, dy=-21): center world moves (-dx, -dy).
    dx, dy = 37, -21
    nwx, nwy = cwx - dx, cwy - dy
    nlon, nlat = world_to_lonlat(nwx, nwy, z)
    old_sx, old_sy = lonlat_to_screen(CENTER_LON, CENTER_LAT, nlon, nlat, z)
    check("drag_pan_continuity", abs(old_sx - (ANCHOR_X + dx)) < 1e-6 and abs(old_sy - (ANCHOR_Y + dy)) < 1e-6,
          f"drag({dx},{dy}) -> old center screen=({old_sx:.6f},{old_sy:.6f}), expected=({ANCHOR_X + dx},{ANCHOR_Y + dy})")

    zoom_checks = []
    ok_zoom = True
    for zz in range(8, 17):
        px, py = lonlat_to_screen(CENTER_LON, CENTER_LAT, CENTER_LON, CENTER_LAT, zz)
        zoom_checks.append({"zoom": zz, "screen": [round(px, 9), round(py, 9)]})
        ok_zoom = ok_zoom and abs(px - ANCHOR_X) < 1e-9 and abs(py - ANCHOR_Y) < 1e-9
    check("zoom_center_continuity", ok_zoom, "center lon/lat projects to anchor (240,152) at Z8..Z16")

    boundary_bounds = {"west": 113.3, "south": 37.4, "east": 115.3125, "north": 38.9}
    boundary_x = lon_to_x(boundary_bounds["east"], 8) / TILE
    _, boundary_max_x, _, _ = tile_range(boundary_bounds, 8)
    east_x = lon_to_x(FULL["east"], 8) / TILE
    _, max_x_8, _, _ = tile_range(FULL, 8)
    check("east_boundary_exclusive", abs(boundary_x - 210.0) < 1e-9 and boundary_max_x == 209 and max_x_8 == 210,
          f"Z8 boundary east tile={boundary_x:.1f} -> maxX={boundary_max_x}; actual 115.5 -> tile {east_x:.4f}, maxX={max_x_8}")

    full_counts = {}
    city_counts = {}
    for zz in range(8, 15):
        x0, x1, y0, y1 = tile_range(FULL, zz)
        full_counts[zz] = {"minX": x0, "maxX": x1, "minY": y0, "maxY": y1, "tiles": (x1 - x0 + 1) * (y1 - y0 + 1)}
    for zz in range(15, 17):
        x0, x1, y0, y1 = tile_range(CITY, zz)
        city_counts[zz] = {"minX": x0, "maxX": x1, "minY": y0, "maxY": y1, "tiles": (x1 - x0 + 1) * (y1 - y0 + 1)}

    vr = {}
    for zz in range(8, 17):
        x0, x1, y0, y1 = visible_range(CENTER_LON, CENTER_LAT, zz, 0, 28, 480, 248)
        vr[zz] = {"minX": x0, "maxX": x1, "minY": y0, "maxY": y1, "tiles": (x1 - x0 + 1) * (y1 - y0 + 1)}
    max_visible = max(v["tiles"] for v in vr.values())
    check("visible_tiles_bounded", max_visible <= 6, f"max visible tiles in 480x248 viewport = {max_visible} (cache has 18 slots)")

    expected_total = sum(v["tiles"] for v in full_counts.values()) + sum(v["tiles"] for v in city_counts.values())
    result = {
        "passed": len(failures) == 0,
        "test_count": len(tests),
        "failures": failures,
        "tests": tests,
        "default_view": {"lon": CENTER_LON, "lat": CENTER_LAT, "zoom": 12, "world_px": {"x": wx, "y": wy}},
        "viewport": {"width": 480, "height": 248, "anchor": [ANCHOR_X, ANCHOR_Y], "tile": 256, "max_visible_tiles": max_visible},
        "full_region_tiles_z8_14": full_counts,
        "city_detail_tiles_z15_16": city_counts,
        "expected_full_pack_tiles": expected_total,
        "visible_tiles_by_zoom_at_default_center": vr,
        "zoom_center_projection": zoom_checks,
    }
    args.json_out.parent.mkdir(parents=True, exist_ok=True)
    args.json_out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if not failures else 1


if __name__ == "__main__":
    raise SystemExit(main())
