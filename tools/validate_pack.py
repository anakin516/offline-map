#!/usr/bin/env python3
"""Validate a Offline Map XYZ PNG map pack without modifying it."""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
from collections import defaultdict
from pathlib import Path


PNG_SIG = b"\x89PNG\r\n\x1a\n"


def world_x(lon: float, z: int) -> float:
    return (lon + 180.0) / 360.0 * (256.0 * (1 << z))


def world_y(lat: float, z: int) -> float:
    lat = max(-85.05112878, min(85.05112878, lat))
    rad = math.radians(lat)
    return (1.0 - math.log(math.tan(rad) + 1.0 / math.cos(rad)) / math.pi) * 0.5 * (256.0 * (1 << z))


def tile_range(bounds: dict, z: int) -> tuple[int, int, int, int]:
    x0 = world_x(float(bounds["west"]), z) / 256.0
    x1 = world_x(float(bounds["east"]), z) / 256.0
    y0 = world_y(float(bounds["north"]), z) / 256.0
    y1 = world_y(float(bounds["south"]), z) / 256.0
    max_tile = (1 << z) - 1
    return (
        max(0, int(math.floor(x0))),
        min(max_tile, int(math.ceil(x1)) - 1),
        max(0, int(math.floor(y0))),
        min(max_tile, int(math.ceil(y1)) - 1),
    )


def tile_in_regions(tiles: list[dict], z: int, x: int, y: int) -> bool:
    for region in tiles:
        zr = region.get("zoom", {})
        if z < int(zr.get("min", 0)) or z > int(zr.get("max", 99)):
            continue
        min_x, max_x, min_y, max_y = tile_range(region["bounds"], z)
        if min_x <= x <= max_x and min_y <= y <= max_y:
            return True
    return False


def read_png_header(path: Path) -> tuple[bool, str, int | None, int | None]:
    try:
        with path.open("rb") as f:
            head = f.read(29)
    except OSError as exc:
        return False, f"read error: {exc}", None, None
    if len(head) < 29:
        return False, "file too short", None, None
    if head[:8] != PNG_SIG:
        return False, "bad PNG signature", None, None
    if head[8:16] != b"\x00\x00\x00\rIHDR":
        return False, "missing IHDR", None, None
    width, height = struct.unpack(">II", head[16:24])
    bit_depth, color_type = head[24], head[25]
    if bit_depth not in (1, 2, 4, 8, 16) or color_type not in (0, 2, 3, 4, 6):
        return False, f"unsupported PNG format depth={bit_depth} color={color_type}", width, height
    if head[26] != 0 or head[27] != 0 or head[28] not in (0, 1):
        return False, "bad PNG compression/filter/interlace", width, height
    return True, "ok", width, height


def validate(bounds: dict, zoom: dict, regions: list[dict], pack_root: Path, strict_attribution: bool) -> tuple[list[str], list[str], dict]:
    errors: list[str] = []
    warnings: list[str] = []
    data_root = pack_root / "maps" / "shijiazhuang"
    map_json_path = data_root / "map.json"
    if not map_json_path.exists():
        return [f"missing {map_json_path}"], warnings, {}
    try:
        cfg = json.loads(map_json_path.read_text(encoding="utf-8"))
    except Exception as exc:  # noqa: BLE001
        return [f"map.json parse error: {exc}"], warnings, {}

    if cfg.get("format") != "offline-xyz-png-v1":
        errors.append(f"unsupported format: {cfg.get('format')!r}")
    if int(cfg.get("tile_size", 0)) != 256:
        errors.append(f"tile_size must be 256, got {cfg.get('tile_size')!r}")
    if cfg.get("scheme") != "xyz" or cfg.get("projection") != "web_mercator":
        errors.append("scheme must be xyz and projection must be web_mercator")

    b = cfg.get("bounds", {})
    if not all(k in b for k in ("west", "south", "east", "north")):
        errors.append("bounds must contain west/south/east/north")
    elif not (float(b["west"]) < float(b["east"]) and float(b["south"]) < float(b["north"])):
        errors.append("bounds west/east or south/north order is invalid")

    zr = cfg.get("zoom", {})
    if not (1 <= int(zr.get("min", 0)) <= int(zr.get("max", 0)) <= 18):
        errors.append(f"invalid zoom range: {zr!r}")
    demo = bool(cfg.get("demo", False)) or cfg.get("data_kind") == "demo_synthetic"
    attribution = str(cfg.get("attribution", "")).strip()
    license_text = str(cfg.get("license", "")).strip()
    if not attribution:
        errors.append("attribution is required")
    if not license_text:
        errors.append("license is required")
    if demo:
        marker = (attribution + " " + str(cfg.get("attribution_short", ""))).upper()
        if "DEMO" not in marker or "NOT" not in marker:
            errors.append("demo pack attribution must clearly state DEMO / NOT OSM")
    elif strict_attribution:
        if cfg.get("data_kind") == "osm_offline_render" and "openstreetmap" not in attribution.lower():
            errors.append("OSM pack attribution must contain OpenStreetMap")

    if not isinstance(cfg.get("layers"), list) or not cfg["layers"]:
        errors.append("layers must be a non-empty array")
        layer_path = "osm"
    else:
        layer_path = str(cfg["layers"][0].get("path", "osm"))

    tiles_root = data_root / layer_path
    if not tiles_root.is_dir():
        errors.append(f"tile directory missing: {tiles_root}")
        return errors, warnings, {}

    png_by_zoom: dict[int, int] = defaultdict(int)
    bytes_by_zoom: dict[int, int] = defaultdict(int)
    invalid_png: list[str] = []
    outside_region: list[str] = []
    total_files = 0
    total_bytes = 0
    min_z = int(zr.get("min", 0))
    max_z = int(zr.get("max", 0))

    for zp in sorted(tiles_root.iterdir(), key=lambda p: p.name):
        if not zp.is_dir() or not zp.name.isdigit():
            continue
        z = int(zp.name)
        if z < min_z or z > max_z:
            warnings.append(f"zoom directory outside declared zoom range: Z{z}")
        for xp in sorted(zp.iterdir(), key=lambda p: p.name):
            if not xp.is_dir() or not xp.name.isdigit():
                continue
            x = int(xp.name)
            for yp in sorted(xp.glob("*.png")):
                if not yp.stem.isdigit():
                    invalid_png.append(f"non-numeric tile name: {yp.relative_to(tiles_root)}")
                    continue
                y = int(yp.stem)
                total_files += 1
                sz = yp.stat().st_size
                total_bytes += sz
                png_by_zoom[z] += 1
                bytes_by_zoom[z] += sz
                if not tile_in_regions(regions, z, x, y):
                    outside_region.append(f"{z}/{x}/{y}")
                ok, why, w, h = read_png_header(yp)
                if not ok or w != 256 or h != 256:
                    invalid_png.append(f"{z}/{x}/{y}.png: {why} ({w}x{h})")

    if invalid_png:
        errors.extend(invalid_png[:20])
        if len(invalid_png) > 20:
            errors.append(f"... {len(invalid_png) - 20} more invalid PNG files")
    if outside_region:
        warnings.append(f"{len(outside_region)} tile(s) outside declared regions (first: {outside_region[0]})")
    if total_files == 0:
        errors.append("no PNG tiles found")

    coverage = cfg.get("demo_coverage") if isinstance(cfg.get("demo_coverage"), dict) else None
    expected_total = None
    if coverage and coverage.get("mode") == "center_3x3_each_zoom":
        expected_total = int(coverage["zoom"]["max"]) - int(coverage["zoom"]["min"]) + 1
        expected_total *= int(coverage.get("tiles_per_zoom", 9))
        if total_files != expected_total:
            errors.append(f"demo coverage expects {expected_total} tiles, found {total_files}")
    elif regions:
        expected_total = 0
        for z in range(min_z, max_z + 1):
            covered: set[tuple[int, int]] = set()
            for region in regions:
                rz = region.get("zoom", {})
                if z < int(rz.get("min", min_z)) or z > int(rz.get("max", max_z)):
                    continue
                min_x, max_x, min_y, max_y = tile_range(region["bounds"], z)
                for tx in range(min_x, max_x + 1):
                    for ty in range(min_y, max_y + 1):
                        covered.add((tx, ty))
            expected_total += len(covered)

    summary = {
        "pack_root": str(pack_root),
        "format": cfg.get("format"),
        "name": cfg.get("name"),
        "data_kind": cfg.get("data_kind"),
        "demo": demo,
        "attribution": attribution,
        "license": license_text,
        "tile_count": total_files,
        "total_bytes": total_bytes,
        "tiles_by_zoom": dict(sorted(png_by_zoom.items())),
        "bytes_by_zoom": dict(sorted(bytes_by_zoom.items())),
        "invalid_png_count": len(invalid_png),
        "outside_region_count": len(outside_region),
        "expected_tiles_for_declared_regions": expected_total,
        "errors": errors,
        "warnings": warnings,
    }
    return errors, warnings, summary


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--pack-root", type=Path, default=Path("map_pack"), help="Pack root containing maps/shijiazhuang")
    ap.add_argument("--json-out", type=Path, default=None)
    args = ap.parse_args()

    pack_root = args.pack_root.resolve()
    data_root = pack_root / "maps" / "shijiazhuang"
    map_json = data_root / "map.json"
    if not map_json.exists():
        print(f"ERROR: missing {map_json}")
        return 2
    cfg = json.loads(map_json.read_text(encoding="utf-8"))
    bounds = cfg.get("bounds", {})
    zoom = cfg.get("zoom", {})
    regions = cfg.get("regions")
    if not regions:
        regions = [{"bounds": bounds, "zoom": zoom}]

    errors, warnings, summary = validate(bounds, zoom, regions, pack_root, strict_attribution=True)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    if errors:
        print(f"FAILED: {len(errors)} error(s)", file=sys.stderr)
        return 1
    print("VALID: pack structure, attribution and PNG headers are OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
