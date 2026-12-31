#!/usr/bin/env python3
"""Build a Offline Map pack from OFFLINE XYZ PNG tiles or PNG MBTiles.

This tool performs NO network access and never downloads map tiles. Supply
either (A) a directory of already-rendered standard XYZ PNG tiles produced by
an offline renderer such as Tilemaker/MapLibre/Planetiler, or (B) an MBTiles
file with raster PNG tiles exported by a licensed provider or offline tool.

Do NOT use tiles bulk-downloaded from OpenStreetMap's public tile servers.
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import sqlite3
import struct
import sys
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path

from validate_pack import read_png_header, tile_in_regions, validate


VERSION = "0.1.0"
FULL_BOUNDS = {"west": 113.3, "south": 37.4, "east": 115.5, "north": 38.9}
CITY_BOUNDS = {"west": 113.7, "south": 37.7, "east": 114.9, "north": 38.4}


def default_regions() -> list[dict]:
    return [
        {"id": "full", "bounds": dict(FULL_BOUNDS), "zoom": {"min": 8, "max": 14}},
        {"id": "city_detail", "bounds": dict(CITY_BOUNDS), "zoom": {"min": 15, "max": 16}},
    ]


def is_inside_tree(path: Path, parent: Path) -> bool:
    try:
        path.resolve().relative_to(parent.resolve())
        return True
    except ValueError:
        return False


def iter_xyz(xyz_root: Path, regions: list[dict], zmin: int, zmax: int):
    for zp in sorted(xyz_root.iterdir(), key=lambda p: p.name):
        if not zp.is_dir() or not zp.name.isdigit():
            continue
        z = int(zp.name)
        if z < zmin or z > zmax:
            continue
        for xp in sorted(zp.iterdir(), key=lambda p: p.name):
            if not xp.is_dir() or not xp.name.isdigit():
                continue
            x = int(xp.name)
            for yp in sorted(xp.glob("*.png")):
                if not yp.stem.isdigit():
                    continue
                y = int(yp.stem)
                if not tile_in_regions(regions, z, x, y):
                    continue
                yield z, x, y, yp.read_bytes(), str(yp)


def iter_mbtiles(mbtiles: Path, regions: list[dict], zmin: int, zmax: int):
    con = sqlite3.connect(f"file:{mbtiles.as_posix()}?mode=ro", uri=True)
    try:
        cur = con.cursor()
        tables = {r[0] for r in cur.execute("SELECT name FROM sqlite_master WHERE type='table'")}
        if "tiles" not in tables:
            raise RuntimeError("MBTiles has no 'tiles' table")
        q = (
            "SELECT zoom_level, tile_column, tile_row, tile_data FROM tiles "
            "WHERE zoom_level >= ? AND zoom_level <= ?"
        )
        for z, x, tms_y, data in cur.execute(q, (zmin, zmax)):
            z, x, tms_y = int(z), int(x), int(tms_y)
            if z < 0 or z > 22:
                continue
            y = (1 << z) - 1 - tms_y
            if not tile_in_regions(regions, z, x, y):
                continue
            yield z, x, y, bytes(data), f"mbtiles:{z}/{x}/{y}"
    finally:
        con.close()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--source-xyz", type=Path, help="Directory containing {z}/{x}/{y}.png")
    src.add_argument("--mbtiles", type=Path, help="MBTiles SQLite file containing PNG raster tiles")
    ap.add_argument("--output", type=Path, default=Path("map_pack_prod"), help="Pack root (creates maps/shijiazhuang)")
    ap.add_argument("--overwrite", action="store_true", help="Replace output/maps/shijiazhuang if it exists")

    ap.add_argument("--name", default="Shijiazhuang Offline Map")
    ap.add_argument("--name-short", default="Shijiazhuang")
    ap.add_argument("--data-kind", choices=("osm_offline_render", "licensed_raster"), required=True)
    ap.add_argument("--provider", default="")
    ap.add_argument("--source-date", default=datetime.now(timezone.utc).date().isoformat())
    ap.add_argument("--license", default="")
    ap.add_argument("--attribution", default="")
    ap.add_argument("--attribution-short", default="")
    ap.add_argument("--source-note", default="")

    ap.add_argument("--west", type=float, default=113.3)
    ap.add_argument("--south", type=float, default=37.4)
    ap.add_argument("--east", type=float, default=115.5)
    ap.add_argument("--north", type=float, default=38.9)
    ap.add_argument("--zoom-min", type=int, default=8)
    ap.add_argument("--zoom-max", type=int, default=16)
    ap.add_argument("--default-lon", type=float, default=114.5149)
    ap.add_argument("--default-lat", type=float, default=38.0428)
    ap.add_argument("--default-zoom", type=int, default=12)
    ap.add_argument("--layer-id", default="osm")
    ap.add_argument("--layer-name", default="OSM Raster")
    ap.add_argument("--layer-path", default="osm")
    ap.add_argument("--flat-region", action="store_true", help="Do not split Z15-16 into the city-detail region")
    args = ap.parse_args()

    if args.data_kind == "licensed_raster":
        missing = [n for n, v in (("--provider", args.provider), ("--license", args.license), ("--attribution", args.attribution)) if not v.strip()]
        if missing:
            ap.error("licensed_raster requires: " + ", ".join(missing))
    if not args.attribution:
        args.attribution = "\u00a9 OpenStreetMap contributors (ODbL 1.0)"
    if not args.license:
        args.license = "OpenStreetMap data \u00a9 OpenStreetMap contributors, ODbL 1.0; raster style license must be documented by the offline renderer."
    if not args.attribution_short:
        args.attribution_short = "\u00a9 OpenStreetMap contributors"
    if not args.provider:
        args.provider = "self-rendered from an offline OpenStreetMap extract"

    bounds = {"west": args.west, "south": args.south, "east": args.east, "north": args.north}
    if not (bounds["west"] < bounds["east"] and bounds["south"] < bounds["north"]):
        ap.error("invalid bounds")
    if not (1 <= args.zoom_min <= args.zoom_max <= 18):
        ap.error("invalid zoom range")
    if not (bounds["west"] <= args.default_lon <= bounds["east"] and bounds["south"] <= args.default_lat <= bounds["north"]):
        ap.error("default_view is outside bounds")

    regions = [] if args.flat_region else default_regions()
    if regions:
        regions[0]["bounds"] = {**bounds, "west": args.west, "south": args.south, "east": args.east, "north": args.north}
        for region in regions:
            region["bounds"] = dict(region["bounds"])
    else:
        regions = [{"id": "full", "bounds": bounds, "zoom": {"min": args.zoom_min, "max": args.zoom_max}}]

    output_root = args.output.resolve()
    data_root = output_root / "maps" / "shijiazhuang"
    if data_root.exists() and any(data_root.iterdir()):
        if not args.overwrite:
            ap.error(f"{data_root} already exists and is not empty; use --overwrite or a new --output")
        if not is_inside_tree(data_root, output_root):
            ap.error("refusing to remove output outside --output root")
        shutil.rmtree(data_root)
    tiles_root = data_root / args.layer_path
    tiles_root.mkdir(parents=True, exist_ok=True)

    source_xyz = args.source_xyz.resolve() if args.source_xyz else None
    mbtiles = args.mbtiles.resolve() if args.mbtiles else None
    if source_xyz and not source_xyz.is_dir():
        ap.error(f"source-xyz directory not found: {source_xyz}")
    if mbtiles and not mbtiles.is_file():
        ap.error(f"MBTiles file not found: {mbtiles}")

    iterator = (
        iter_xyz(source_xyz, regions, args.zoom_min, args.zoom_max)
        if source_xyz
        else iter_mbtiles(mbtiles, regions, args.zoom_min, args.zoom_max)
    )

    tiles_by_zoom: dict[int, int] = defaultdict(int)
    bytes_by_zoom: dict[int, int] = defaultdict(int)
    invalid: list[str] = []
    total = 0
    total_bytes = 0
    for z, x, y, data, origin in iterator:
        if len(data) < 33 or data[:8] != b"\x89PNG\r\n\x1a\n":
            invalid.append(f"{z}/{x}/{y}: not a PNG ({origin})")
            continue
        width, height = struct.unpack(">II", data[16:24])
        if width != 256 or height != 256:
            invalid.append(f"{z}/{x}/{y}: expected 256x256, got {width}x{height}")
            continue
        out_path = tiles_root / str(z) / str(x) / f"{y}.png"
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_bytes(data)
        total += 1
        total_bytes += len(data)
        tiles_by_zoom[z] += 1
        bytes_by_zoom[z] += len(data)

    if invalid:
        for msg in invalid[:20]:
            print(f"INVALID {msg}", file=sys.stderr)
        if len(invalid) > 20:
            print(f"... {len(invalid) - 20} more invalid source tiles", file=sys.stderr)
    if total == 0:
        print("ERROR: no valid 256x256 PNG tiles were imported", file=sys.stderr)
        return 1

    source_type = "xyz_dir" if source_xyz else "mbtiles_png"
    source_label = source_xyz.name if source_xyz else mbtiles.name
    map_cfg = {
        "format": "offline-xyz-png-v1",
        "name": args.name,
        "name_short": args.name_short,
        "data_kind": args.data_kind,
        "demo": False,
        "scheme": "xyz",
        "projection": "web_mercator",
        "tile_size": 256,
        "tile_format": "png",
        "path_template": f"{args.layer_path}/{{z}}/{{x}}/{{y}}.png",
        "bounds": bounds,
        "zoom": {"min": args.zoom_min, "max": args.zoom_max},
        "default_view": {"lon": args.default_lon, "lat": args.default_lat, "zoom": args.default_zoom},
        "regions": regions,
        "layers": [
            {"id": args.layer_id, "name": args.layer_name, "type": "xyz_png", "path": args.layer_path, "active": True}
        ],
        "attribution": args.attribution,
        "attribution_short": args.attribution_short,
        "license": args.license,
        "source_note": args.source_note or f"Offline import from {source_type}: {source_label}; provider: {args.provider}; source date: {args.source_date}.",
        "provenance": {
            "builder": f"build_offline_pack.py V{VERSION}",
            "source_type": source_type,
            "source_label": source_label,
            "provider": args.provider,
            "source_date": args.source_date,
            "network_used": False,
            "built_utc": datetime.now(timezone.utc).isoformat(),
        },
    }
    (data_root / "map.json").write_text(json.dumps(map_cfg, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    provenance = {
        **map_cfg["provenance"],
        "data_kind": args.data_kind,
        "attribution": args.attribution,
        "license": args.license,
        "total_tiles": total,
        "total_bytes": total_bytes,
        "tiles_by_zoom": dict(sorted(tiles_by_zoom.items())),
        "bytes_by_zoom": dict(sorted(bytes_by_zoom.items())),
        "invalid_source_tiles": invalid,
    }
    (data_root / "provenance.json").write_text(json.dumps(provenance, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    errors, _warnings, summary = validate(bounds, map_cfg["zoom"], regions, output_root, strict_attribution=True)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if errors or invalid:
        print(f"Finished with errors: validation={len(errors)}, invalid_source={len(invalid)}", file=sys.stderr)
        return 1
    print(f"OK: wrote {total} tiles ({total_bytes} bytes) to {data_root}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
