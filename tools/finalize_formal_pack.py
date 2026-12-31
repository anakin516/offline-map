#!/usr/bin/env python3
"""Write map.json/provenance for the rendered formal Shijiazhuang OSM pack."""

from __future__ import annotations

import argparse
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path


FULL_BOUNDS = {"west": 113.3, "south": 37.4, "east": 115.5, "north": 38.9}
CITY_BOUNDS = {"west": 113.7, "south": 37.7, "east": 114.9, "north": 38.4}


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--pack-root", type=Path, default=Path("formal_map_pack"))
    ap.add_argument("--pbf", type=Path, default=Path("factory_input/hebei-latest.osm.pbf"))
    ap.add_argument("--features-meta", type=Path, default=Path("factory_input/features.pkl.json"))
    ap.add_argument("--pbf-url", default="https://download.openstreetmap.fr/extracts/asia/china/hebei-latest.osm.pbf")
    ap.add_argument("--pbf-last-modified", default="2026-12-25T00:47:04Z")
    ap.add_argument("--pbf-etag", default="\"6b2dbd08-7259fb6\"")
    args = ap.parse_args()

    data_root = args.pack_root.resolve() / "maps" / "shijiazhuang"
    data_root.mkdir(parents=True, exist_ok=True)
    pbf_sha = sha256(args.pbf)
    features_meta = json.loads(args.features_meta.read_text(encoding="utf-8")) if args.features_meta.exists() else {}
    render_summary = json.loads((args.pack_root / "render_summary.json").read_text(encoding="utf-8")) if (args.pack_root / "render_summary.json").exists() else {}
    generated = datetime.now(timezone.utc).isoformat(timespec="seconds")

    cfg = {
        "format": "offline-xyz-png-v1",
        "name": "Shijiazhuang OSM Offline Map",
        "name_short": "Shijiazhuang OSM",
        "data_kind": "osm_offline_render",
        "demo": False,
        "scheme": "xyz",
        "projection": "web_mercator",
        "tile_size": 256,
        "tile_format": "png",
        "path_template": "osm/{z}/{x}/{y}.png",
        "bounds": FULL_BOUNDS,
        "zoom": {"min": 8, "max": 16},
        "default_view": {"lon": 114.5149, "lat": 38.0428, "zoom": 12},
        "regions": [
            {"id": "full", "bounds": FULL_BOUNDS, "zoom": {"min": 8, "max": 14}},
            {"id": "city_detail", "bounds": CITY_BOUNDS, "zoom": {"min": 15, "max": 16}},
        ],
        "layers": [
            {"id": "osm", "name": "OSM Raster", "type": "xyz_png", "path": "osm", "active": True}
        ],
        "attribution": "\u00a9 OpenStreetMap contributors (ODbL 1.0)",
        "attribution_short": "\u00a9 OpenStreetMap contributors",
        "license": "OpenStreetMap data \u00a9 OpenStreetMap contributors, ODbL 1.0. Raster render style: Offline Map V0.8.0 local OSM renderer (this project).",
        "source_note": "Offline-rendered from the OpenStreetMap France Hebei extract (hebei-latest.osm.pbf, Last-Modified 2026-12-25, retrieved 2026-12-27) on a local Windows machine. No public OSM tile server was used.",
        "provenance": {
            "data_source": "OpenStreetMap contributors via OpenStreetMap France extracts",
            "provider": "download.openstreetmap.fr (OpenStreetMap France)",
            "source_url": args.pbf_url,
            "source_extract": "asia/china/hebei-latest.osm.pbf",
            "source_last_modified": args.pbf_last_modified,
            "source_etag": args.pbf_etag,
            "source_pbf_sha256": pbf_sha,
            "source_pbf_bytes": args.pbf.stat().st_size,
            "retrieved_date": "2026-12-27",
            "data_license": "ODbL 1.0",
            "render_style_license": "Project-generated style (Offline Map V0.8.0); no third-party style data used.",
            "renderer": "tools/extract_osm_features.py + tools/render_osm_pack.py (local PIL/Web Mercator renderer)",
            "rendered_utc": generated,
            "network_tiles_fetched": False,
        },
    }
    (data_root / "map.json").write_text(json.dumps(cfg, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    provenance = {
        **cfg["provenance"],
        "extract_stats": features_meta,
        "render_summary": render_summary,
        "map_json_sha256": sha256(data_root / "map.json"),
    }
    (data_root / "provenance.json").write_text(json.dumps(provenance, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    attribution = """Offline Map V0.8.0 - Shijiazhuang OSM Offline Map
=======================================================

Map data (c) OpenStreetMap contributors, available under the Open Database
License (ODbL) 1.0: https://www.openstreetmap.org/copyright
https://opendatacommons.org/licenses/odbl/1-0/

Source extract: OpenStreetMap France
  https://download.openstreetmap.fr/extracts/asia/china/hebei-latest.osm.pbf
  Last-Modified: 2026-12-25T00:47:04Z
  SHA256: %s

Rendered locally on 2026-12-27 using the project's own offline Web Mercator
raster renderer. No OpenStreetMap public tile server was downloaded or scraped.

Range: full region lon 113.3-115.5, lat 37.4-38.9 at Z8-14; city detail
lon 113.7-114.9, lat 37.7-38.4 at Z15-16. 256x256 XYZ PNG, Web Mercator.
""" % pbf_sha
    (data_root / "ATTRIBUTION.txt").write_text(attribution, encoding="utf-8")
    print(json.dumps({"map_json": str(data_root / "map.json"), "pbf_sha256": pbf_sha, "padded": bool(features_meta), "render_tiles": render_summary.get("tiles")}, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
