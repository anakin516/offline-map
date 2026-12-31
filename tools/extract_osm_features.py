#!/usr/bin/env python3
"""Extract Shijiazhuang map features from an offline OSM PBF using pyosmium."""

from __future__ import annotations

import argparse
import json
import math
import pickle
import time
from collections import Counter
from pathlib import Path

import osmium


HIGHWAY_MAP = {
    "motorway": (1, 0), "trunk": (1, 1), "primary": (1, 2), "secondary": (1, 3),
    "tertiary": (1, 4), "unclassified": (1, 5), "residential": (1, 6),
    "living_street": (1, 6), "pedestrian": (1, 6), "road": (1, 5),
    "service": (1, 7),
    "motorway_link": (1, 8), "trunk_link": (1, 8), "primary_link": (1, 8),
    "secondary_link": (1, 8), "tertiary_link": (1, 8),
}
RAILWAYS = {"rail", "subway", "light_rail", "tram", "narrow_gauge", "monorail"}
WATERWAYS = {"river", "canal", "stream", "drain", "ditch"}
PLACES = {
    "state": 0, "province": 0, "city": 1, "town": 2, "borough": 3,
    "suburb": 3, "quarter": 4, "neighbourhood": 4, "village": 5,
    "hamlet": 6, "locality": 6,
}
PLACE_VALUES = list(PLACES.keys()) + ["country"]
LANDUSE_GROUPS = {
    "reservoir": "water", "basin": "water",
    "forest": "wood", "farmland": "farmland", "farmyard": "farmland", "orchard": "farmland", "vineyard": "farmland",
    "residential": "residential", "commercial": "commercial", "retail": "commercial",
    "industrial": "industrial", "railway": "industrial", "construction": "industrial", "quarry": "industrial",
    "cemetery": "cemetery", "military": "military", "education": "civic", "hospital": "civic",
    "grass": "grass", "meadow": "grass", "recreation_ground": "grass",
}


def parse_population(value: str | None) -> int:
    if not value:
        return 0
    digits = value.replace(",", "").strip()
    try:
        return int(float(digits))
    except ValueError:
        return 0


def extract_pbf(pbf: Path, bbox: tuple[float, float, float, float], out: Path) -> dict:
    west, south, east, north = bbox
    margin = 0.03
    t0 = time.time()

    pairs = []
    for k, vals in (
        ("place", PLACE_VALUES),
        ("highway", list(HIGHWAY_MAP.keys())),
        ("railway", sorted(RAILWAYS)),
        ("waterway", sorted(WATERWAYS) + ["riverbank"]),
        ("natural", ["water", "wood", "scrub", "heath", "grassland", "wetland", "peak", "sand", "beach"]),
        ("landuse", list(LANDUSE_GROUPS.keys())),
        ("leisure", ["park", "garden", "nature_reserve", "recreation_ground", "golf_course"]),
        ("water", ["lake", "pond", "reservoir", "river", "canal", "stream", "drain", "basin"]),
        ("aeroway", ["aerodrome", "runway", "taxiway"]),
        ("boundary", ["administrative"]),
    ):
        pairs.extend((k, v) for v in vals)

    fp = osmium.FileProcessor(str(pbf)).with_areas()
    fp.with_filter(osmium.filter.TagFilter(*pairs))

    places: list[tuple] = []
    lines: list[tuple] = []
    areas: list[tuple] = []
    counts: Counter[str] = Counter()
    n_seen = 0

    def area_kind(tags) -> tuple[str, str] | None:
        natural = tags.get("natural")
        landuse = tags.get("landuse")
        leisure = tags.get("leisure")
        waterway = tags.get("waterway")
        water = tags.get("water")
        aeroway = tags.get("aeroway")
        if natural == "water" or waterway == "riverbank" or landuse in ("reservoir", "basin") or water in ("lake", "pond", "reservoir", "river", "canal", "basin"):
            return "water", (landuse or natural or "water")
        if landuse in LANDUSE_GROUPS:
            return "area", LANDUSE_GROUPS[landuse]
        if natural in ("wood",):
            return "area", "wood"
        if natural in ("scrub", "heath", "grassland", "wetland", "sand", "beach"):
            return "area", "grass" if natural in ("scrub", "heath", "grassland", "wetland") else "sand"
        if leisure in ("park", "garden", "nature_reserve", "recreation_ground", "golf_course"):
            return "area", "park"
        if aeroway == "aerodrome":
            return "area", "aerodrome"
        return None

    for obj in fp:
        n_seen += 1
        if n_seen % 100000 == 0:
            print(f"[extract] objects={n_seen} places={len(places)} lines={len(lines)} areas={len(areas)} elapsed={time.time()-t0:.1f}s", flush=True)
        tags = obj.tags
        if obj.is_node():
            name = tags.get("name:zh") or tags.get("name") or tags.get("name:en")
            if not name:
                continue
            try:
                lon, lat = obj.location.lon, obj.location.lat
            except osmium.InvalidLocationError:
                continue
            if not (west - margin <= lon <= east + margin and south - margin <= lat <= north + margin):
                continue
            place = tags.get("place")
            if place in PLACES:
                rank = PLACES[place]
                pop = parse_population(tags.get("population"))
                places.append((lon, lat, rank, pop, name, place))
                counts["place:" + place] += 1
            elif tags.get("natural") == "peak":
                try:
                    ele = int(float(tags.get("ele", "0").split()[0]))
                except Exception:
                    ele = 0
                places.append((lon, lat, 7, ele, name, "peak"))
                counts["place:peak"] += 1
            continue

        if obj.is_way():
            hw = tags.get("highway")
            rw = tags.get("railway")
            ww = tags.get("waterway")
            boundary = tags.get("boundary")
            if hw in HIGHWAY_MAP:
                kind = "highway"
                sub = HIGHWAY_MAP[hw][1]
            elif rw in RAILWAYS:
                kind = "railway"
                sub = {"rail": 0, "subway": 1, "light_rail": 1, "tram": 2, "narrow_gauge": 0, "monorail": 2}[rw]
            elif ww in WATERWAYS:
                kind = "waterway"
                sub = {"river": 0, "canal": 1, "stream": 2, "drain": 3, "ditch": 3}[ww]
            elif boundary == "administrative":
                try:
                    admin = int(tags.get("admin_level", "0"))
                except ValueError:
                    admin = 0
                if admin not in (2, 4, 6, 8, 9):
                    continue
                kind = "boundary"
                sub = admin
            else:
                continue
            coords = []
            min_lon = min_lat = 1e9
            max_lon = max_lat = -1e9
            for node in obj.nodes:
                try:
                    lon, lat = node.lon, node.lat
                except osmium.InvalidLocationError:
                    continue
                if lon < -180 or lon > 180 or lat < -85 or lat > 85:
                    continue
                coords.extend((lon, lat))
                if lon < min_lon: min_lon = lon
                if lon > max_lon: max_lon = lon
                if lat < min_lat: min_lat = lat
                if lat > max_lat: max_lat = lat
            if len(coords) < 4:
                continue
            if max_lon < west - margin or min_lon > east + margin or max_lat < south - margin or min_lat > north + margin:
                continue
            name = tags.get("name:zh") or tags.get("name") or tags.get("name:en") or ""
            lines.append((kind, sub, name, coords, min_lon, min_lat, max_lon, max_lat))
            counts["line:" + kind] += 1
            continue

        if obj.is_area():
            ak = area_kind(tags)
            if not ak:
                continue
            category, sub = ak
            outers = []
            inners = []
            min_lon = min_lat = 1e9
            max_lon = max_lat = -1e9
            valid_outer = 0
            for ring in obj.outer_rings():
                coords = []
                for n in ring:
                    try:
                        lon, lat = n.lon, n.lat
                    except osmium.InvalidLocationError:
                        continue
                    coords.extend((lon, lat))
                    if lon < min_lon: min_lon = lon
                    if lon > max_lon: max_lon = lon
                    if lat < min_lat: min_lat = lat
                    if lat > max_lat: max_lat = lat
                if len(coords) >= 8:
                    outers.append(coords)
                    valid_outer += 1
            if not outers:
                continue
            if max_lon < west - margin or min_lon > east + margin or max_lat < south - margin or min_lat > north + margin:
                continue
            # Inner rings are rare for most selections; collect them for water/green areas.
            if category == "water" or sub in ("wood", "park", "grass"):
                try:
                    for oring in obj.outer_rings():
                        for iring in obj.inner_rings(oring):
                            coords = []
                            for n in iring:
                                try:
                                    coords.extend((n.lon, n.lat))
                                except osmium.InvalidLocationError:
                                    continue
                            if len(coords) >= 8:
                                inners.append(coords)
                except Exception:
                    pass
            name = tags.get("name:zh") or tags.get("name") or tags.get("name:en") or ""
            areas.append((category, sub, name, outers, inners, min_lon, min_lat, max_lon, max_lat))
            counts["area:" + category + ":" + sub] += 1

    meta = {
        "source_pbf": str(pbf),
        "bbox_margin": [west - margin, south - margin, east + margin, north + margin],
        "extract_seconds": round(time.time() - t0, 2),
        "filtered_objects_seen": n_seen,
        "places": len(places),
        "lines": len(lines),
        "areas": len(areas),
        "counts": dict(counts.most_common()),
    }
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("wb") as f:
        pickle.dump({"meta": meta, "places": places, "lines": lines, "areas": areas}, f, protocol=pickle.HIGHEST_PROTOCOL)
    out.with_suffix(out.suffix + ".json").write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(meta, ensure_ascii=False, indent=2))
    return meta


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--pbf", type=Path, default=Path("factory_input/hebei-latest.osm.pbf"))
    ap.add_argument("--out", type=Path, default=Path("factory_input/features.pkl"))
    ap.add_argument("--west", type=float, default=113.3)
    ap.add_argument("--south", type=float, default=37.4)
    ap.add_argument("--east", type=float, default=115.5)
    ap.add_argument("--north", type=float, default=38.9)
    args = ap.parse_args()
    extract_pbf(args.pbf, (args.west, args.south, args.east, args.north), args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
