#!/usr/bin/env python3
"""Deterministic reference simulation of the firmware's tile LRU and render budget.

This models the C++ policy (18 slots, 1 load/frame while dragging, 2 idle) and
the real demo pack layout. It is a host-side model, not a hardware benchmark.
"""

from __future__ import annotations

import argparse
import json
import math
from collections import OrderedDict
from pathlib import Path

from validate_pack import tile_in_regions


TILE = 256.0
VIEW_X, VIEW_Y, VIEW_W, VIEW_H = 0, 28, 480, 248
ANCHOR_X, ANCHOR_Y = 240, 152
CACHE_SLOTS = 18
MAX_LOADS_DRAG = 1
MAX_LOADS_IDLE = 2
TILE_BYTES = 256 * 256 * 2
CANVAS_BYTES = 480 * 320 * 2
SCRATCH_BYTES = 512 * 1024
FULL_BOUNDS = {"west": 113.3, "south": 37.4, "east": 115.5, "north": 38.9}
CITY_BOUNDS = {"west": 113.7, "south": 37.7, "east": 114.9, "north": 38.4}
CENTER = {"lon": 114.5149, "lat": 38.0428, "zoom": 12}


def world_size(z: int) -> float:
    return TILE * (1 << z)


def lon_to_x(lon: float, z: int) -> float:
    return (lon + 180.0) / 360.0 * world_size(z)


def lat_to_y(lat: float, z: int) -> float:
    lat = max(-85.05112878, min(85.05112878, lat))
    rad = math.radians(lat)
    return (1.0 - math.log(math.tan(rad) + 1.0 / math.cos(rad)) / math.pi) * 0.5 * world_size(z)


def world_to_lonlat(wx: float, wy: float, z: int) -> tuple[float, float]:
    ws = world_size(z)
    lon = wx / ws * 360.0 - 180.0
    n = math.pi - (2.0 * math.pi * wy) / ws
    lat = math.degrees(math.atan(math.sinh(n)))
    return lon, max(-85.05112878, min(85.05112878, lat))


def clamp_center(lon: float, lat: float, bounds: dict) -> tuple[float, float]:
    return (
        max(bounds["west"], min(bounds["east"], lon)),
        max(bounds["south"], min(bounds["north"], lat)),
    )


def visible_tiles(lon: float, lat: float, z: int) -> list[tuple[int, int, int]]:
    cwx, cwy = lon_to_x(lon, z), lat_to_y(lat, z)
    left = cwx + (VIEW_X - ANCHOR_X)
    right = cwx + (VIEW_X + VIEW_W - ANCHOR_X)
    top = cwy + (VIEW_Y - ANCHOR_Y)
    bottom = cwy + (VIEW_Y + VIEW_H - ANCHOR_Y)
    eps = 1e-6
    max_tile = (1 << z) - 1
    min_x = max(0, math.floor(left / TILE))
    max_x = min(max_tile, math.floor((right - eps) / TILE))
    min_y = max(0, math.floor(top / TILE))
    max_y = min(max_tile, math.floor((bottom - eps) / TILE))
    return [(z, tx, ty) for ty in range(min_y, max_y + 1) for tx in range(min_x, max_x + 1)]


class TileCacheModel:
    def __init__(self, slots: int = CACHE_SLOTS):
        self.slots = slots
        self.entries: OrderedDict[tuple[int, int, int], str] = OrderedDict()
        self.tick = 0
        self.stats = {
            "requests": 0, "hits": 0, "misses": 0, "loads": 0, "evictions": 0,
            "missingTiles": 0, "decodeFailures": 0, "negativeHits": 0, "maxUsedSlots": 0,
        }

    def get(self, key: tuple[int, int, int], allow_load: bool, loader) -> tuple[str, bool]:
        self.stats["requests"] += 1
        if key in self.entries:
            state = self.entries.pop(key)
            self.tick += 1
            self.entries[key] = state
            if state == "READY":
                self.stats["hits"] += 1
            else:
                self.stats["negativeHits"] += 1
            return state, False
        if not allow_load:
            return "PENDING", False
        self.stats["misses"] += 1
        if len(self.entries) >= self.slots:
            self.entries.popitem(last=False)
            self.stats["evictions"] += 1
        state = loader(key)
        self.tick += 1
        self.entries[key] = state
        if state == "READY":
            self.stats["loads"] += 1
        elif state == "MISSING":
            self.stats["missingTiles"] += 1
        elif state == "DECODE_ERROR":
            self.stats["decodeFailures"] += 1
        self.stats["maxUsedSlots"] = max(self.stats["maxUsedSlots"], len(self.entries))
        return state, True


def render_frame(state: dict, cache: TileCacheModel, pack: dict, dragging: bool, loader) -> dict:
    tiles = visible_tiles(state["lon"], state["lat"], state["zoom"])
    max_loads = MAX_LOADS_DRAG if dragging else MAX_LOADS_IDLE
    loads = 0
    pending = 0
    out_of_pack = 0
    ready_visible = 0
    for t in tiles:
        if not tile_in_regions(pack["regions"], *t):
            out_of_pack += 1
            continue
        allow = loads < max_loads
        result, performed = cache.get(t, allow, loader)
        if performed:
            loads += 1
        if result == "PENDING":
            pending += 1
        elif result == "READY":
            ready_visible += 1
    return {"visible": len(tiles), "loads": loads, "pending": pending, "out_of_pack": out_of_pack, "ready_visible": ready_visible}


def fill_idle(state: dict, cache: TileCacheModel, pack: dict, loader, max_frames: int = 20) -> dict:
    frames = 0
    pending = 1
    total_loads = 0
    while pending and frames < max_frames:
        info = render_frame(state, cache, pack, False, loader)
        pending = info["pending"]
        total_loads += info["loads"]
        frames += 1
    return {"frames_to_fill": frames, "solve_loads": total_loads, "pending_after_fill": pending}


def pan(state: dict, dx: int, dy: int, zoom: int, bounds: dict) -> None:
    wx, wy = lon_to_x(state["lon"], zoom), lat_to_y(state["lat"], zoom)
    lon, lat = world_to_lonlat(wx - dx, wy - dy, zoom)
    state["lon"], state["lat"] = clamp_center(lon, lat, bounds)
    state["zoom"] = zoom


def scenario_virtual_drag(path_label: str, frame_dx: int, frame_dy: int, frames: int) -> dict:
    bounds = FULL_BOUNDS
    pack = {"regions": [{"bounds": bounds, "zoom": {"min": 8, "max": 16}}]}
    cache = TileCacheModel()
    loader = lambda _key: "READY"
    state = {**CENTER}
    initial = fill_idle(state, cache, pack, loader)
    before = cache.stats.copy()
    max_pending = 0
    pending_frames = 0
    for i in range(frames):
        dx = frame_dx + round(5 * math.sin(i / 7.0))
        dy = frame_dy + round(4 * math.sin(i / 5.0))
        pan(state, dx, dy, state["zoom"], bounds)
        info = render_frame(state, cache, pack, True, loader)
        max_pending = max(max_pending, info["pending"])
        if info["pending"]:
            pending_frames += 1
    after_drag = cache.stats.copy()
    settle = fill_idle(state, cache, pack, loader)
    final = cache.stats.copy()
    stats_since = {k: final[k] - before[k] for k in final}
    return {
        "name": path_label,
        "frames_dragged": frames,
        "frame_delta_px": [frame_dx, frame_dy],
        "initial_fill": initial,
        "drag": {
            "pending_frames": pending_frames,
            "max_pending_tiles": max_pending,
            "loads_during_drag": after_drag["loads"] - before["loads"],
            "misses_during_drag": after_drag["misses"] - before["misses"],
            "evictions_during_drag": after_drag["evictions"] - before["evictions"],
            "hits_during_drag": after_drag["hits"] - before["hits"],
        },
        "settle": settle,
        "cumulative_stats": final,
        "since_initial": stats_since,
        "final_center": {"lon": round(state["lon"], 6), "lat": round(state["lat"], 6), "zoom": state["zoom"]},
        "cache_used_at_end": len(cache.entries),
    }


def scenario_virtual_zoom_storm() -> dict:
    bounds = FULL_BOUNDS
    pack = {"regions": [{"bounds": bounds, "zoom": {"min": 8, "max": 16}}]}
    cache = TileCacheModel()
    loader = lambda _key: "READY"
    state = {**CENTER}
    fill_idle(state, cache, pack, loader)
    zooms = [13, 14, 15, 16, 15, 14, 13, 12, 11, 10, 9, 8, 9, 10, 11, 12, 13, 14, 15, 16]
    steps = []
    for z in zooms:
        state["zoom"] = z
        fill = fill_idle(state, cache, pack, loader)
        steps.append({"zoom": z, "frames_to_fill": fill["frames_to_fill"], "pending_after_fill": fill["pending_after_fill"]})
    return {
        "name": "virtual_full_pack_zoom_storm",
        "zoom_steps": steps,
        "max_frames_to_fill": max(s["frames_to_fill"] for s in steps),
        "all_pending_resolved": all(s["pending_after_fill"] == 0 for s in steps),
        "stats": cache.stats,
        "cache_used_at_end": len(cache.entries),
    }


def load_demo_pack(pack_root: Path) -> dict:
    data_root = pack_root / "maps" / "shijiazhuang"
    cfg = json.loads((data_root / "map.json").read_text(encoding="utf-8"))
    existing = set()
    tiles_root = data_root / "osm"
    for zp in tiles_root.glob("*/*/*.png"):
        try:
            z = int(zp.parts[-3])
            x = int(zp.parts[-2])
            y = int(zp.stem)
        except ValueError:
            continue
        existing.add((z, x, y))
    cfg["existing"] = existing
    return cfg


def scenario_demo_pack(pack_root: Path) -> dict:
    cfg = load_demo_pack(pack_root)
    bounds = cfg["bounds"]
    existing = cfg["existing"]
    # Exercise missing and decode-error handling using deterministic holes.
    missing_key = next((t for t in existing if t[0] == 12), None)
    decode_key = next((t for t in existing if t[0] == 12 and t != missing_key), None)

    def loader(key):
        if key == missing_key:
            return "MISSING"
        if key == decode_key:
            return "DECODE_ERROR"
        return "READY" if key in existing else "MISSING"

    cache = TileCacheModel()
    state = {**CENTER}
    initial = fill_idle(state, cache, cfg, loader)
    ops = []
    for z in (13, 14, 15, 16, 15, 12):
        state["zoom"] = z
        fill = fill_idle(state, cache, cfg, loader)
        ops.append({"action": f"zoom_{z}", **fill})
    # Small drags around the demo centre, then back to centre.
    for i in range(12):
        pan(state, 18, 8, state["zoom"], bounds)
        info = render_frame(state, cache, cfg, True, loader)
        if info["pending"]:
            fill_idle(state, cache, cfg, loader)
    for i in range(12):
        pan(state, -18, -8, state["zoom"], bounds)
        info = render_frame(state, cache, cfg, True, loader)
        if info["pending"]:
            fill_idle(state, cache, cfg, loader)
    final = fill_idle(state, cache, cfg, loader)
    return {
        "name": "demo_pack_real_81_tiles",
        "pack_tiles_on_disk": len(existing),
        "injected_missing_tile": list(missing_key) if missing_key else None,
        "injected_decode_error_tile": list(decode_key) if decode_key else None,
        "initial_fill": initial,
        "zoom_operations": ops,
        "final_settle": final,
        "stats": cache.stats,
        "cache_used_at_end": len(cache.entries),
        "final_center": {"lon": round(state["lon"], 6), "lat": round(state["lat"], 6), "zoom": state["zoom"]},
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--pack-root", type=Path, default=Path("map_pack"))
    ap.add_argument("--json-out", type=Path, default=Path("docs/cache_sim_data.json"))
    args = ap.parse_args()

    memory = {
        "psram_total_bytes": 8 * 1024 * 1024,
        "ui_canvas_rgb565_bytes": CANVAS_BYTES,
        "tile_cache_slots": CACHE_SLOTS,
        "tile_bytes_rgb565": TILE_BYTES,
        "tile_cache_bytes": CACHE_SLOTS * TILE_BYTES,
        "png_scratch_bytes": SCRATCH_BYTES,
        "fixed_psram_total_bytes": CANVAS_BYTES + CACHE_SLOTS * TILE_BYTES + SCRATCH_BYTES,
        "psram_headroom_vs_8mb_bytes": 8 * 1024 * 1024 - (CANVAS_BYTES + CACHE_SLOTS * TILE_BYTES + SCRATCH_BYTES),
        "visible_viewport_px": [480, 248],
        "max_visible_tiles_theoretical": 6,
        "cache_headroom_factor": 3.0,
    }
    result = {
        "model": "Deterministic host-side LRU/render-budget reference; not a hardware FPS measurement",
        "memory_budget": memory,
        "virtual_drag_normal": scenario_virtual_drag("virtual_full_pack_drag_normal", 14, 5, 180),
        "virtual_drag_fast": scenario_virtual_drag("virtual_full_pack_drag_fast", 28, -9, 160),
        "virtual_zoom_storm": scenario_virtual_zoom_storm(),
        "demo_pack": scenario_demo_pack(args.pack_root.resolve()),
    }
    args.json_out.parent.mkdir(parents=True, exist_ok=True)
    args.json_out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({
        "memory_budget": memory,
        "drag_normal": {"drag": result["virtual_drag_normal"]["drag"], "settle": result["virtual_drag_normal"]["settle"], "stats": result["virtual_drag_normal"]["cumulative_stats"]},
        "drag_fast": {"drag": result["virtual_drag_fast"]["drag"], "settle": result["virtual_drag_fast"]["settle"], "stats": result["virtual_drag_fast"]["cumulative_stats"]},
        "zoom_storm": {"max_frames_to_fill": result["virtual_zoom_storm"]["max_frames_to_fill"], "all_pending_resolved": result["virtual_zoom_storm"]["all_pending_resolved"], "stats": result["virtual_zoom_storm"]["stats"]},
        "demo_pack": {"initial_fill": result["demo_pack"]["initial_fill"], "stats": result["demo_pack"]["stats"], "cache_used_at_end": result["demo_pack"]["cache_used_at_end"]},
    }, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
