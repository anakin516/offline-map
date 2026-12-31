#!/usr/bin/env python3
"""Collect host test outputs, PlatformIO memory numbers and firmware hashes."""

from __future__ import annotations

import hashlib
import json
import re
from datetime import datetime, timezone
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


def load_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}


def file_info(path: Path) -> dict:
    if not path.exists():
        return {"exists": False}
    data = path.read_bytes()
    return {
        "exists": True,
        "path": str(path.relative_to(ROOT)),
        "size_bytes": len(data),
        "sha256": hashlib.sha256(data).hexdigest(),
        "md5": hashlib.md5(data).hexdigest(),
    }


def main() -> int:
    build_log = ""
    build_log_path = ROOT / "docs" / "build.log"
    if build_log_path.exists():
        raw = build_log_path.read_bytes()
        if raw.startswith((b"\xff\xfe", b"\xfe\xff")):
            build_log = raw.decode("utf-16", errors="replace")
        else:
            build_log = raw.decode("utf-8-sig", errors="replace")
    ram = re.search(r"RAM:\s+\[[^\]]*\]\s+[\d.]+%\s+\(used (\d+) bytes from (\d+) bytes\)", build_log)
    flash = re.search(r"Flash:\s+\[[^\]]*\]\s+[\d.]+%\s+\(used (\d+) bytes from (\d+) bytes\)", build_log)
    success = "[SUCCESS]" in build_log
    build = {
        "success": success,
        "static_ram_used_bytes": int(ram.group(1)) if ram else None,
        "static_ram_total_bytes": int(ram.group(2)) if ram else None,
        "flash_app_used_bytes": int(flash.group(1)) if flash else None,
        "flash_app_total_bytes": int(flash.group(2)) if flash else None,
        "firmware": file_info(ROOT / ".pio" / "build" / "esp32-s3" / "firmware.bin"),
        "bootloader": file_info(ROOT / ".pio" / "build" / "esp32-s3" / "bootloader.bin"),
        "partitions": file_info(ROOT / ".pio" / "build" / "esp32-s3" / "partitions.bin"),
    }
    result = {
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "build": build,
        "map_math": load_json(ROOT / "docs" / "map_math_test.json"),
        "demo_pack_validation": load_json(ROOT / "docs" / "demo_validation.json"),
        "cache_simulation": load_json(ROOT / "docs" / "cache_sim_data.json"),
    }
    out = ROOT / "docs" / "test_data.json"
    out.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {out}")
    print(json.dumps({"build": build, "map_math_passed": result["map_math"].get("passed"), "demo_tiles": result["demo_pack_validation"].get("tile_count")}, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
