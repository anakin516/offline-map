#!/usr/bin/env python3
"""Copy firmware artifacts and build release ZIPs for Offline Map V0.8.0."""

from __future__ import annotations

import hashlib
import json
import shutil
import zipfile
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
RELEASE = ROOT / "release"
FIRMWARE = RELEASE / "firmware"
BUILD = ROOT / ".pio" / "build" / "esp32-s3"
VERSION = "V0.8.0"
PROJECT_ZIP = RELEASE / f"Offline_Map_{VERSION}_Project.zip"
DEMO_ZIP = RELEASE / f"Offline_Map_{VERSION}_MapPack_DEMO.zip"
PAYLOAD = RELEASE / f"tfcard_payload_Offline_Map_{VERSION}"
COEXIST_ZIP = RELEASE / f"Offline_Map_{VERSION}_TF_Coexist_DEMO.zip"
FORMAL_SOURCE = ROOT / "formal_map_pack"
FORMAL_PAYLOAD = RELEASE / f"tfcard_payload_Offline_Map_{VERSION}_OSM"
FORMAL_COEXIST_ZIP = RELEASE / f"Offline_Map_{VERSION}_TF_OSM_Shijiazhuang.zip"
FORMAL_MAP_ZIP = RELEASE / f"Offline_Map_{VERSION}_MapPack_OSM_Shijiazhuang.zip"
APP_NAME = f"Offline_Map_{VERSION}_app0.bin"


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def add_zip_tree(zf: zipfile.ZipFile, base: Path, prefix: str, skip=None) -> None:
    for p in sorted(base.rglob("*")):
        if not p.is_file():
            continue
        rel = p.relative_to(base)
        if skip and skip(rel.as_posix()):
            continue
        zf.write(p, f"{prefix}/{rel.as_posix()}" if prefix else rel.as_posix())


def main() -> int:
    FIRMWARE.mkdir(parents=True, exist_ok=True)
    app_bin = BUILD / "firmware.bin"
    boot_bin = BUILD / "bootloader.bin"
    part_bin = BUILD / "partitions.bin"
    for src in (app_bin, boot_bin, part_bin):
        if not src.exists():
            raise SystemExit(f"missing build artifact: {src}")
    shutil.copy2(app_bin, FIRMWARE / APP_NAME)
    shutil.copy2(boot_bin, FIRMWARE / "bootloader.bin")
    shutil.copy2(part_bin, FIRMWARE / "partitions.bin")
    fw_lines = []
    for p in sorted(FIRMWARE.iterdir()):
        if p.is_file() and p.name != "SHA256SUMS.txt":
            fw_lines.append(f"{sha256(p)}  {p.name}")
    (FIRMWARE / "SHA256SUMS.txt").write_text("\n".join(fw_lines) + "\n", encoding="utf-8")

    # Build a merge-friendly TF payload: root app BIN + maps/shijiazhuang + docs.
    PAYLOAD.mkdir(parents=True, exist_ok=True)
    payload_maps = PAYLOAD / "maps"
    if payload_maps.exists():
        try:
            payload_maps.resolve().relative_to(RELEASE.resolve())
        except ValueError as exc:
            raise SystemExit(f"refusing to clean payload outside release: {payload_maps}") from exc
        shutil.rmtree(payload_maps)
    shutil.copytree(ROOT / "map_pack" / "maps", payload_maps)
    shutil.copy2(ROOT / "packaging" / "tfcard" / "README_TF_DEMO.txt", PAYLOAD / "README_TF_DEMO.txt")
    shutil.copy2(FIRMWARE / APP_NAME, PAYLOAD / APP_NAME)
    entry = {
        "size": (FIRMWARE / APP_NAME).stat().st_size,
        "version": VERSION,
        "type": "app",
        "title": "Offline Map",
        "file": APP_NAME,
        "sha256": sha256(FIRMWARE / APP_NAME),
        "install_hint": "Business firmware. Bootloader writes app0 (0x10000) only; keep app1 bootloader and NVS untouched.",
    }
    entry_name = f"firmwares_entry_Offline_Map_{VERSION}.json"
    (PAYLOAD / entry_name).write_text(json.dumps(entry, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    payload_files = [p for p in payload_maps.rglob("*") if p.is_file()]
    map_json_sha = sha256(payload_maps / "shijiazhuang" / "map.json")
    (PAYLOAD / "PACK_MANIFEST.txt").write_text(
        "PAYLOAD: root app BIN + maps/shijiazhuang (SYNTHETIC DEMO, NOT OSM)\n"
        f"MAP_FILES: {len(payload_files)} (1 map.json + 81 PNG 256x256, Z8-Z16, 3x3 around center per zoom)\n"
        f"MAP_TOTAL_BYTES: {sum(p.stat().st_size for p in payload_files)}\n"
        f"MAP_JSON_SHA256: {map_json_sha}\n"
        f"APP_BIN_SHA256: {entry['sha256']}\n",
        encoding="utf-8",
    )

    with zipfile.ZipFile(DEMO_ZIP, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as zf:
        zf.write(ROOT / "map_pack" / "README_DEMO.txt", "README_DEMO.txt")
        add_zip_tree(zf, ROOT / "map_pack" / "maps", "maps")

    with zipfile.ZipFile(COEXIST_ZIP, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as zf:
        add_zip_tree(zf, PAYLOAD, "")

    has_formal = (FORMAL_SOURCE / "maps" / "shijiazhuang" / "map.json").exists()
    if has_formal:
        FORMAL_PAYLOAD.mkdir(parents=True, exist_ok=True)
        formal_maps = FORMAL_PAYLOAD / "maps"
        if formal_maps.exists():
            try:
                formal_maps.resolve().relative_to(RELEASE.resolve())
            except ValueError as exc:
                raise SystemExit(f"refusing to clean formal payload outside release: {formal_maps}") from exc
            shutil.rmtree(formal_maps)
        shutil.copytree(FORMAL_SOURCE / "maps", formal_maps)
        shutil.copy2(ROOT / "packaging" / "tfcard" / "README_TF_OSM.txt", FORMAL_PAYLOAD / "README_TF_OSM.txt")
        shutil.copy2(FIRMWARE / APP_NAME, FORMAL_PAYLOAD / APP_NAME)
        shutil.copy2(PAYLOAD / entry_name, FORMAL_PAYLOAD / entry_name)
        formal_files = [p for p in formal_maps.rglob("*") if p.is_file()]
        formal_map_dir = formal_maps / "shijiazhuang"
        (FORMAL_PAYLOAD / "PACK_MANIFEST.txt").write_text(
            "PAYLOAD: root app BIN + maps/shijiazhuang (FORMAL OSM, ODbL 1.0)\n"
            f"MAP_FILES: {len(formal_files)} (1 map.json + 1 provenance.json + 1 ATTRIBUTION.txt + 56,740 PNG tiles)\n"
            f"MAP_TOTAL_BYTES: {sum(p.stat().st_size for p in formal_files)}\n"
            f"MAP_JSON_SHA256: {sha256(formal_map_dir / 'map.json')}\n"
            f"APP_BIN_SHA256: {entry['sha256']}\n",
            encoding="utf-8",
        )
        with zipfile.ZipFile(FORMAL_COEXIST_ZIP, "w", zipfile.ZIP_STORED) as zf:
            add_zip_tree(zf, FORMAL_PAYLOAD, "")
        with zipfile.ZipFile(FORMAL_MAP_ZIP, "w", zipfile.ZIP_STORED) as zf:
            zf.write(ROOT / "packaging" / "tfcard" / "README_MAP_OSM.txt", "README_OSM_MAP.txt")
            add_zip_tree(zf, FORMAL_SOURCE / "maps", "maps")

    def skip_project(rel: str) -> bool:
        if rel.startswith(".pio/") or rel.startswith(".git/") or rel.startswith("__pycache__/"):
            return True
        if "/__pycache__/" in f"/{rel}":
            return True
        if rel.startswith("formal_map_pack/") or rel.startswith("factory_input/"):
            return True
        if rel.startswith("release/tfcard_payload_"):
            return True
        if rel == "release/SHA256SUMS.txt":
            return True
        if rel.startswith("release/") and rel.endswith(".zip"):
            return True
        return False

    with zipfile.ZipFile(PROJECT_ZIP, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as zf:
        add_zip_tree(zf, ROOT, f"Offline_Map_{VERSION}", skip=skip_project)

    top_lines = []
    for p in sorted(FIRMWARE.iterdir()):
        if p.is_file():
            top_lines.append(f"{sha256(p)}  firmware/{p.name}")
    for p in (DEMO_ZIP, COEXIST_ZIP, FORMAL_COEXIST_ZIP, FORMAL_MAP_ZIP, PROJECT_ZIP):
        if p.exists():
            top_lines.append(f"{sha256(p)}  {p.name}")
    (RELEASE / "SHA256SUMS.txt").write_text("\n".join(top_lines) + "\n", encoding="utf-8")

    print(f"firmware app: {(FIRMWARE / APP_NAME).stat().st_size} bytes")
    print(f"project zip : {PROJECT_ZIP} ({PROJECT_ZIP.stat().st_size} bytes)")
    print(f"demo pack   : {DEMO_ZIP} ({DEMO_ZIP.stat().st_size} bytes)")
    print(f"coexist zip : {COEXIST_ZIP} ({COEXIST_ZIP.stat().st_size} bytes)")
    print(f"tf payload  : {PAYLOAD}")
    if has_formal:
        print(f"formal coexist zip : {FORMAL_COEXIST_ZIP} ({FORMAL_COEXIST_ZIP.stat().st_size} bytes)")
        print(f"formal map zip     : {FORMAL_MAP_ZIP} ({FORMAL_MAP_ZIP.stat().st_size} bytes)")
        print(f"formal tf payload : {FORMAL_PAYLOAD}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
