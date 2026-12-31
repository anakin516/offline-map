Offline Map V0.8.0 - SHIJIAZHUANG OSM OFFLINE MAP (FORMAL)
================================================================

Map data (c) OpenStreetMap contributors, ODbL 1.0.
This is a real offline-rendered OSM map pack, NOT the synthetic DEMO pack.

SHARED TF CARD LAYOUT
---------------------
Boot firmwares stay in the TF card ROOT as *.bin files. This map pack lives in
the fixed folder maps\shijiazhuang\ .

<TF root>\
  Offline_Map_V0.8.0_app0.bin       <- this project's app firmware
  <other-existing-firmware-1>.bin          <- keep existing root firmware(s)
  firmwares.json                           <- existing manifest; merge entry only
  maps\
    shijiazhuang\
      map.json
      provenance.json
      ATTRIBUTION.txt
      osm\
        {z}\{x}\{y}.png                    <- 56,740 real OSM-rendered PNG tiles

RULES
-----
1. Firmware .bin files go in the TF card ROOT. The bootloader scans root *.bin
   only and never recurses into maps\ .
2. The map pack must remain at maps\shijiazhuang\ exactly as written here.
3. Existing firmware .bin files and firmwares.json stay untouched. This payload
   does not include a replacement firmwares.json. To show title/version in the
   bootloader, merge firmwares_entry_Offline_Map_V0.8.0.json into the
   existing "firmwares" array; without merging the bootloader still sees the BIN.
4. If a DEMO pack was previously copied to maps\shijiazhuang\, replace that
   whole folder with this formal pack; do not mix DEMO and OSM tiles.

CONTENT & LICENSE
-----------------
- 56,740 tiles, 256x256 RGB PNG, standard XYZ, Web Mercator.
- Full region: lon 113.3-115.5, lat 37.4-38.9 at Z8-Z14.
- City detail: lon 113.7-114.9, lat 37.7-38.4 at Z15-Z16.
- Source: OpenStreetMap France extract asia/china/hebei-latest.osm.pbf
  (Last-Modified 2026-12-25), rendered locally on 2026-12-27.
- No OpenStreetMap public tile server was downloaded or scraped.
- Attribution: (c) OpenStreetMap contributors, ODbL 1.0.
  https://www.openstreetmap.org/copyright
  See maps\shijiazhuang\ATTRIBUTION.txt and provenance.json for full details.
