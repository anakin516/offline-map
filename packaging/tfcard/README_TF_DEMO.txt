Offline Map V0.8.0 - TF CARD COEXISTENCE PAYLOAD (DEMO MAP)
==================================================================

THIS MAP PACK IS A SYNTHETIC DEMO AND IS NOT AN OPENSTREETMAP MAP.

SHARED TF CARD LAYOUT
---------------------
Boot firmwares stay in the TF card ROOT as *.bin files. The offline map pack
lives in its own fixed folder: maps\shijiazhuang\ .

<TF root>\
  Offline_Map_V0.8.0_app0.bin       <- this project's app firmware
  <other-existing-firmware-1>.bin          <- keep existing root firmware(s)
  <other-existing-firmware-2>.bin          <- keep existing root firmware(s)
  firmwares.json                           <- existing manifest; merge entry, do not overwrite
  SHA256SUMS.txt / README.txt              <- optional existing card files
  maps\
    shijiazhuang\
      map.json
      osm\
        {z}\{x}\{y}.png                    <- 81 synthetic DEMO tiles here

RULES
-----
1. All bootable firmware .bin files go in the TF card ROOT, not inside maps\
   and not inside another subfolder. The multi-firmware bootloader scans root
   *.bin files only; it does not recurse into maps\ .
2. The offline map pack must use the fixed folder name maps\shijiazhuang\ :
   maps\shijiazhuang\map.json and maps\shijiazhuang\osm\{z}\{x}\{y}.png .
   Do not put osm/ directly in the root and do not rename maps or shijiazhuang.
3. Existing firmware .bin files and the existing firmwares.json stay in place.
   This payload does NOT include a replacement firmwares.json. To show a nice
   title/version in the bootloader, merge the object from
   firmwares_entry_Offline_Map_V0.8.0.json into the existing "firmwares"
   array. Without merging, the bootloader can still list this .bin by filename.
4. Copy this folder's contents into the TF root, merging with existing files.
   Do not delete other firmware .bin files or overwrite firmwares.json.
5. This map payload is DEMO only: 3x3 tiles around the default center at every
   zoom Z8-Z16 (81 tiles), watermarked "DEMO TILE - NOT AN OSM MAP".

For a formal map, generate maps\shijiazhuang\ from an offline-rendered or
licensed XYZ PNG / PNG MBTiles source with tools/build_offline_pack.py.
Do not bulk-download OpenStreetMap public tile servers.
