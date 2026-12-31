Offline Map V0.8.0 - SHIJIAZHUANG OSM MAP PACK (FORMAL)
=============================================================

Map data (c) OpenStreetMap contributors, ODbL 1.0.

Copy the "maps" folder to the TF card root, merging with existing files.
Boot firmware .bin files stay in the TF card root; do not delete them and do
not overwrite an existing firmwares.json.

Final TF layout:
  <TF>:\<firmware-1>.bin
  <TF>:\<firmware-2>.bin
  <TF>:\firmwares.json
  <TF>:\maps\shijiazhuang\map.json
  <TF>:\maps\shijiazhuang\provenance.json
  <TF>:\maps\shijiazhuang\ATTRIBUTION.txt
  <TF>:\maps\shijiazhuang\osm\{z}\{x}\{y}.png

If a synthetic DEMO pack already exists at maps\shijiazhuang, replace that
whole folder with this formal pack; do not mix DEMO and OSM tiles.

Contents: 56,740 tiles, 256x256 PNG, XYZ, Web Mercator; full region Z8-14,
city detail Z15-16. Source: OpenStreetMap France hebei-latest.osm.pbf
(Last-Modified 2026-12-25), rendered offline on 2026-12-27. No public OSM
tile server was downloaded or scraped. See maps\shijiazhuang\ATTRIBUTION.txt
and provenance.json for full source and license details.
