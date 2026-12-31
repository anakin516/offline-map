#pragma once

#include <stddef.h>
#include <stdint.h>

#include "map_math.h"

struct MapRegion {
  GeoBounds bounds;
  int zoomMin = 8;
  int zoomMax = 14;
};

struct MapPack {
  bool loaded = false;
  char lastError[72] = "";
  char format[40] = "offline-xyz-png-v1";
  char name[72] = "Shijiazhuang OSM";
  char nameShort[40] = "Shijiazhuang DEMO";
  char dataKind[32] = "demo_synthetic";
  char attribution[240] = "SYNTHETIC DEMO TILES - NOT AN OSM MAP";
  char attributionShort[96] = "SYNTHETIC DEMO - NOT OSM";
  char licenseText[120] = "Demo tiles are synthetic; production OSM data requires ODbL attribution.";
  char sourceNote[160] = "";
  char layerId[24] = "osm";
  char layerName[40] = "OSM Raster";
  char layerPath[24] = "osm";
  char pathTemplate[64] = "osm/{z}/{x}/{y}.png";

  GeoBounds bounds;
  int zoomMin = 8;
  int zoomMax = 16;
  int tileSize = 256;
  double defaultLon = 114.5149;
  double defaultLat = 38.0428;
  int defaultZoom = 12;
  bool demo = true;

  MapRegion regions[4];
  int regionCount = 0;

  void setFallback();
  bool loadFromSd();
  bool tileInPack(int z, int x, int y) const;
  bool buildTilePath(char* out, size_t outSize, int z, int x, int y) const;
};
