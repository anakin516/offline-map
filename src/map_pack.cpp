#include "map_pack.h"

#include <ArduinoJson.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app_log.h"
#include "map_config.h"
#include "tf_storage.h"

namespace {

void copyStr(char* dst, size_t dstSize, const char* src) {
  if (!dst || dstSize == 0) return;
  if (!src) {
    dst[0] = '\0';
    return;
  }
  strlcpy(dst, src, dstSize);
}

bool readString(JsonVariantConst v, char* dst, size_t dstSize) {
  if (v.isNull()) return false;
  const char* s = v.as<const char*>();
  if (!s) return false;
  copyStr(dst, dstSize, s);
  return dst[0] != '\0';
}

bool readBounds(JsonVariantConst v, GeoBounds& out) {
  if (v.isNull()) return false;
  JsonObjectConst b = v.as<JsonObjectConst>();
  if (b.isNull()) return false;
  if (!b["west"].is<double>() || !b["south"].is<double>() ||
      !b["east"].is<double>() || !b["north"].is<double>()) {
    return false;
  }
  out.west = b["west"].as<double>();
  out.south = b["south"].as<double>();
  out.east = b["east"].as<double>();
  out.north = b["north"].as<double>();
  return isfinite(out.west) && isfinite(out.south) && isfinite(out.east) && isfinite(out.north) &&
         out.west < out.east && out.south < out.north &&
         out.west >= -180.0 && out.east <= 180.0 && out.south >= -85.0 && out.north <= 85.0;
}

bool readZoomRange(JsonVariantConst v, int& zmin, int& zmax) {
  if (v.isNull()) return false;
  JsonObjectConst z = v.as<JsonObjectConst>();
  if (z.isNull() || !z["min"].is<int>() || !z["max"].is<int>()) return false;
  zmin = z["min"].as<int>();
  zmax = z["max"].as<int>();
  return zmin >= 1 && zmax <= 18 && zmin <= zmax;
}

}  // namespace

void MapPack::setFallback() {
  *this = MapPack{};
  loaded = false;
  copyStr(lastError, sizeof(lastError), "未加载地图包");
  copyStr(format, sizeof(format), "offline-xyz-png-v1");
  copyStr(name, sizeof(name), "Shijiazhuang OSM");
  copyStr(nameShort, sizeof(nameShort), "Shijiazhuang DEMO");
  copyStr(dataKind, sizeof(dataKind), "demo_synthetic");
  copyStr(attribution, sizeof(attribution),
          "SYNTHETIC DEMO TILES - NOT AN OSM MAP. Production OSM data: (c) OpenStreetMap contributors, ODbL 1.0.");
  copyStr(attributionShort, sizeof(attributionShort), "SYNTHETIC DEMO - NOT OSM");
  copyStr(licenseText, sizeof(licenseText), "Demo tiles are synthetic; production OSM data requires ODbL attribution.");
  sourceNote[0] = '\0';
  copyStr(layerId, sizeof(layerId), "osm");
  copyStr(layerName, sizeof(layerName), "OSM Raster");
  copyStr(layerPath, sizeof(layerPath), "osm");
  copyStr(pathTemplate, sizeof(pathTemplate), "osm/{z}/{x}/{y}.png");
  bounds = GeoBounds{113.3, 37.4, 115.5, 38.9};
  zoomMin = 8;
  zoomMax = 16;
  tileSize = 256;
  defaultLon = 114.5149;
  defaultLat = 38.0428;
  defaultZoom = 12;
  demo = true;
  regionCount = 2;
  regions[0] = MapRegion{GeoBounds{113.3, 37.4, 115.5, 38.9}, 8, 14};
  regions[1] = MapRegion{GeoBounds{113.7, 37.7, 114.9, 38.4}, 15, 16};
}

bool MapPack::loadFromSd() {
  setFallback();
  static char jsonBuf[8193];
  size_t jsonLen = 0;
  if (!tf::mounted()) {
    copyStr(lastError, sizeof(lastError), "TF 卡未挂载");
    return false;
  }
  if (!tf::readTextFile(mapcfg::kPackJsonPosix, jsonBuf, sizeof(jsonBuf), &jsonLen)) {
    copyStr(lastError, sizeof(lastError), "map.json 缺失或过大");
    APPLOG("[PACK] cannot read %s\n", mapcfg::kPackJsonPosix);
    return false;
  }
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, jsonBuf, jsonLen);
  if (err) {
    snprintf(lastError, sizeof(lastError), "JSON 解析失败");
    APPLOG("[PACK] JSON parse error: %s\n", err.c_str());
    return false;
  }
  JsonObjectConst root = doc.as<JsonObjectConst>();
  if (root.isNull()) {
    copyStr(lastError, sizeof(lastError), "JSON 根节点不是对象");
    return false;
  }

  char tmp[48] = "";
  if (readString(root["format"], tmp, sizeof(tmp))) {
    if (strcmp(tmp, "offline-xyz-png-v1") != 0) {
      copyStr(lastError, sizeof(lastError), "不支持的包格式");
      APPLOG("[PACK] unsupported format: %s\n", tmp);
      return false;
    }
    copyStr(format, sizeof(format), tmp);
  } else {
    copyStr(lastError, sizeof(lastError), "缺少 format 字段");
    return false;
  }

  if (!readString(root["name"], name, sizeof(name))) copyStr(name, sizeof(name), "Shijiazhuang OSM");
  if (!readString(root["name_short"], nameShort, sizeof(nameShort))) copyStr(nameShort, sizeof(nameShort), name);
  readString(root["data_kind"], dataKind, sizeof(dataKind));
  demo = root["demo"] | (strcmp(dataKind, "demo_synthetic") == 0);

  GeoBounds parsedBounds;
  if (!readBounds(root["bounds"], parsedBounds)) {
    copyStr(lastError, sizeof(lastError), "bounds 范围无效");
    return false;
  }
  bounds = parsedBounds;

  int zmin = 8, zmax = 16;
  if (!readZoomRange(root["zoom"], zmin, zmax)) {
    copyStr(lastError, sizeof(lastError), "zoom 范围无效");
    return false;
  }
  zoomMin = zmin;
  zoomMax = zmax;

  tileSize = root["tile_size"] | 256;
  if (tileSize != 256) {
    copyStr(lastError, sizeof(lastError), "仅支持 256 像素瓦片");
    return false;
  }
  if (!readString(root["path_template"], pathTemplate, sizeof(pathTemplate))) {
    copyStr(pathTemplate, sizeof(pathTemplate), "osm/{z}/{x}/{y}.png");
  }
  if (!readString(root["attribution"], attribution, sizeof(attribution))) {
    copyStr(attribution, sizeof(attribution), "((c)) OpenStreetMap contributors, ODbL 1.0");
  }
  if (!readString(root["attribution_short"], attributionShort, sizeof(attributionShort))) {
    copyStr(attributionShort, sizeof(attributionShort), attribution);
  }
  readString(root["license"], licenseText, sizeof(licenseText));
  readString(root["source_note"], sourceNote, sizeof(sourceNote));

  JsonObjectConst dv = root["default_view"].as<JsonObjectConst>();
  defaultLon = (dv["lon"] | ((bounds.west + bounds.east) * 0.5));
  defaultLat = (dv["lat"] | ((bounds.south + bounds.north) * 0.5));
  defaultZoom = (dv["zoom"] | zmin);
  if (!bounds.containsLonLat(defaultLon, defaultLat)) {
    defaultLon = (bounds.west + bounds.east) * 0.5;
    defaultLat = (bounds.south + bounds.north) * 0.5;
  }
  if (defaultZoom < zoomMin) defaultZoom = zoomMin;
  if (defaultZoom > zoomMax) defaultZoom = zoomMax;

  JsonArrayConst layers = root["layers"].as<JsonArrayConst>();
  if (layers.isNull() || layers.size() == 0) {
    copyStr(lastError, sizeof(lastError), "缺少 layers 图层");
    return false;
  }
  for (JsonObjectConst layer : layers) {
    const bool active = layer["active"] | true;
    if (!active) continue;
    readString(layer["id"], layerId, sizeof(layerId));
    readString(layer["name"], layerName, sizeof(layerName));
    if (!readString(layer["path"], layerPath, sizeof(layerPath))) {
      copyStr(layerPath, sizeof(layerPath), "osm");
    }
    break;
  }
  if (layerPath[0] == '\0') copyStr(layerPath, sizeof(layerPath), "osm");

  regionCount = 0;
  JsonArrayConst regionsJson = root["regions"].as<JsonArrayConst>();
  if (!regionsJson.isNull()) {
    for (JsonObjectConst r : regionsJson) {
      if (regionCount >= 4) break;
      GeoBounds rb;
      int rzMin = zoomMin, rzMax = zoomMax;
      if (!readBounds(r["bounds"], rb)) continue;
      readZoomRange(r["zoom"], rzMin, rzMax);
      rzMin = rzMin < zoomMin ? zoomMin : (rzMin > zoomMax ? zoomMax : rzMin);
      rzMax = rzMax < zoomMin ? zoomMin : (rzMax > zoomMax ? zoomMax : rzMax);
      if (rzMin > rzMax) continue;
      regions[regionCount++] = MapRegion{rb, rzMin, rzMax};
    }
  }
  if (regionCount == 0) {
    regions[0] = MapRegion{bounds, zoomMin, zoomMax};
    regionCount = 1;
  }

  // If layer path differs from the standard osm directory, keep path_template coherent.
  if (strcmp(layerPath, "osm") != 0 && strstr(pathTemplate, "{z}") == nullptr) {
    snprintf(pathTemplate, sizeof(pathTemplate), "%s/{z}/{x}/{y}.png", layerPath);
  }

  loaded = true;
  lastError[0] = '\0';
  APPLOG("[PACK] loaded name=\"%s\" kind=%s bounds=%.4f,%.4f..%.4f,%.4f zoom=%d-%d regions=%d layer=%s demo=%d\n",
         name, dataKind, bounds.west, bounds.south, bounds.east, bounds.north,
         zoomMin, zoomMax, regionCount, layerPath, demo ? 1 : 0);
  return true;
}

bool MapPack::tileInPack(int z, int x, int y) const {
  if (!loaded || z < zoomMin || z > zoomMax) return false;
  for (int i = 0; i < regionCount; ++i) {
    const MapRegion& r = regions[i];
    if (z < r.zoomMin || z > r.zoomMax) continue;
    int minX, maxX, minY, maxY;
    mapmath::tileRangeForBounds(r.bounds, z, minX, maxX, minY, maxY);
    if (mapmath::tileInRange(z, x, y, minX, maxX, minY, maxY)) return true;
  }
  return false;
}

bool MapPack::buildTilePath(char* out, size_t outSize, int z, int x, int y) const {
  if (!out || outSize == 0) return false;
  const int n = snprintf(out, outSize, "%s/%s/%d/%d/%d.png",
                         mapcfg::kPackRootPosix, layerPath, z, x, y);
  return n > 0 && static_cast<size_t>(n) < outSize;
}
