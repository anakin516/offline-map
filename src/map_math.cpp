#include "map_math.h"

#include <math.h>
#include <stdint.h>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMaxMercatorLat = 85.05112878;

double clampDouble(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

}  // namespace

bool GeoBounds::containsLonLat(double lon, double lat) const {
  return lon >= west && lon <= east && lat >= south && lat <= north;
}

namespace mapmath {

double clampLatitude(double lat) {
  return clampDouble(lat, -kMaxMercatorLat, kMaxMercatorLat);
}

double clampLongitude(double lon) {
  return clampDouble(lon, -180.0, 180.0);
}

double worldSize(int zoom) {
  if (zoom < 0) zoom = 0;
  if (zoom > 22) zoom = 22;
  return 256.0 * static_cast<double>(1ULL << zoom);
}

double lonToWorldX(double lon, int zoom) {
  lon = clampLongitude(lon);
  return (lon + 180.0) / 360.0 * worldSize(zoom);
}

double latToWorldY(double lat, int zoom) {
  lat = clampLatitude(lat);
  double rad = lat * kPi / 180.0;
  double merc = log(tan(rad) + 1.0 / cos(rad));
  return (1.0 - merc / kPi) * 0.5 * worldSize(zoom);
}

bool lonLatToWorldPixel(double lon, double lat, int zoom, double& wx, double& wy) {
  if (zoom < 0 || zoom > 22 || !isfinite(lon) || !isfinite(lat)) return false;
  wx = lonToWorldX(lon, zoom);
  wy = latToWorldY(lat, zoom);
  return isfinite(wx) && isfinite(wy);
}

bool worldPixelToLonLat(double wx, double wy, int zoom, double& lon, double& lat) {
  if (zoom < 0 || zoom > 22 || !isfinite(wx) || !isfinite(wy)) return false;
  const double ws = worldSize(zoom);
  lon = wx / ws * 360.0 - 180.0;
  const double n = kPi - (2.0 * kPi * wy) / ws;
  lat = atan(sinh(n)) * 180.0 / kPi;
  lon = clampLongitude(lon);
  lat = clampLatitude(lat);
  return isfinite(lon) && isfinite(lat);
}

void tileRangeForBounds(const GeoBounds& bounds, int zoom,
                        int& minX, int& maxX, int& minY, int& maxY) {
  const double x0 = lonToWorldX(bounds.west, zoom) / 256.0;
  const double x1 = lonToWorldX(bounds.east, zoom) / 256.0;
  const double y0 = latToWorldY(bounds.north, zoom) / 256.0;
  const double y1 = latToWorldY(bounds.south, zoom) / 256.0;
  const int maxTile = (1 << zoom) - 1;
  minX = static_cast<int>(floor(x0));
  maxX = static_cast<int>(ceil(x1)) - 1;
  minY = static_cast<int>(floor(y0));
  maxY = static_cast<int>(ceil(y1)) - 1;
  if (maxX < minX) maxX = minX;
  if (maxY < minY) maxY = minY;
  if (minX < 0) minX = 0;
  if (minY < 0) minY = 0;
  if (maxX > maxTile) maxX = maxTile;
  if (maxY > maxTile) maxY = maxTile;
}

void visibleTileRange(double centerLon, double centerLat, int zoom,
                      int viewX, int viewY, int viewW, int viewH,
                      int anchorX, int anchorY,
                      int& minX, int& maxX, int& minY, int& maxY) {
  double cwx = 0.0, cwy = 0.0;
  lonLatToWorldPixel(centerLon, centerLat, zoom, cwx, cwy);
  const double left = cwx + (viewX - anchorX);
  const double right = cwx + (viewX + viewW - anchorX);
  const double top = cwy + (viewY - anchorY);
  const double bottom = cwy + (viewY + viewH - anchorY);
  const double eps = 1e-6;
  const int maxTile = (1 << zoom) - 1;
  minX = static_cast<int>(floor(left / 256.0));
  maxX = static_cast<int>(floor((right - eps) / 256.0));
  minY = static_cast<int>(floor(top / 256.0));
  maxY = static_cast<int>(floor((bottom - eps) / 256.0));
  if (minX < 0) minX = 0;
  if (minY < 0) minY = 0;
  if (maxX > maxTile) maxX = maxTile;
  if (maxY > maxTile) maxY = maxTile;
}

bool screenToLonLat(int sx, int sy, double centerLon, double centerLat, int zoom,
                    int anchorX, int anchorY, double& lon, double& lat) {
  double cwx = 0.0, cwy = 0.0;
  if (!lonLatToWorldPixel(centerLon, centerLat, zoom, cwx, cwy)) return false;
  const double wx = cwx + static_cast<double>(sx - anchorX);
  const double wy = cwy + static_cast<double>(sy - anchorY);
  return worldPixelToLonLat(wx, wy, zoom, lon, lat);
}

bool lonLatToScreen(double lon, double lat, double centerLon, double centerLat, int zoom,
                    int anchorX, int anchorY, double& sx, double& sy) {
  double cwx = 0.0, cwy = 0.0, wx = 0.0, wy = 0.0;
  if (!lonLatToWorldPixel(centerLon, centerLat, zoom, cwx, cwy)) return false;
  if (!lonLatToWorldPixel(lon, lat, zoom, wx, wy)) return false;
  sx = static_cast<double>(anchorX) + (wx - cwx);
  sy = static_cast<double>(anchorY) + (wy - cwy);
  return true;
}

// ---- V0.8 rotation-aware view transform ----
bool viewMake(ViewTransform& v, double centerLon, double centerLat, int zoom, double rotDeg, double anchorX,
              double anchorY) {
  v = ViewTransform{};
  v.centerLon = centerLon;
  v.centerLat = centerLat;
  v.zoom = zoom;
  v.rotDeg = rotDeg;
  v.anchorX = anchorX;
  v.anchorY = anchorY;
  if (!lonLatToWorldPixel(centerLon, centerLat, zoom, v.cwx, v.cwy)) return false;
  const double rad = rotDeg * kPi / 180.0;
  v.cosR = cos(rad);
  v.sinR = sin(rad);
  v.valid = isfinite(v.cosR) && isfinite(v.sinR);
  return v.valid;
}

bool viewWorldToScreen(const ViewTransform& v, double wx, double wy, double& sx, double& sy) {
  if (!v.valid || !isfinite(wx) || !isfinite(wy)) return false;
  const double dx = wx - v.cwx;
  const double dy = wy - v.cwy;
  sx = v.anchorX + dx * v.cosR - dy * v.sinR;
  sy = v.anchorY + dx * v.sinR + dy * v.cosR;
  return isfinite(sx) && isfinite(sy);
}

bool viewScreenToWorld(const ViewTransform& v, double sx, double sy, double& wx, double& wy) {
  if (!v.valid || !isfinite(sx) || !isfinite(sy)) return false;
  const double dx = sx - v.anchorX;
  const double dy = sy - v.anchorY;
  wx = v.cwx + dx * v.cosR + dy * v.sinR;
  wy = v.cwy - dx * v.sinR + dy * v.cosR;
  return isfinite(wx) && isfinite(wy);
}

bool viewLonLatToScreen(const ViewTransform& v, double lon, double lat, double& sx, double& sy) {
  double wx = 0.0, wy = 0.0;
  if (!lonLatToWorldPixel(lon, lat, v.zoom, wx, wy)) return false;
  return viewWorldToScreen(v, wx, wy, sx, sy);
}

bool viewScreenToLonLat(const ViewTransform& v, double sx, double sy, double& lon, double& lat) {
  double wx = 0.0, wy = 0.0;
  if (!viewScreenToWorld(v, sx, sy, wx, wy)) return false;
  return worldPixelToLonLat(wx, wy, v.zoom, lon, lat);
}

bool viewScreenRectToWorldAabb(const ViewTransform& v, double x0, double y0, double x1, double y1, double& minWx,
                               double& minWy, double& maxWx, double& maxWy) {
  if (!v.valid) return false;
  double wx = 0.0, wy = 0.0;
  minWx = minWy = 1e300;
  maxWx = maxWy = -1e300;
  const double xs[4] = {x0, x1, x0, x1};
  const double ys[4] = {y0, y0, y1, y1};
  for (int i = 0; i < 4; ++i) {
    if (!viewScreenToWorld(v, xs[i], ys[i], wx, wy)) return false;
    if (wx < minWx) minWx = wx;
    if (wx > maxWx) maxWx = wx;
    if (wy < minWy) minWy = wy;
    if (wy > maxWy) maxWy = wy;
  }
  return isfinite(minWx) && isfinite(maxWx) && isfinite(minWy) && isfinite(maxWy);
}

void viewPanWorldDelta(double rotDeg, double dxScreen, double dyScreen, double& dxWorld, double& dyWorld) {
  const double rad = rotDeg * kPi / 180.0;
  const double c = cos(rad);
  const double s = sin(rad);
  dxWorld = dxScreen * c + dyScreen * s;
  dyWorld = -dxScreen * s + dyScreen * c;
}

bool tileInRange(int z, int x, int y, int minX, int maxX, int minY, int maxY) {
  if (z < 0) return false;
  const int maxTile = (1 << z) - 1;
  return x >= 0 && y >= 0 && x <= maxTile && y <= maxTile &&
         x >= minX && x <= maxX && y >= minY && y <= maxY;
}

}  // namespace mapmath
