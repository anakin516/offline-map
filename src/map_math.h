#pragma once

#include <stdint.h>

struct GeoBounds {
  double west = 113.3;
  double south = 37.4;
  double east = 115.5;
  double north = 38.9;
  bool containsLonLat(double lon, double lat) const;
};

struct TileId {
  int z = 0;
  int x = 0;
  int y = 0;
};

namespace mapmath {

// V0.8: unified rotation-aware view transform (world pixel <-> screen).
// Rotation is applied AFTER the center/zoom translation:
//   dx = wx - cwx; dy = wy - cwy;
//   sx = anchorX + dx*cos(r) - dy*sin(r);
//   sy = anchorY + dx*sin(r) + dy*cos(r);
// rotDeg = 0 is North Up. Course Up uses rotDeg = -courseHeadingDeg (a world
// vector pointing along the GPS course maps to screen "up").
struct ViewTransform {
  double centerLon = 0.0;
  double centerLat = 0.0;
  int zoom = 0;
  double rotDeg = 0.0;
  double anchorX = 0.0;
  double anchorY = 0.0;
  double cwx = 0.0;   // world pixel of the center
  double cwy = 0.0;
  double cosR = 1.0;
  double sinR = 0.0;
  bool valid = false;
};



bool viewMake(ViewTransform& v, double centerLon, double centerLat, int zoom, double rotDeg, double anchorX,
              double anchorY);
bool viewWorldToScreen(const ViewTransform& v, double wx, double wy, double& sx, double& sy);
bool viewScreenToWorld(const ViewTransform& v, double sx, double sy, double& wx, double& wy);
bool viewLonLatToScreen(const ViewTransform& v, double lon, double lat, double& sx, double& sy);
bool viewScreenToLonLat(const ViewTransform& v, double sx, double sy, double& lon, double& lat);
// World-pixel AABB covering a screen rectangle (inverse-transformed corners).
bool viewScreenRectToWorldAabb(const ViewTransform& v, double x0, double y0, double x1, double y1, double& minWx,
                               double& minWy, double& maxWx, double& maxWy);
// Screen drag delta (dx,dy) -> world center delta to subtract so the map
// content follows the finger under rotation r: D = R(-r) * (dx,dy).
void viewPanWorldDelta(double rotDeg, double dxScreen, double dyScreen, double& dxWorld, double& dyWorld);

double clampLatitude(double lat);
double clampLongitude(double lon);
double worldSize(int zoom);
double lonToWorldX(double lon, int zoom);
double latToWorldY(double lat, int zoom);
bool lonLatToWorldPixel(double lon, double lat, int zoom, double& wx, double& wy);
bool worldPixelToLonLat(double wx, double wy, int zoom, double& lon, double& lat);

void tileRangeForBounds(const GeoBounds& bounds, int zoom,
                        int& minX, int& maxX, int& minY, int& maxY);
void visibleTileRange(double centerLon, double centerLat, int zoom,
                      int viewX, int viewY, int viewW, int viewH,
                      int anchorX, int anchorY,
                      int& minX, int& maxX, int& minY, int& maxY);

bool screenToLonLat(int sx, int sy, double centerLon, double centerLat, int zoom,
                    int anchorX, int anchorY, double& lon, double& lat);
bool lonLatToScreen(double lon, double lat, double centerLon, double centerLat, int zoom,
                    int anchorX, int anchorY, double& sx, double& sy);

bool tileInRange(int z, int x, int y, int minX, int maxX, int minY, int maxY);

}  // namespace mapmath
