#include "view_store.h"

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>

#include "app_log.h"
#include "map_config.h"

namespace viewstore {

bool load(double& lon, double& lat, int& zoom) {
  Preferences prefs;
  if (!prefs.begin(mapcfg::kNvsNamespace, true)) return false;
  const bool valid = prefs.getBool("valid", false);
  const double sLon = prefs.getDouble("lon", 0.0);
  const double sLat = prefs.getDouble("lat", 0.0);
  const int sZoom = prefs.getInt("zoom", 0);
  prefs.end();
  if (!valid || !isfinite(sLon) || !isfinite(sLat) || sLon < -180.0 || sLon > 180.0 ||
      sLat < -85.0 || sLat > 85.0 || sZoom < 1 || sZoom > 18) {
    return false;
  }
  lon = sLon;
  lat = sLat;
  zoom = sZoom;
  return true;
}

bool save(double lon, double lat, int zoom) {
  Preferences prefs;
  if (!prefs.begin(mapcfg::kNvsNamespace, false)) return false;
  const bool ok0 = prefs.putDouble("lon", lon) > 0;
  const bool ok1 = prefs.putDouble("lat", lat) > 0;
  const bool ok2 = prefs.putInt("zoom", zoom) > 0;
  const bool ok3 = prefs.putBool("valid", true) > 0;
  prefs.end();
  const bool ok = ok0 && ok1 && ok2 && ok3;
  APPLOG("[NVS] save view lon=%.6f lat=%.6f zoom=%d ok=%d\n", lon, lat, zoom, ok ? 1 : 0);
  return ok;
}

}  // namespace viewstore
