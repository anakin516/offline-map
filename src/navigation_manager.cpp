#include "navigation_manager.h"

#include <Arduino.h>
#include <Preferences.h>

#include "app_log.h"
#include "map_config.h"

namespace navstore {

uint32_t loadTargetId() {
  Preferences prefs;
  if (!prefs.begin(mapcfg::kNvsNamespace, true)) return 0;
  const uint32_t v = prefs.getUInt("nav_tgt", 0);
  prefs.end();
  return v;
}

void saveTargetId(uint32_t id) {
  Preferences prefs;
  if (!prefs.begin(mapcfg::kNvsNamespace, false)) return;
  prefs.putUInt("nav_tgt", id);
  prefs.end();
}

uint8_t loadRadiusSel() {
  Preferences prefs;
  if (!prefs.begin(mapcfg::kNvsNamespace, true)) return 0;
  const uint8_t v = prefs.getUChar("nav_rad", 0);
  prefs.end();
  return v <= 2 ? v : 0;
}

void saveRadiusSel(uint8_t sel) {
  Preferences prefs;
  if (!prefs.begin(mapcfg::kNvsNamespace, false)) return;
  prefs.putUChar("nav_rad", sel);
  prefs.end();
}

float radiusFromSel(uint8_t sel) {
  switch (sel) {
    case 1: return 50.0f;
    case 2: return 100.0f;
    default: return 30.0f;
  }
}

uint8_t nextRadiusSel(uint8_t sel) {
  return static_cast<uint8_t>((sel + 1u) % 3u);
}

}  // namespace navstore
