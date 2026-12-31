#include "waypoint_manager.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include "app_log.h"
#include "location_manager.h"
#include "tf_storage.h"

namespace wpman {

namespace {

wp::Waypoint* g_wp = nullptr;
size_t g_count = 0;
uint32_t g_nextId = 1;
uint32_t g_selectedId = 0;
bool g_tfReady = false;
bool g_dirty = false;
char g_error[64] = "";

void* psAlloc(size_t bytes) {
  void* p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!p) p = malloc(bytes);
  return p;
}

void setError(const char* msg) {
  strlcpy(g_error, msg ? msg : "", sizeof(g_error));
}

wp::Waypoint* mutableById(uint32_t id) {
  if (id == 0) return nullptr;
  for (size_t i = 0; i < g_count; ++i) {
    if (g_wp[i].id == id) return &g_wp[i];
  }
  return nullptr;
}

}  // namespace

void begin() {
  if (!g_wp) g_wp = static_cast<wp::Waypoint*>(psAlloc(sizeof(wp::Waypoint) * kMaxWaypoints));
  g_count = 0;
  g_nextId = 1;
  g_selectedId = 0;
  g_dirty = false;
  g_error[0] = '\0';
  g_tfReady = false;
  if (!g_wp) {
    setError("内存不足，航点不可用");
    APPLOG("[WP] manager init FAILED: no memory\n");
    return;
  }
  if (!tf::mounted()) {
    APPLOG("[WP] TF not mounted: waypoints memory-only (changes are lost on restart)\n");
    return;
  }
  g_tfReady = true;
  mkdir(kWpDir, 0777);  // ignore EEXIST
  FILE* f = fopen(kWpFile, "rb");
  if (!f) {
    APPLOG("[WP] manager ready (no waypoints file yet) file=%s cap=%u\n", kWpFile,
           static_cast<unsigned>(kMaxWaypoints));
    return;
  }
  fclose(f);
  size_t n = 0;
  if (wp::loadFile(kWpFile, g_wp, kMaxWaypoints, &n)) {
    g_count = n;
    uint32_t maxId = 0;
    for (size_t i = 0; i < g_count; ++i) {
      if (g_wp[i].id > maxId) maxId = g_wp[i].id;
    }
    g_nextId = maxId + 1;
    if (g_nextId == 0) g_nextId = 1;
    APPLOG("[WP] loaded %u waypoints from %s (nextId=%lu)\n", static_cast<unsigned>(g_count), kWpFile,
           static_cast<unsigned long>(g_nextId));
  } else {
    // Corrupt file: preserve it for inspection, start with an empty list.
    char bad[80];
    snprintf(bad, sizeof(bad), "%s.bad", kWpFile);
    ::remove(bad);
    const bool moved = ::rename(kWpFile, bad) == 0;
    setError("航点文件损坏，已备份为 .bad");
    APPLOG("[WP] load FAILED: corrupt %s -> moved to %s: %d (starting with empty list)\n", kWpFile, bad,
           moved ? 1 : 0);
  }
}

size_t count() { return g_count; }

const wp::Waypoint* at(size_t index) {
  if (!g_wp || index >= g_count) return nullptr;
  return &g_wp[index];
}

const wp::Waypoint* findById(uint32_t id) {
  if (!g_wp || id == 0) return nullptr;
  for (size_t i = 0; i < g_count; ++i) {
    if (g_wp[i].id == id) return &g_wp[i];
  }
  return nullptr;
}

int indexOfId(uint32_t id) {
  if (!g_wp || id == 0) return -1;
  for (size_t i = 0; i < g_count; ++i) {
    if (g_wp[i].id == id) return static_cast<int>(i);
  }
  return -1;
}

bool tfReady() { return g_tfReady; }
const char* lastError() { return g_error; }
bool isDirty() { return g_dirty; }

bool save() {
  if (!g_wp) return false;
  if (!tf::mounted()) {
    g_tfReady = false;
    setError("TF 卡未挂载，航点仅保存在内存（重启丢失）");
    APPLOG("[WP] save skipped: TF not mounted (count=%u)\n", static_cast<unsigned>(g_count));
    return false;
  }
  mkdir(kWpDir, 0777);
  const bool ok = wp::saveFile(kWpFile, g_wp, g_count);
  g_tfReady = true;
  if (ok) {
    g_dirty = false;
    g_error[0] = '\0';
    APPLOG("[WP] saved %u waypoints -> %s\n", static_cast<unsigned>(g_count), kWpFile);
  } else {
    g_dirty = true;
    setError("保存失败（TF 卡异常？原文件未破坏）");
    APPLOG("[WP] save FAILED count=%u (old file kept)\n", static_cast<unsigned>(g_count));
  }
  return ok;
}

uint32_t nowUtcOrZero() {
  const locmgr::Status ls = locmgr::status();
  if (ls.current.hasUtc && ls.current.utcEpoch > 0) return ls.current.utcEpoch;
  const time_t t = time(nullptr);
  if (t > 1600000000) return static_cast<uint32_t>(t);
  return 0;
}

uint32_t add(double lat, double lon, bool hasAlt, float altM, uint8_t category, const char* name,
             const char* note) {
  if (!g_wp) return 0;
  if (!(lat >= -90.0 && lat <= 90.0) || !(lon >= -180.0 && lon <= 180.0) || !isfinite(lat) || !isfinite(lon)) {
    setError("坐标无效");
    return 0;
  }
  if (g_count >= kMaxWaypoints) {
    setError("航点已达上限 256");
    APPLOG("[WP] add failed: capacity %u reached\n", static_cast<unsigned>(kMaxWaypoints));
    return 0;
  }
  // unique id
  uint32_t id = g_nextId ? g_nextId : 1;
  while (id == 0 || findById(id) != nullptr) {
    id++;
    if (id == 0) id = 1;
  }
  g_nextId = id + 1;
  if (g_nextId == 0) g_nextId = 1;

  wp::Waypoint& w = g_wp[g_count];
  w = wp::Waypoint{};
  w.id = id;
  if (name && name[0]) {
    strlcpy(w.name, name, sizeof(w.name));
  } else {
    wp::defaultName(id, w.name, sizeof(w.name));
  }
  if (note) strlcpy(w.note, note, sizeof(w.note));
  w.lat = lat;
  w.lon = lon;
  w.hasAltitude = hasAlt;
  w.altitudeM = hasAlt ? altM : 0.0f;
  w.category = (category < wp::CAT_COUNT) ? category : static_cast<uint8_t>(wp::CAT_OTHER);
  w.createdAt = nowUtcOrZero();
  g_count++;
  g_dirty = true;
  const bool ok = save();
  APPLOG("[WP] add id=%lu name=%s lat=%.6f lon=%.6f cat=%s alt=%s saved=%d\n", static_cast<unsigned long>(id),
         w.name, w.lat, w.lon, wp::categoryKey(w.category), w.hasAltitude ? "yes" : "n/a", ok ? 1 : 0);
  return id;
}

bool rename(uint32_t id, const char* name) {
  if (!name || !name[0]) {
    setError("名称不能为空");
    return false;
  }
  wp::Waypoint* w = mutableById(id);
  if (!w) return false;
  strlcpy(w->name, name, sizeof(w->name));
  g_dirty = true;
  const bool ok = save();
  APPLOG("[WP] rename id=%lu -> %s saved=%d\n", static_cast<unsigned long>(id), w->name, ok ? 1 : 0);
  return ok;
}

bool setNote(uint32_t id, const char* note) {
  wp::Waypoint* w = mutableById(id);
  if (!w) return false;
  strlcpy(w->note, note ? note : "", sizeof(w->note));
  g_dirty = true;
  const bool ok = save();
  APPLOG("[WP] setNote id=%lu len=%u saved=%d\n", static_cast<unsigned long>(id),
         static_cast<unsigned>(strlen(w->note)), ok ? 1 : 0);
  return ok;
}

bool setCategory(uint32_t id, uint8_t category) {
  wp::Waypoint* w = mutableById(id);
  if (!w) return false;
  w->category = (category < wp::CAT_COUNT) ? category : static_cast<uint8_t>(wp::CAT_OTHER);
  g_dirty = true;
  const bool ok = save();
  APPLOG("[WP] setCategory id=%lu cat=%s saved=%d\n", static_cast<unsigned long>(id), wp::categoryKey(w->category),
         ok ? 1 : 0);
  return ok;
}

bool remove(uint32_t id) {
  const int idx = indexOfId(id);
  if (idx < 0) return false;
  char nm[24];
  strlcpy(nm, g_wp[idx].name, sizeof(nm));
  for (size_t i = static_cast<size_t>(idx); i + 1 < g_count; ++i) {
    g_wp[i] = g_wp[i + 1];
  }
  g_count--;
  if (g_selectedId == id) g_selectedId = 0;
  g_dirty = true;
  const bool ok = save();
  APPLOG("[WP] remove id=%lu name=%s saved=%d remaining=%u\n", static_cast<unsigned long>(id), nm, ok ? 1 : 0,
         static_cast<unsigned>(g_count));
  return ok;
}

void select(uint32_t id) {
  g_selectedId = (id != 0 && findById(id) != nullptr) ? id : 0;
}

uint32_t selectedId() { return g_selectedId; }

void clearSelection() { g_selectedId = 0; }

}  // namespace wpman
