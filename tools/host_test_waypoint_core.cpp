/*
 * Host unit test for V0.7 pure modules:
 *   src/waypoint_core.cpp (JSON storage, atomic-ish save)
 *   src/nav_core.cpp      (Haversine distance, initial bearing, navigation state machine)
 *
 *   g++ -std=c++11 -Wall -Wextra -Isrc -Iinclude tools/host_test_waypoint_core.cpp \
 *       src/waypoint_core.cpp src/nav_core.cpp -o test_waypoint_core.exe
 *   ./test_waypoint_core.exe
 */
#include "waypoint_core.h"
#include "nav_core.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, msg)                                \
  do {                                                  \
    if (cond) {                                         \
      g_pass++;                                         \
    } else {                                            \
      g_fail++;                                         \
      printf("FAIL line %d: %s\n", __LINE__, msg);      \
    }                                                   \
  } while (0)

static bool readAll(const char* path, char* out, size_t n) {
  FILE* f = fopen(path, "rb");
  if (!f) return false;
  const size_t rd = fread(out, 1, n - 1, f);
  out[rd] = '\0';
  fclose(f);
  return true;
}

static bool writeAll(const char* path, const char* data) {
  FILE* f = fopen(path, "wb");
  if (!f) return false;
  fputs(data, f);
  fclose(f);
  return true;
}

static locmgr::Status mkStatus(double lat, double lon, uint32_t now, bool fresh = true) {
  locmgr::Status s;
  s.mode = locmgr::LocationMode::AUTO;
  s.inputEnabled = true;
  s.source = locmgr::LocationSource::GNSS;
  s.fixState = fresh ? locmgr::FixState::FIX : locmgr::FixState::NO_FIX;
  s.current.fixValid = fresh;
  s.current.source = locmgr::LocationSource::GNSS;
  s.current.latitude = lat;
  s.current.longitude = lon;
  s.current.updatedMs = now;
  s.ageMs = 100;
  s.fixState = fresh ? locmgr::FixState::FIX : locmgr::FixState::NO_FIX;
  return s;
}

int main() {
  // =====================================================================
  // A. waypoint_core: categories, default names, JSON + file storage
  // =====================================================================
  CHECK(strcmp(wp::categoryKey(wp::CAT_HOME), "HOME") == 0, "cat: HOME key");
  CHECK(strcmp(wp::categoryKey(wp::CAT_PARKING), "PARKING") == 0, "cat: PARKING key");
  CHECK(strcmp(wp::categoryKey(wp::CAT_AIRPORT), "AIRPORT") == 0, "cat: AIRPORT key");
  CHECK(strcmp(wp::categoryKey(wp::CAT_FAVORITE), "FAVORITE") == 0, "cat: FAVORITE key");
  CHECK(strcmp(wp::categoryKey(wp::CAT_OTHER), "OTHER") == 0, "cat: OTHER key");
  CHECK(wp::categoryFromKey("AIRPORT") == wp::CAT_AIRPORT, "cat: parse AIRPORT");
  CHECK(wp::categoryFromKey("nope") == wp::CAT_COUNT, "cat: unknown key rejected");
  char nm[16];
  wp::defaultName(7, nm, sizeof(nm));
  CHECK(strcmp(nm, "WPT-007") == 0, "default name WPT-007");

  const char* path = "host_test_waypoints.json";
  remove(path);
  remove("host_test_waypoints.json.tmp");
  remove("host_test_waypoints.json.bak");
  {
    // save / load round trip
    static wp::Waypoint arr[3];
    arr[0].id = 1;
    strcpy(arr[0].name, "HOME-1");
    strcpy(arr[0].note, "my house");
    arr[0].lat = 38.2722970;
    arr[0].lon = 114.6948560;
    arr[0].hasAltitude = true;
    arr[0].altitudeM = 75.2f;
    arr[0].category = wp::CAT_HOME;
    arr[0].createdAt = 1798609803u;
    arr[1].id = 2;
    strcpy(arr[1].name, "Airport \"X\"");
    strcpy(arr[1].note, "line1\\path");
    arr[1].lat = -33.9461110;
    arr[1].lon = 151.1772220;
    arr[1].hasAltitude = false;  // missing altitude -> never stored as 0
    arr[1].altitudeM = 0.0f;
    arr[1].category = wp::CAT_AIRPORT;
    arr[1].createdAt = 0;
    arr[2].id = 3;
    strcpy(arr[2].name, "家");
    arr[2].note[0] = '\0';
    arr[2].lat = 0.0;
    arr[2].lon = 0.0;
    arr[2].hasAltitude = true;
    arr[2].altitudeM = -12.5f;
    arr[2].category = wp::CAT_FAVORITE;
    arr[2].createdAt = 123;
    CHECK(wp::saveFile(path, arr, 3), "wp: save 3");
    char text[4096];
    CHECK(readAll(path, text, sizeof(text)), "wp: file exists after save");
    CHECK(strstr(text, "\"version\": 1") != nullptr, "wp: json version");
    CHECK(strstr(text, "\"name\": \"HOME-1\"") != nullptr, "wp: name written");
    CHECK(strstr(text, "\"has_altitude\": true, \"altitude\": 75.2") != nullptr, "wp: altitude written when present");
    CHECK(strstr(text, "\"has_altitude\": false") != nullptr && strstr(text, "\"id\": 2, \"name\": \"Airport \\\"X\\\"\"") != nullptr,
          "wp: missing altitude has flag false and string escaped");
    CHECK(strstr(text, "Airport \\\"X\\\"") != nullptr && strstr(text, "line1\\\\path") != nullptr, "wp: escaping quote/backslash");
    CHECK(strstr(text, "\"category\": \"AIRPORT\"") != nullptr, "wp: category key written");
    CHECK(strstr(text, "\"created_at\": 0") != nullptr, "wp: created_at 0 kept");

    static wp::Waypoint out[8];
    size_t n = 0;
    CHECK(wp::loadFile(path, out, 8, &n) && n == 3, "wp: load 3");
    CHECK(out[0].id == 1 && strcmp(out[0].name, "HOME-1") == 0 && strcmp(out[0].note, "my house") == 0, "wp: rt 0 strings");
    CHECK(fabs(out[0].lat - 38.2722970) < 1e-7 && fabs(out[0].lon - 114.6948560) < 1e-7, "wp: rt 0 coords");
    CHECK(out[0].hasAltitude && fabs(out[0].altitudeM - 75.2f) < 0.06f && out[0].category == wp::CAT_HOME && out[0].createdAt == 1798609803u,
          "wp: rt 0 alt/cat/time");
    CHECK(out[1].id == 2 && strcmp(out[1].name, "Airport \"X\"") == 0 && strcmp(out[1].note, "line1\\path") == 0,
          "wp: rt 1 escapes");
    CHECK(!out[1].hasAltitude && out[1].category == wp::CAT_AIRPORT && out[1].createdAt == 0, "wp: rt 1 no-alt flag");
    CHECK(fabs(out[1].lat + 33.9461110) < 1e-7 && fabs(out[1].lon - 151.1772220) < 1e-7, "wp: rt 1 negative lat");
    CHECK(out[2].hasAltitude && fabs(out[2].altitudeM + 12.5f) < 0.06f && out[2].category == wp::CAT_FAVORITE && out[2].createdAt == 123,
          "wp: rt 2 negative altitude + UTF-8 name");
    CHECK(strcmp(out[2].name, "家") == 0, "wp: rt 2 UTF-8 name kept");

    // overwrite: save 5 records over the existing 3, no tmp/bak left behind
    static wp::Waypoint five[5];
    for (int i = 0; i < 5; ++i) {
      five[i].id = 10 + i;
      wp::defaultName(five[i].id, five[i].name, sizeof(five[i].name));
      five[i].lat = 38.0 + i * 0.001;
      five[i].lon = 114.0 + i * 0.001;
      five[i].category = static_cast<uint8_t>(i % wp::CAT_COUNT);
    }
    CHECK(wp::saveFile(path, five, 5), "wp: overwrite with 5");
    size_t n2 = 0;
    CHECK(wp::loadFile(path, out, 8, &n2) && n2 == 5 && out[4].id == 14, "wp: overwritten file has 5");
    char probe[128] = "x";
    (void)probe;
    char tmpPath[96];
    snprintf(tmpPath, sizeof(tmpPath), "%s.tmp", path);
    CHECK(!readAll(tmpPath, text, sizeof(text)), "wp: no .tmp left");
    snprintf(tmpPath, sizeof(tmpPath), "%s.bak", path);
    CHECK(!readAll(tmpPath, text, sizeof(text)), "wp: no .bak left");

    // empty list
    CHECK(wp::saveFile(path, nullptr, 0), "wp: save empty");
    size_t n3 = 99;
    CHECK(wp::loadFile(path, out, 8, &n3) && n3 == 0, "wp: load empty");
    CHECK(readAll(path, text, sizeof(text)) && strstr(text, "\"waypoints\": []") != nullptr, "wp: empty array text");
  }
  {
    // 250 waypoints (>= 200 requirement)
    static wp::Waypoint big[250];
    for (int i = 0; i < 250; ++i) {
      big[i].id = 1000 + i;
      snprintf(big[i].name, sizeof(big[i].name), "WP%03d", i);
      snprintf(big[i].note, sizeof(big[i].note), "note %d", i);
      big[i].lat = 38.0 + i * 0.0001;
      big[i].lon = 114.0 - i * 0.0001;
      big[i].hasAltitude = (i % 2) == 0;
      big[i].altitudeM = big[i].hasAltitude ? (float)(50.0 + i * 0.1) : 0.0f;
      big[i].category = static_cast<uint8_t>(i % wp::CAT_COUNT);
      big[i].createdAt = 1798600000u + i;
    }
    CHECK(wp::saveFile(path, big, 250), "wp: save 250");
    static wp::Waypoint back[250];
    size_t n = 0;
    CHECK(wp::loadFile(path, back, 250, &n) && n == 250, "wp: load 250");
    CHECK(back[0].id == 1000 && back[249].id == 1249 && strcmp(back[123].name, "WP123") == 0, "wp: 250 order/ids");
    CHECK(back[124].hasAltitude && !back[125].hasAltitude, "wp: 250 alt flags");
    // too small caller array must fail (never silently truncate)
    static wp::Waypoint small[100];
    size_t ns = 0;
    CHECK(!wp::loadFile(path, small, 100, &ns), "wp: load into too-small array fails");
    size_t vc = 0;
    CHECK(wp::validateFile(path, &vc) && vc == 250, "wp: validateFile counts 250");
  }
  {
    // corrupt files must be rejected cleanly
    CHECK(writeAll(path, "{ this is not json"), "wp: write corrupt 1");
    static wp::Waypoint out[4];
    size_t n = 0;
    CHECK(!wp::loadFile(path, out, 4, &n), "wp: corrupt garbage rejected");
    CHECK(!wp::validateFile(path, &n), "wp: corrupt garbage validate fails");
    CHECK(writeAll(path, "{\"version\":1,\"waypoints\":[{\"id\":1,\"name\":\"A\",\"latitude\":38.0,\"longitude\":114.0}]} trailing"), "wp: write corrupt 2");
    CHECK(!wp::loadFile(path, out, 4, &n), "wp: trailing garbage rejected");
    CHECK(writeAll(path, "{\"version\":1,\"waypoints\":[{\"id\":1,\"name\":\"A\",\"latitude\":999.0,\"longitude\":114.0}]}"), "wp: write corrupt 3");
    CHECK(!wp::loadFile(path, out, 4, &n), "wp: out-of-range latitude rejected");
    CHECK(writeAll(path, "{\"waypoints\":[{\"id\":1,\"name\":\"A\",\"latitude\":38,\"longitude\":114,\"unknown_field\":[1,2,{\"x\":null}],\"category\":\"HOME\"}]}"), "wp: write unknown field");
    CHECK(wp::loadFile(path, out, 4, &n) && n == 1 && out[0].category == wp::CAT_HOME, "wp: unknown fields skipped, missing note/altitude tolerated");
    CHECK(!out[0].hasAltitude, "wp: missing altitude -> unavailable");
    // a corrupt file can be overwritten by a valid save
    CHECK(writeAll(path, "garbage"), "wp: corrupt again");
    static wp::Waypoint one;
    one.id = 5;
    strcpy(one.name, "OK");
    one.lat = 38.0;
    one.lon = 114.0;
    CHECK(wp::saveFile(path, &one, 1), "wp: save over corrupt file");
    CHECK(wp::loadFile(path, out, 4, &n) && n == 1 && out[0].id == 5, "wp: recovered after overwrite");
  }
  remove(path);
  remove("host_test_waypoints.json.tmp");
  remove("host_test_waypoints.json.bak");

  // =====================================================================
  // B. nav_core: distance, bearing, state machine
  // =====================================================================
  CHECK(fabs(nav::distanceM(0.0, 0.0, 0.0, 1.0) - 111194.93) < 1.0, "nav: haversine 1 deg lon at equator");
  CHECK(fabs(nav::distanceM(38.272297, 114.694856, 38.272297, 114.695856) - 87.31) < 0.5, "nav: haversine ~87.3 m at lat 38");
  CHECK(nav::distanceM(38.0, 114.0, 38.0, 114.0) == 0.0, "nav: distance same point 0");
  CHECK(fabs(nav::distanceM(38.272297, 114.694856, 38.280000, 114.694856) - nav::distanceM(38.280000, 114.694856, 38.272297, 114.694856)) < 1e-6,
        "nav: distance symmetric");

  CHECK(fabs(nav::initialBearingDeg(0.0, 0.0, 1.0, 0.0) - 0.0) < 1e-6, "nav: bearing north 0");
  CHECK(fabs(nav::initialBearingDeg(0.0, 0.0, 0.0, 1.0) - 90.0) < 1e-6, "nav: bearing east 90");
  CHECK(fabs(nav::initialBearingDeg(0.0, 0.0, -1.0, 0.0) - 180.0) < 1e-6, "nav: bearing south 180");
  CHECK(fabs(nav::initialBearingDeg(0.0, 0.0, 0.0, -1.0) - 270.0) < 1e-6, "nav: bearing west 270");
  CHECK(fabs(nav::initialBearingDeg(0.0, 0.0, 1.0, 1.0) - 45.0) < 0.1, "nav: bearing NE ~45");
  CHECK(fabs(nav::initialBearingDeg(38.0, 114.0, 39.0, 114.0)) < 1e-6, "nav: bearing along meridian 0");
  CHECK(nav::normalizeDeg180(350.0f) == -10.0f && nav::normalizeDeg180(370.0f) == 10.0f && nav::normalizeDeg180(-190.0f) == 170.0f,
        "nav: normalizeDeg180");
  CHECK(nav::normalizeDeg360(-10.0f) == 350.0f && nav::normalizeDeg360(360.0f) == 0.0f, "nav: normalizeDeg360");
  CHECK(strcmp(nav::compass8Cn(0.0f), "北") == 0 && strcmp(nav::compass8Cn(45.0f), "东北") == 0 &&
            strcmp(nav::compass8Cn(90.0f), "东") == 0 && strcmp(nav::compass8Cn(135.0f), "东南") == 0 &&
            strcmp(nav::compass8Cn(180.0f), "南") == 0 && strcmp(nav::compass8Cn(225.0f), "西南") == 0 &&
            strcmp(nav::compass8Cn(270.0f), "西") == 0 && strcmp(nav::compass8Cn(315.0f), "西北") == 0 &&
            strcmp(nav::compass8Cn(350.0f), "北") == 0 && strcmp(nav::compass8Cn(22.0f), "北") == 0 &&
            strcmp(nav::compass8Cn(23.0f), "东北") == 0,
        "nav: compass8 boundaries");

  {
    char tb[24];
    nav::turnHintCn(0.0f, tb, sizeof(tb));
    CHECK(strcmp(tb, "直行") == 0, "turn: 0 -> straight");
    nav::turnHintCn(15.0f, tb, sizeof(tb));
    CHECK(strcmp(tb, "直行") == 0, "turn: +15 -> straight");
    nav::turnHintCn(-15.0f, tb, sizeof(tb));
    CHECK(strcmp(tb, "直行") == 0, "turn: -15 -> straight");
    nav::turnHintCn(16.0f, tb, sizeof(tb));
    CHECK(strcmp(tb, "右转 16°") == 0, "turn: +16 -> right 16");
    nav::turnHintCn(45.0f, tb, sizeof(tb));
    CHECK(strcmp(tb, "右转 45°") == 0, "turn: +45 -> right 45");
    nav::turnHintCn(-30.0f, tb, sizeof(tb));
    CHECK(strcmp(tb, "左转 30°") == 0, "turn: -30 -> left 30");
    nav::turnHintCn(190.0f, tb, sizeof(tb));
    CHECK(strcmp(tb, "左转 170°") == 0, "turn: +190 wraps to left 170");
    nav::turnHintCn(-190.0f, tb, sizeof(tb));
    CHECK(strcmp(tb, "右转 170°") == 0, "turn: -190 wraps to right 170");
  }

  {
    nav::NavigationManager m;
    CHECK(!m.active() && m.data().state == nav::NavState::IDLE, "nav: initial IDLE");
    // target: ~1.11 km north of the start position (a DIFFERENT location, not current position)
    const double tLat = 38.282297;
    const double tLon = 114.694856;
    m.setTarget(42, "GOAL-N", tLat, tLon);
    CHECK(m.active() && m.data().state == nav::NavState::NO_FIX, "nav: setTarget waits for fix");

    // no fix -> NO_FIX, no distance from stale data
    locmgr::Status nf = mkStatus(38.272297, 114.694856, 1000, false);
    m.update(1000, nf);
    CHECK(m.data().state == nav::NavState::NO_FIX && !m.data().hasPosition, "nav: NO_FIX without fix");
    CHECK(m.data().targetId == 42 && strcmp(m.data().targetName, "GOAL-N") == 0, "nav: target kept in NO_FIX");

    // fresh fix, no course reported: arrow = absolute bearing (up = north)
    locmgr::Status s = mkStatus(38.272297, 114.694856, 1000);
    s.current.hasSpeed = true;
    s.current.speedKmh = 12.3f;
    s.current.hasSatellites = true;
    s.current.satellites = 8;
    s.current.hasHdop = true;
    s.current.hdop = 1.2f;
    m.update(1000, s);
    CHECK(m.data().state == nav::NavState::NAVIGATING && m.data().hasPosition, "nav: NAVIGATING with fresh fix");
    CHECK(fabs(m.data().distanceM - nav::distanceM(38.272297, 114.694856, tLat, tLon)) < 0.01, "nav: distance to target");
    CHECK(fabs(m.data().distanceM - 1112.0) < 20.0, "nav: ~1.11 km to target");
    CHECK(fabs(m.data().bearingDeg - 0.0f) < 0.2f, "nav: bearing due north");
    CHECK(strcmp(m.data().bearingDir, "北") == 0, "nav: bearing dir CN");
    CHECK(!m.data().hasCourse, "nav: no course reported -> unavailable");
    CHECK(fabs(m.data().arrowRelDeg - m.data().bearingDeg) < 0.01f, "nav: arrow = bearing when no course");
    CHECK(m.data().hasSpeed && fabs(m.data().speedKmh - 12.3f) < 0.01f, "nav: speed from location");
    CHECK(m.data().hasSatellites && m.data().satellites == 8 && m.data().hasHdop, "nav: sats/hdop");
    CHECK(m.data().source == locmgr::LocationSource::GNSS, "nav: source GNSS");

    // COURSE reported by GPS (east, 90) is separate from BEARING (north, 0)
    s.current.hasCourse = true;
    s.current.courseDeg = 90.0f;
    m.update(1100, s);
    CHECK(m.data().hasCourse && fabs(m.data().courseDeg - 90.0f) < 0.01f, "nav: course reported separately");
    CHECK(fabs(m.data().bearingDeg - 0.0f) < 0.2f, "nav: bearing still 0 while course 90");
    CHECK(fabs(m.data().arrowRelDeg + 90.0f) < 0.5f, "nav: arrow relative = bearing - course (-90)");
    // wrap: course 350, bearing 10 -> +20
    s.current.courseDeg = 350.0f;
    s.current.latitude = 38.272297;
    s.current.longitude = 114.6920;  // target is east-north, bearing ~ >0
    m.update(1200, s);
    const float bearing2 = m.data().bearingDeg;
    const float expectRel = nav::normalizeDeg180(bearing2 - 350.0f);
    CHECK(fabs(m.data().arrowRelDeg - expectRel) < 0.01f, "nav: arrow rel wraps correctly");

    // source switch PHONE <-> GNSS: target never lost, distance/bearing follow current position
    s.current.latitude = 38.272297;
    s.current.longitude = 114.694856;
    s.current.courseDeg = 90.0f;
    s.source = locmgr::LocationSource::PHONE;
    s.current.source = locmgr::LocationSource::PHONE;
    s.current.hasSatellites = false;
    s.current.hasHdop = false;
    m.update(1300, s);
    CHECK(m.data().targetId == 42 && m.data().state == nav::NavState::NAVIGATING, "nav: source switch keeps target");
    CHECK(m.data().source == locmgr::LocationSource::PHONE, "nav: source shows PHONE");
    CHECK(fabs(m.data().distanceM - 1112.0) < 20.0, "nav: distance same after source switch at same position");
    CHECK(m.data().hasCourse && fabs(m.data().courseDeg - 90.0f) < 0.01f, "nav: course kept after switch");
  }

  // ---- user example: heading north (course 0), target NE (bearing 45) => arrow +45 (turn right 45) ----
  {
    nav::NavigationManager m;
    // target at (38.001, 114.001269) from (38.0, 114.0): east/north ~ 1 at lat 38 -> bearing ~45 deg (north-east)
    m.setTarget(77, "NE-TARGET", 38.001, 114.001269);
    locmgr::Status s = mkStatus(38.0, 114.0, 5000);
    s.current.hasCourse = true;
    s.current.courseDeg = 0.0f;  // heading north
    s.current.hasSpeed = true;
    s.current.speedKmh = 12.0f;  // moving -> course is usable
    m.update(5000, s);
    const float brg = m.data().bearingDeg;
    CHECK(brg > 44.0f && brg < 46.0f, "arrow: target NE bearing ~45 deg");
    CHECK(m.data().hasCourse && fabs(m.data().courseDeg - 0.0f) < 0.01f, "arrow: COURSE shown separately as 0");
    CHECK(fabs(m.data().arrowRelDeg - brg) < 0.01f && m.data().arrowRelDeg > 44.0f && m.data().arrowRelDeg < 46.0f,
          "arrow: rel = bearing - course = ~+45 (clockwise = turn right)");
    char tb[24];
    nav::turnHintCn(m.data().arrowRelDeg, tb, sizeof(tb));
    CHECK(strcmp(tb, "右转 45°") == 0, "arrow: hint 右转 45° for course 0 / bearing 45");
    // course 90 (heading east) -> rel ~ -45 -> 左转 45
    s.current.courseDeg = 90.0f;
    m.update(5100, s);
    CHECK(fabs(m.data().arrowRelDeg + 45.0f) < 1.5f, "arrow: course 90 / bearing 45 -> rel ~ -45");
    nav::turnHintCn(m.data().arrowRelDeg, tb, sizeof(tb));
    CHECK(strcmp(tb, "左转 45°") == 0, "arrow: hint 左转 45°");
    // standstill (speed 0, course field 0): course must NOT be used as 0 heading
    s.current.hasCourse = true;
    s.current.courseDeg = 0.0f;
    s.current.hasSpeed = true;
    s.current.speedKmh = 0.0f;
    m.update(5200, s);
    CHECK(!m.data().hasCourse, "arrow: standstill -> course unavailable (not treated as 0)");
    CHECK(fabs(m.data().arrowRelDeg - m.data().bearingDeg) < 0.01f, "arrow: standstill -> absolute bearing (north-up)");
    // very slow (< 1 km/h) also counts as not moving
    s.current.speedKmh = 0.5f;
    m.update(5300, s);
    CHECK(!m.data().hasCourse && fabs(m.data().arrowRelDeg - m.data().bearingDeg) < 0.01f, "arrow: speed < 1 km/h -> north-up");
    // no reported course at all -> north-up, no turn hint input
    s.current.hasCourse = false;
    s.current.speedKmh = 10.0f;
    m.update(5400, s);
    CHECK(!m.data().hasCourse && fabs(m.data().arrowRelDeg - m.data().bearingDeg) < 0.01f, "arrow: no course -> north-up");
  }

  // =====================================================================
  // C. arrival logic: confirmation, quality gates, NO_FIX, hysteresis
  // =====================================================================
  {
    nav::NavigationManager m;
    const double tLat = 38.282297, tLon = 114.694856;
    m.setTarget(7, "TARGET", tLat, tLon);
    // helper: point at given metres south of the target
    struct P {
      static double latFor(double targetLat, double southM) { return targetLat - southM / 111194.93; }
    };
    uint32_t t = 1000;
    locmgr::Status s = mkStatus(P::latFor(tLat, 500.0), tLon, t);
    s.current.hasHdop = true;
    s.current.hdop = 1.5f;
    s.current.hasSatellites = true;
    s.current.satellites = 8;
    m.update(t, s);
    CHECK(m.data().state == nav::NavState::NAVIGATING && m.data().arrivalCount == 0, "arrive: far -> navigating");

    // approach to 20 m (inside 30 m radius): 1st qualified sample -> not yet arrived
    t += 1000;
    s = mkStatus(P::latFor(tLat, 20.0), tLon, t);
    s.current.hasHdop = true;
    s.current.hdop = 1.5f;
    s.current.hasSatellites = true;
    s.current.satellites = 8;
    m.update(t, s);
    CHECK(m.data().state == nav::NavState::NAVIGATING && m.data().arrivalCount == 1, "arrive: 1 sample not enough");
    // same second, extra update must not count twice
    m.update(t + 200, s);
    CHECK(m.data().arrivalCount == 1 && m.data().state == nav::NavState::NAVIGATING, "arrive: no double count within 1 s");
    // second sample at +1 s
    t += 1000;
    s = mkStatus(P::latFor(tLat, 15.0), tLon, t);
    s.current.hasHdop = true;
    s.current.hdop = 1.5f;
    s.current.hasSatellites = true;
    s.current.satellites = 8;
    m.update(t, s);
    CHECK(m.data().arrivalCount == 2 && m.data().state == nav::NavState::NAVIGATING, "arrive: 2 samples still navigating");
    // third consecutive qualified sample -> ARRIVED
    t += 1000;
    s = mkStatus(P::latFor(tLat, 10.0), tLon, t);
    s.current.hasHdop = true;
    s.current.hdop = 1.5f;
    s.current.hasSatellites = true;
    s.current.satellites = 8;
    m.update(t, s);
    CHECK(m.data().arrivalCount == 3 && m.data().state == nav::NavState::ARRIVED, "arrive: 3 samples -> ARRIVED");
    CHECK(m.data().targetId == 7 && strcmp(m.data().targetName, "TARGET") == 0, "arrive: target not deleted");

    // bad HDOP inside radius: stays ARRIVED (latched) but no further confirmation; moving away needs re-arm
    t += 1000;
    s = mkStatus(P::latFor(tLat, 40.0), tLon, t);  // between radius and re-arm boundary (55 m)
    s.current.hasHdop = true;
    s.current.hdop = 1.5f;
    s.current.hasSatellites = true;
    s.current.satellites = 8;
    m.update(t, s);
    CHECK(m.data().state == nav::NavState::ARRIVED && m.data().arrivalCount == 0, "arrive: 40 m (<55) keeps ARRIVED latch");
    // clearly away (60 m > 30*1.5+10=55) -> re-arm -> NAVIGATING, counter reset
    t += 1000;
    s = mkStatus(P::latFor(tLat, 60.0), tLon, t);
    s.current.hasHdop = true;
    s.current.hdop = 1.5f;
    s.current.hasSatellites = true;
    s.current.satellites = 8;
    m.update(t, s);
    CHECK(m.data().state == nav::NavState::NAVIGATING && m.data().arrivalCount == 0, "arrive: moved clearly away re-arms");
    // come back: needs 3 fresh samples again
    t += 1000;
    s = mkStatus(P::latFor(tLat, 10.0), tLon, t);
    s.current.hasHdop = true;
    s.current.hdop = 1.5f;
    s.current.hasSatellites = true;
    s.current.satellites = 8;
    m.update(t, s);
    CHECK(m.data().state == nav::NavState::NAVIGATING && m.data().arrivalCount == 1, "arrive: re-confirm sample 1");
    // NO_FIX in between resets the confirmation count (never falsely arrives)
    t += 1000;
    locmgr::Status nf = mkStatus(P::latFor(tLat, 10.0), tLon, t, false);  // fixState NO_FIX
    m.update(t, nf);
    CHECK(m.data().state == nav::NavState::NO_FIX && m.data().arrivalCount == 0 && !m.data().hasPosition, "arrive: NO_FIX resets count");
    CHECK(m.data().targetId == 7, "arrive: target kept across NO_FIX");
    // STALE is also not a valid arrival sample
    t += 1000;
    locmgr::Status stale = mkStatus(P::latFor(tLat, 10.0), tLon, t);
    stale.fixState = locmgr::FixState::STALE;
    stale.ageMs = 5000;
    m.update(t, stale);
    CHECK(m.data().state == nav::NavState::NO_FIX && m.data().arrivalCount == 0, "arrive: STALE -> NO_FIX, no sample");
    // input disabled -> NO_FIX
    t += 1000;
    locmgr::Status off = mkStatus(P::latFor(tLat, 10.0), tLon, t);
    off.inputEnabled = false;
    m.update(t, off);
    CHECK(m.data().state == nav::NavState::NO_FIX, "arrive: input off -> NO_FIX");
    // recovery: 3 consecutive samples needed again
    for (int i = 0; i < 3; ++i) {
      t += 1000;
      locmgr::Status r = mkStatus(P::latFor(tLat, 10.0), tLon, t);
      r.current.hasHdop = true;
      r.current.hdop = 1.5f;
      r.current.hasSatellites = true;
      r.current.satellites = 8;
      m.update(t, r);
      if (i < 2) CHECK(m.data().state == nav::NavState::NAVIGATING, "arrive: recovery not yet arrived");
    }
    CHECK(m.data().state == nav::NavState::ARRIVED, "arrive: recovery 3 samples -> ARRIVED");

    // quality gates prevent arrival: poor HDOP / low satellites, even inside radius
    nav::NavigationManager q;
    q.setTarget(8, "Q", tLat, tLon);
    t = 1000;
    for (int i = 0; i < 5; ++i) {
      t += 1000;
      locmgr::Status b = mkStatus(P::latFor(tLat, 10.0), tLon, t);
      b.current.hasHdop = true;
      b.current.hdop = 6.0f;  // > 5.0
      b.current.hasSatellites = true;
      b.current.satellites = 8;
      q.update(t, b);
    }
    CHECK(q.data().state == nav::NavState::NAVIGATING && q.data().arrivalCount == 0, "arrive: poor HDOP never arrives");
    for (int i = 0; i < 5; ++i) {
      t += 1000;
      locmgr::Status b = mkStatus(P::latFor(tLat, 10.0), tLon, t);
      b.current.hasHdop = true;
      b.current.hdop = 1.0f;
      b.current.hasSatellites = true;
      b.current.satellites = 3;  // < 4
      q.update(t, b);
    }
    CHECK(q.data().state == nav::NavState::NAVIGATING && q.data().arrivalCount == 0, "arrive: low satellites never arrive");
    // phone-like data (no hdop/sats reported) may confirm
    for (int i = 0; i < 3; ++i) {
      t += 1000;
      locmgr::Status ph = mkStatus(P::latFor(tLat, 10.0), tLon, t);
      ph.source = locmgr::LocationSource::PHONE;
      ph.current.source = locmgr::LocationSource::PHONE;
      q.update(t, ph);
    }
    CHECK(q.data().state == nav::NavState::ARRIVED, "arrive: phone without hdop/sats can arrive");
    // radius configuration: 60 m away is outside 30 m but inside 100 m
    nav::NavigationManager r;
    r.setTarget(9, "R", tLat, tLon);
    r.setArriveRadiusM(100.0f);
    t = 1000;
    for (int i = 0; i < 3; ++i) {
      t += 1000;
      locmgr::Status x = mkStatus(P::latFor(tLat, 60.0), tLon, t);
      r.update(t, x);
    }
    CHECK(r.data().arriveRadiusM == 100.0f && r.data().state == nav::NavState::ARRIVED, "arrive: configurable radius 100 m");
    // clear target -> IDLE
    r.clearTarget();
    r.update(t + 100, mkStatus(P::latFor(tLat, 60.0), tLon, t + 100));
    CHECK(!r.active() && r.data().state == nav::NavState::IDLE, "nav: clearTarget -> IDLE");
    CHECK(strcmp(nav::stateName(nav::NavState::ARRIVED), "ARRIVED") == 0 && strcmp(nav::stateName(nav::NavState::NAVIGATING), "NAVIGATING") == 0 &&
              strcmp(nav::stateName(nav::NavState::NO_FIX), "NO_FIX") == 0 && strcmp(nav::stateName(nav::NavState::IDLE), "IDLE") == 0,
          "nav: state names");
  }

  printf("waypoint/nav core host test: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
