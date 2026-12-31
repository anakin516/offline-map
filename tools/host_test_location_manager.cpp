/*
 * Host unit test for LocationManager (src/location_manager.cpp).
 * Builds on a PC without Arduino: the module is compiled with
 * -DLOCMGR_HOST_TEST (no NVS / logging).
 *
 * Run (MSYS2 mingw64 g++ example):
 *   g++ -std=c++11 -DLOCMGR_HOST_TEST -Isrc -Iinclude \
 *       tools/host_test_location_manager.cpp src/location_manager.cpp -o test_locmgr.exe
 *   ./test_locmgr.exe
 */
#include "location_manager.h"
#include <cstdio>
#include <cmath>
#include <cstring>
using namespace locmgr;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, msg) do { if (cond) { g_pass++; } else { g_fail++; printf("FAIL line %d: %s\n", __LINE__, msg); } } while (0)

static uint32_t now = 100000;
static LocationData mk(bool valid, double lat, double lon) {
  LocationData d;
  d.fixValid = valid; d.latitude = lat; d.longitude = lon;
  return d;
}
static LocationData gnssFix(double lat, double lon, float hdop, uint8_t sats) {
  LocationData d = mk(true, lat, lon);
  d.hasHdop = true; d.hdop = hdop; d.hasSatellites = true; d.satellites = sats;
  d.hasAltitude = true; d.altitudeM = 75.2f; d.hasSpeed = true; d.speedKmh = 12.0f; d.hasCourse = true; d.courseDeg = 90.0f;
  d.hasUtc = true; d.utcEpoch = 1798600000u;
  return d;
}
static LocationData phoneFix(double lat, double lon) {
  LocationData d = mk(true, lat, lon);
  d.hasAltitude = true; d.altitudeM = 80.0f; d.hasSpeed = true; d.speedKmh = 5.0f; d.hasCourse = true; d.courseDeg = 45.0f;
  d.hasUtc = true; d.utcEpoch = 1798600000u;
  d.hasSatellites = false; d.hasHdop = false;
  return d;
}
static void tick(uint32_t ms) { now += ms; update(now); }

int main() {
  // ---- 1. PHONE mode ----
  begin();
  setLocationMode(LocationMode::PHONE);
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  tick(500);
  CHECK(fixState() == FixState::NO_FIX, "phone: 1 valid fix not enough (needs 2)");
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  CHECK(fixState() == FixState::FIX, "phone: FIX after 2 fixes");
  CHECK(getLocationSource() == LocationSource::PHONE, "phone: source");
  CHECK(strcmp(statusText(), "PHONE FIX") == 0, "phone: statusText PHONE FIX");
  CHECK(isLocationValid() && isFresh() && !isStale(), "phone: valid/fresh");
  LocationData cur = getCurrentLocation();
  CHECK(cur.hasSatellites == false && cur.hasHdop == false, "phone: sats/hdop unavailable");
  CHECK(cur.hasSpeed && fabs(cur.speedKmh - 5.0f) < 0.01f, "phone: speed available");
  CHECK(cur.hasCourse && fabs(cur.courseDeg - 45.0f) < 0.01f, "phone: course available");
  CHECK(cur.hasUtc && cur.utcEpoch == 1798600000u, "phone: utc");
  CHECK(status().raw.hasSatellites == false, "phone: raw sats unavailable");
  tick(3000);
  CHECK(fixState() == FixState::FIX, "phone: still FIX at exactly 3s");
  tick(1);
  CHECK(fixState() == FixState::STALE, "phone: STALE after 3s");
  CHECK(isLocationValid() && !isFresh() && isStale(), "phone: STALE valid not fresh");
  CHECK(strcmp(statusText(), "PHONE STALE") == 0, "phone: statusText PHONE STALE");
  cur = getCurrentLocation();
  CHECK(fabs(cur.latitude - 38.0) < 1e-9, "phone: STALE keeps last position");
  tick(6999);
  CHECK(fixState() == FixState::STALE, "phone: still STALE at 10s");
  tick(1);
  CHECK(fixState() == FixState::NO_FIX, "phone: NO_FIX after 10s");
  CHECK(!isLocationValid(), "phone: invalid after 10s");
  CHECK(strcmp(statusText(), "NO FIX") == 0, "phone: statusText NO FIX");
  CHECK(getLocationSource() == LocationSource::NONE, "phone: source NONE");

  // ---- 2. invalid push resets the confirmation count ----
  now += 1000; update(now);
  setPhoneLocation(mk(false, 0, 0), now);
  tick(100);
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  CHECK(fixState() == FixState::NO_FIX, "phone: invalid push resets validCount");
  tick(900);
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  CHECK(fixState() == FixState::FIX, "phone: FIX again after 2 valid fixes");
  CHECK(strcmp(statusText(), "PHONE FIX") == 0, "phone: PHONE FIX again");

  // ---- 3. GNSS mode ----
  begin();
  setLocationMode(LocationMode::GNSS);
  setGnssLocation(gnssFix(38.1, 114.1, 3.0f, 8), now);
  setGnssLocation(gnssFix(38.1, 114.1, 3.0f, 8), now);
  CHECK(fixState() == FixState::FIX && getLocationSource() == LocationSource::GNSS, "gnss: FIX");
  CHECK(strcmp(statusText(), "GNSS FIX") == 0, "gnss: statusText");
  cur = getCurrentLocation();
  CHECK(cur.hasSatellites && cur.satellites == 8 && cur.hasHdop && fabs(cur.hdop - 3.0f) < 0.01f, "gnss: sats+hdop");
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  CHECK(getLocationSource() == LocationSource::GNSS, "gnss mode: phone push ignored for output");

  // ---- 4. AUTO: cold start ----
  begin();
  setLocationMode(LocationMode::AUTO);
  setGnssLocation(gnssFix(38.1, 114.1, 3.0f, 8), now);
  setGnssLocation(gnssFix(38.1, 114.1, 3.0f, 8), now);
  CHECK(getLocationSource() == LocationSource::GNSS, "auto cold: gnss");
  CHECK(strcmp(statusText(), "AUTO GNSS") == 0, "auto cold: AUTO GNSS");
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  CHECK(getLocationSource() == LocationSource::GNSS, "auto: keep GNSS (phone has no metrics -> no quality switch)");
  CHECK(status().switchCount == 0, "auto: no switch yet");

  // ---- 5. AUTO: GNSS stale (single NMEA loss tolerated), then fresh phone takes over ----
  setPhoneLocation(phoneFix(38.0, 114.0), now);  // keep phone fresh
  tick(1000);
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  CHECK(getLocationSource() == LocationSource::GNSS && fixState() == FixState::FIX, "auto: 1 s after gnss loss still GNSS FIX");
  CHECK(status().switchCount == 0, "auto: no switch on single missed sentence");
  tick(1000);
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  tick(999);
  CHECK(getLocationSource() == LocationSource::GNSS && fixState() == FixState::FIX, "auto: 2.999 s still GNSS");
  tick(1);  // gnss age 3000 -> still fresh
  CHECK(getLocationSource() == LocationSource::GNSS, "auto: age 3s still fresh GNSS");
  tick(1);  // gnss age 3001 -> STALE, phone fresh (age 2ms)
  CHECK(fixState() == FixState::FIX, "auto: phone FIX after switch");
  CHECK(getLocationSource() == LocationSource::PHONE, "auto: fresh phone takes over when GNSS stale");
  CHECK(strcmp(statusText(), "AUTO PHONE") == 0, "auto: statusText AUTO PHONE");
  CHECK(status().switchCount == 1, "auto: 1 switch recorded");
  CHECK(status().lastJumpM > 1000.0f && !status().lastJumpBlended, "auto: big jump > 100m -> direct switch, no blend");

  // ---- 6. AUTO: phone dies, GNSS fresh again -> back to GNSS ----
  setGnssLocation(gnssFix(38.1, 114.1, 3.0f, 8), now);
  tick(1000);  // phone age 2001 (fresh), gnss fresh 1 s
  setGnssLocation(gnssFix(38.1, 114.1, 3.0f, 8), now);
  CHECK(getLocationSource() == LocationSource::PHONE, "auto: phone still fresh at 2s (gnss fresh, no metrics -> keep)");
  tick(1000);  // phone age 3001 -> stale; gnss age 1000 -> fresh
  CHECK(getLocationSource() == LocationSource::GNSS && fixState() == FixState::FIX, "auto: back to GNSS when phone stale");
  CHECK(status().switchCount == 2, "auto: 2 switches");

  // ---- 7. AUTO: both fail -> NO FIX ----
  tick(3001);
  CHECK(fixState() == FixState::STALE && getLocationSource() == LocationSource::GNSS, "auto: GNSS stale when both stop");
  CHECK(strcmp(statusText(), "AUTO STALE") == 0, "auto: AUTO STALE");
  tick(7000);
  CHECK(fixState() == FixState::NO_FIX && getLocationSource() == LocationSource::NONE, "auto: both invalid -> NO FIX");
  tick(5000);
  CHECK(fixState() == FixState::NO_FIX, "auto: stays NO FIX");

  // ---- 8. AUTO: current GNSS invalid (>10s), phone valid -> switch to phone ----
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  CHECK(getLocationSource() == LocationSource::PHONE && fixState() == FixState::FIX, "auto: phone FIX");
  // GNSS comes back fresh with much better quality, phone lacks metrics -> stays phone
  setGnssLocation(gnssFix(38.1, 114.1, 1.0f, 10), now);
  setGnssLocation(gnssFix(38.1, 114.1, 1.0f, 10), now);
  tick(3000);
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  tick(3000);
  setPhoneLocation(phoneFix(38.0, 114.0), now);
  CHECK(getLocationSource() == LocationSource::PHONE, "auto: phone lacks metrics -> no quality switch to GNSS");

  // ---- 9. quality switch (both report HDOP): hold >= 5 s, dwell >= 5 s ----
  {
    begin();
    setLocationMode(LocationMode::AUTO);
    setGnssLocation(gnssFix(38.0, 114.0, 6.0f, 5), now);  // poor GNSS
    setGnssLocation(gnssFix(38.0, 114.0, 6.0f, 5), now);
    CHECK(getLocationSource() == LocationSource::GNSS, "q: gnss current");
    uint32_t t = now;
    for (int i = 0; i < 12; ++i) {
      t += 1000;
      LocationData p = phoneFix(38.00005, 114.00005);  // test-only: phone WITH metrics
      p.hasHdop = true;
      p.hdop = 1.2f;
      p.hasSatellites = true;
      p.satellites = 12;
      setPhoneLocation(p, t);
      setGnssLocation(gnssFix(38.0, 114.0, 6.0f, 5), t);
      update(t);
      if (i == 4) CHECK(getLocationSource() == LocationSource::GNSS, "q: still GNSS before 5 s hold");
    }
    now = t;
    CHECK(getLocationSource() == LocationSource::PHONE, "q: switched to clearly better phone after hold");
    CHECK(status().lastJumpM > 0.5f && status().lastJumpM < 100.0f, "q: small jump (~7 m)");
    CHECK(status().lastJumpBlended, "q: small jump blended");
  }
  // ---- 10. blend interpolation over 2 s ----
  {
    begin();
    setLocationMode(LocationMode::AUTO);
    setGnssLocation(gnssFix(38.00000, 114.00000, 3.0f, 8), now);
    setGnssLocation(gnssFix(38.00000, 114.00000, 3.0f, 8), now);
    setPhoneLocation(phoneFix(38.00010, 114.00000), now);          // ~11 m north
    setPhoneLocation(phoneFix(38.00010, 114.00000), now);
    CHECK(getLocationSource() == LocationSource::GNSS, "blend: still GNSS at cold start");
    // GNSS goes stale after 3 s; phone kept fresh
    tick(1000);
    setPhoneLocation(phoneFix(38.00010, 114.00000), now);
    tick(1000);
    setPhoneLocation(phoneFix(38.00010, 114.00000), now);
    tick(1001);  // gnss age 3001 -> stale; phone fresh
    CHECK(getLocationSource() == LocationSource::PHONE, "blend: switch to phone");
    CHECK(status().blended, "blend: blended flag on at switch");
    CHECK(status().lastJumpM > 5.0f && status().lastJumpM < 30.0f, "blend: jump ~11 m");
    const double lat0 = getCurrentLocation().latitude;
    CHECK(fabs(lat0 - 38.00000) < 0.00004, "blend: starts near previous position");
    tick(1000);
    CHECK(status().blended, "blend: still blending at 1 s");
    const double lat1 = getCurrentLocation().latitude;
    CHECK(lat1 > lat0 && lat1 < 38.00010, "blend: halfway between");
    tick(1000);
    CHECK(!status().blended, "blend: done at 2 s");
    CHECK(fabs(getCurrentLocation().latitude - 38.00010) < 1e-7, "blend: reaches raw target");
    CHECK(fabs(status().raw.latitude - 38.00010) < 1e-7, "blend: raw is always the true fix");
  }
  // ---- 11. SIM override + input disable ----
  {
    begin();
    LocationData s = mk(true, 38.2, 114.2);
    s.hasSatellites = true; s.satellites = 9; s.hasHdop = true; s.hdop = 1.1f;
    setSimLocation(s, now);
    setSimLocation(s, now);
    CHECK(getLocationSource() == LocationSource::SIM, "sim: override");
    CHECK(strcmp(statusText(), "SIM") == 0, "sim: statusText SIM");
    setInputEnabled(false);
    CHECK(fixState() == FixState::NO_FIX && !isLocationValid(), "input off -> NO FIX");
    CHECK(strcmp(statusText(), "NO FIX") == 0, "input off: NO FIX text");
    setInputEnabled(true);
    tick(10);
    CHECK(getLocationSource() == LocationSource::SIM, "input on: SIM again");
    invalidateSource(LocationSource::SIM, now);
    CHECK(fixState() == FixState::NO_FIX, "sim invalidated -> NO FIX");
  }
  // ---- 12. cold-start preference: fresh beats stale ----
  {
    begin();
    setLocationMode(LocationMode::AUTO);
    setGnssLocation(gnssFix(38.1, 114.1, 1.0f, 12), now);
    setGnssLocation(gnssFix(38.1, 114.1, 1.0f, 12), now);
    tick(5000);
    setGnssLocation(gnssFix(38.1, 114.1, 1.0f, 12), now);  // refresh gnss then let it go stale
    tick(3500);                                             // gnss STALE (age 3500)
    setPhoneLocation(phoneFix(38.0, 114.0), now);
    setPhoneLocation(phoneFix(38.0, 114.0), now);           // phone fresh valid
    CHECK(getLocationSource() == LocationSource::PHONE, "cold: fresh phone beats stale gnss");
  }
  // ---- 13. mode switch counts as source switch; names ----
  {
    begin();
    setLocationMode(LocationMode::AUTO);
    setGnssLocation(gnssFix(38.1, 114.1, 1.0f, 12), now);
    setGnssLocation(gnssFix(38.1, 114.1, 1.0f, 12), now);
    setPhoneLocation(phoneFix(38.1, 114.1), now);
    setPhoneLocation(phoneFix(38.1, 114.1), now);
    CHECK(getLocationSource() == LocationSource::GNSS, "mode: GNSS current");
    setLocationMode(LocationMode::PHONE);
    tick(1);
    CHECK(getLocationSource() == LocationSource::PHONE, "mode: manual PHONE");
    CHECK(strcmp(statusText(), "PHONE FIX") == 0, "mode: PHONE FIX");
    setLocationMode(LocationMode::GNSS);
    tick(1);
    CHECK(getLocationSource() == LocationSource::GNSS, "mode: manual GNSS");
    CHECK(strcmp(statusText(), "GNSS FIX") == 0, "mode: GNSS FIX");
    CHECK(strcmp(modeName(LocationMode::AUTO), "AUTO") == 0, "names: AUTO");
    CHECK(strcmp(sourceName(LocationSource::NONE), "NONE") == 0, "names: NONE");
    CHECK(strcmp(fixStateName(FixState::NO_FIX), "NO_FIX") == 0, "names: NO_FIX");
  }
  printf("host test: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
