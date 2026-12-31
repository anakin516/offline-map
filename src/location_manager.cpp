#include "location_manager.h"

#include <math.h>
#include <string.h>

#include "map_config.h"

#ifdef LOCMGR_HOST_TEST
// Host unit test build: no Arduino / NVS / logging.
#define LOCMGR_LOG(...) ((void)0)
#else
#include <Arduino.h>
#include <Preferences.h>
#include <stdio.h>

#include "app_log.h"
#define LOCMGR_LOG(...) APPLOG(__VA_ARGS__)
#endif

namespace {

using namespace locmgr;

struct Candidate {
  LocationData d;
  uint32_t validCount = 0;  // consecutive valid pushes (switch confirmation)
  uint32_t seq = 0;
};

Candidate g_cand[4];  // indexed by static_cast<int>(LocationSource)
LocationMode g_mode = LocationMode::AUTO;
bool g_inputEnabled = true;

LocationSource g_selected = LocationSource::NONE;
FixState g_fixState = FixState::NO_FIX;
FixState g_loggedState = FixState::NO_FIX;
LocationData g_out;
LocationData g_raw;
bool g_haveNow = false;
uint32_t g_lastNowMs = 0;

// switch blend
bool g_blended = false;
uint32_t g_blendStartMs = 0;
double g_blendFromLat = 0.0;
double g_blendFromLon = 0.0;
bool g_haveOutPos = false;
double g_outLat = 0.0;
double g_outLon = 0.0;

// switch statistics
uint32_t g_switchCount = 0;
uint32_t g_lastSwitchMs = 0;
float g_lastJumpM = 0.0f;
bool g_lastJumpBlended = false;

// quality-switch hold timer
LocationSource g_betterSrc = LocationSource::NONE;
uint32_t g_betterSinceMs = 0;

Candidate& cand(LocationSource s) { return g_cand[static_cast<int>(s)]; }

// Wrap-safe age; a timestamp slightly ahead of now (same loop tick) counts as 0.
uint32_t ageOf(uint32_t now, uint32_t ts) {
  const int32_t d = static_cast<int32_t>(now - ts);
  return d < 0 ? 0u : static_cast<uint32_t>(d);
}

bool isValidCand(const Candidate& c, uint32_t now) {
  if (!c.d.fixValid) return false;
  return ageOf(now, c.d.updatedMs) <= mapcfg::kLocInvalidMs;
}

bool isFreshCand(const Candidate& c, uint32_t now) {
  if (!c.d.fixValid) return false;
  return ageOf(now, c.d.updatedMs) <= mapcfg::kLocStaleMs;
}

// A candidate may be selected/chosen as a switch target only when it is valid
// and has delivered at least kLocSwitchValidCount valid fixes in a row.
bool isEligible(const Candidate& c, uint32_t now) {
  return isValidCand(c, now) && c.validCount >= mapcfg::kLocSwitchValidCount;
}

// >0: a clearly better than b; <0: b clearly better; 0: no clear difference or
// the data needed for a comparison is unavailable (phone has no HDOP/sats).
int compareQuality(LocationSource a, LocationSource b) {
  const LocationData& A = cand(a).d;
  const LocationData& B = cand(b).d;
  if (!A.fixValid || !B.fixValid) return 0;
  if (A.hasHdop && B.hasHdop && A.hdop > 0.0f && B.hdop > 0.0f) {
    const float d = B.hdop - A.hdop;  // >0 => A has the lower (better) HDOP
    if (d >= 1.0f || (B.hdop >= A.hdop * 2.0f && d >= 0.3f)) return 1;
    const float d2 = A.hdop - B.hdop;
    if (d2 >= 1.0f || (A.hdop >= B.hdop * 2.0f && d2 >= 0.3f)) return -1;
    return 0;
  }
  if (A.hasSatellites && B.hasSatellites) {
    const int d = static_cast<int>(A.satellites) - static_cast<int>(B.satellites);
    if (d >= 3) return 1;
    if (d <= -3) return -1;
  }
  return 0;
}

double distanceM(double lat1, double lon1, double lat2, double lon2) {
  const double R = 6371000.0;
  const double p = 3.14159265358979323846 / 180.0;
  const double dLat = (lat2 - lat1) * p;
  const double dLon = (lon2 - lon1) * p;
  const double s1 = sin(dLat * 0.5);
  const double s2 = sin(dLon * 0.5);
  double a = s1 * s1 + cos(lat1 * p) * cos(lat2 * p) * s2 * s2;
  if (a < 0.0) a = 0.0;
  if (a > 1.0) a = 1.0;
  return 2.0 * R * asin(sqrt(a));
}

LocationSource choose(uint32_t now) {
  if (!g_inputEnabled) return LocationSource::NONE;

  // Bench simulation is an explicit override: while it is valid it wins.
  if (isEligible(cand(LocationSource::SIM), now)) return LocationSource::SIM;

  if (g_mode == LocationMode::PHONE) {
    return isEligible(cand(LocationSource::PHONE), now) ? LocationSource::PHONE : LocationSource::NONE;
  }
  if (g_mode == LocationMode::GNSS) {
    return isEligible(cand(LocationSource::GNSS), now) ? LocationSource::GNSS : LocationSource::NONE;
  }

  // ---- AUTO ----
  const bool pValid = isEligible(cand(LocationSource::PHONE), now);
  const bool gValid = isEligible(cand(LocationSource::GNSS), now);
  if (!pValid && !gValid) return LocationSource::NONE;
  if (pValid && !gValid) return LocationSource::PHONE;
  if (gValid && !pValid) return LocationSource::GNSS;

  // Both candidates are valid.
  const bool pFresh = isFreshCand(cand(LocationSource::PHONE), now);
  const bool gFresh = isFreshCand(cand(LocationSource::GNSS), now);
  const bool curP = (g_selected == LocationSource::PHONE);
  const bool curG = (g_selected == LocationSource::GNSS);

  if (!curP && !curG) {
    // Cold start (no current PHONE/GNSS source): fresh beats stale first.
    if (pFresh && !gFresh) return LocationSource::PHONE;
    if (gFresh && !pFresh) return LocationSource::GNSS;
    if (pFresh && gFresh) {
      const int q = compareQuality(LocationSource::PHONE, LocationSource::GNSS);
      if (q > 0) return LocationSource::PHONE;
      if (q < 0) return LocationSource::GNSS;
      // Cold-start tie with no comparable quality data: GNSS is the default
      // only for this tie; it is not a permanent preference.
      return LocationSource::GNSS;
    }
    // Both stale: keep the more recently updated one.
    return (cand(LocationSource::PHONE).d.updatedMs >= cand(LocationSource::GNSS).d.updatedMs)
               ? LocationSource::PHONE
               : LocationSource::GNSS;
  }

  const LocationSource cur = g_selected;
  const LocationSource other = curP ? LocationSource::GNSS : LocationSource::PHONE;
  const bool curFresh = curP ? pFresh : gFresh;
  const bool otherFresh = curP ? gFresh : pFresh;

  if (!curFresh && otherFresh) {
    // Fresh beats stale: the current source is delayed, the other one is live.
    g_betterSrc = LocationSource::NONE;
    return other;
  }
  if (curFresh && otherFresh) {
    // Both live: keep the current source unless the other is clearly better
    // for kLocQualityHoldMs (and the dwell time after the last switch passed).
    if (static_cast<uint32_t>(now - g_lastSwitchMs) < mapcfg::kLocMinDwellMs) return cur;
    const int q = compareQuality(other, cur);
    if (q > 0) {
      if (g_betterSrc != other) {
        g_betterSrc = other;
        g_betterSinceMs = now;
      } else if (static_cast<uint32_t>(now - g_betterSinceMs) >= mapcfg::kLocQualityHoldMs) {
        g_betterSrc = LocationSource::NONE;
        return other;
      }
    } else {
      g_betterSrc = LocationSource::NONE;
    }
    return cur;
  }
  // Current fresh + other stale (keep current) or both stale (keep current).
  g_betterSrc = LocationSource::NONE;
  return cur;
}

void storeCandidate(LocationSource src, const LocationData& d, uint32_t nowMs) {
  Candidate& c = cand(src);
  c.d = d;
  c.d.source = src;
  c.d.updatedMs = nowMs;
  c.seq++;
  c.d.seq = c.seq;
  if (d.fixValid) {
    if (c.validCount < 1000000u) c.validCount++;
  } else {
    c.validCount = 0;
  }
}

void resetState() {
  for (int i = 0; i < 4; ++i) g_cand[i] = Candidate{};
  g_selected = LocationSource::NONE;
  g_fixState = FixState::NO_FIX;
  g_loggedState = FixState::NO_FIX;
  g_out = LocationData{};
  g_raw = LocationData{};
  g_haveNow = false;
  g_lastNowMs = 0;
  g_blended = false;
  g_blendStartMs = 0;
  g_blendFromLat = 0.0;
  g_blendFromLon = 0.0;
  g_haveOutPos = false;
  g_outLat = 0.0;
  g_outLon = 0.0;
  g_switchCount = 0;
  g_lastSwitchMs = 0;
  g_lastJumpM = 0.0f;
  g_lastJumpBlended = false;
  g_betterSrc = LocationSource::NONE;
  g_betterSinceMs = 0;
}

#ifndef LOCMGR_HOST_TEST
void saveModeNvs(LocationMode m) {
  Preferences prefs;
  if (!prefs.begin(mapcfg::kNvsNamespace, false)) return;
  prefs.putUChar("loc_mode", static_cast<uint8_t>(m));
  prefs.end();
}

bool loadModeNvs(LocationMode& out) {
  Preferences prefs;
  if (!prefs.begin(mapcfg::kNvsNamespace, true)) return false;
  const uint8_t v = prefs.getUChar("loc_mode", 0xFF);
  prefs.end();
  if (v > static_cast<uint8_t>(LocationMode::AUTO)) return false;
  out = static_cast<LocationMode>(v);
  return true;
}
#endif

}  // namespace

namespace locmgr {

void begin() {
  resetState();
  g_inputEnabled = true;
  g_mode = LocationMode::AUTO;
#ifndef LOCMGR_HOST_TEST
  LocationMode saved = LocationMode::AUTO;
  const bool has = loadModeNvs(saved);
  if (has) g_mode = saved;
  LOCMGR_LOG("[LOC] manager ready mode=%s saved=%d stale=%lums invalid=%lums\n", modeName(g_mode), has ? 1 : 0,
             static_cast<unsigned long>(mapcfg::kLocStaleMs), static_cast<unsigned long>(mapcfg::kLocInvalidMs));
#else
  LOCMGR_LOG("[LOC] manager ready mode=%s\n", modeName(g_mode));
#endif
}

void update(uint32_t nowMs) {
  g_lastNowMs = nowMs;
  g_haveNow = true;

  const LocationSource prev = g_selected;
  LocationSource sel = choose(nowMs);
  if (sel != LocationSource::NONE) {
    const Candidate& c = cand(sel);
    if (!c.d.fixValid || !isValidCand(c, nowMs)) sel = LocationSource::NONE;
  }

  if (sel != prev) {
    if (prev != LocationSource::NONE && sel != LocationSource::NONE) {
      const Candidate& nc = cand(sel);
      const double jump = g_haveOutPos ? distanceM(g_outLat, g_outLon, nc.d.latitude, nc.d.longitude) : 0.0;
      g_lastJumpM = static_cast<float>(jump);
      if (g_haveOutPos && jump > 0.5 && jump <= static_cast<double>(mapcfg::kLocBlendMaxM)) {
        g_blended = true;
        g_blendStartMs = nowMs;
        g_blendFromLat = g_outLat;
        g_blendFromLon = g_outLon;
        g_lastJumpBlended = true;
      } else {
        g_blended = false;
        g_lastJumpBlended = false;
      }
      g_switchCount++;
      g_lastSwitchMs = nowMs;
      g_betterSrc = LocationSource::NONE;
    } else if (sel != LocationSource::NONE) {
      // First acquisition (NONE -> source): no blend.
      g_blended = false;
      g_lastSwitchMs = nowMs;
    } else {
      // Lost: the next acquisition starts fresh.
      g_blended = false;
      g_haveOutPos = false;
    }
    g_selected = sel;
  }

  if (g_selected == LocationSource::NONE) {
    g_fixState = FixState::NO_FIX;
    g_out = LocationData{};
    g_raw = LocationData{};
    g_blended = false;
  } else {
    const Candidate& c = cand(g_selected);
    const bool fresh = isFreshCand(c, nowMs);
    g_fixState = fresh ? FixState::FIX : FixState::STALE;
    g_raw = c.d;
    g_out = c.d;
    g_out.source = g_selected;
    if (g_blended) {
      const uint32_t el = static_cast<uint32_t>(nowMs - g_blendStartMs);
      double a = (mapcfg::kLocBlendMs > 0) ? static_cast<double>(el) / static_cast<double>(mapcfg::kLocBlendMs) : 1.0;
      if (a >= 1.0) {
        g_blended = false;
      } else {
        if (a < 0.0) a = 0.0;
        g_out.latitude = g_blendFromLat + (c.d.latitude - g_blendFromLat) * a;
        g_out.longitude = g_blendFromLon + (c.d.longitude - g_blendFromLon) * a;
      }
    }
    g_outLat = g_out.latitude;
    g_outLon = g_out.longitude;
    g_haveOutPos = true;
  }

  if (g_fixState != g_loggedState) {
    g_loggedState = g_fixState;
    if (g_fixState == FixState::NO_FIX) {
      LOCMGR_LOG("[LOC] state NO_FIX (mode=%s input=%d)\n", modeName(g_mode), g_inputEnabled ? 1 : 0);
    } else {
      const uint32_t age = ageOf(nowMs, g_raw.updatedMs);
      (void)age;
      LOCMGR_LOG("[LOC] state %s src=%s age=%lums blend=%d\n", fixStateName(g_fixState), sourceName(g_selected),
                 static_cast<unsigned long>(age), g_blended ? 1 : 0);
    }
  }
}

void setPhoneLocation(const LocationData& d, uint32_t nowMs) {
  storeCandidate(LocationSource::PHONE, d, nowMs);
  update(nowMs);
}

void setGnssLocation(const LocationData& d, uint32_t nowMs) {
  storeCandidate(LocationSource::GNSS, d, nowMs);
  update(nowMs);
}

void setSimLocation(const LocationData& d, uint32_t nowMs) {
  storeCandidate(LocationSource::SIM, d, nowMs);
  update(nowMs);
}

void setLocationMode(LocationMode m) {
  if (m == g_mode) return;
  g_mode = m;
  g_betterSrc = LocationSource::NONE;
  g_betterSinceMs = 0;
#ifndef LOCMGR_HOST_TEST
  saveModeNvs(m);
#endif
  LOCMGR_LOG("[LOC] mode=%s\n", modeName(m));
  if (g_haveNow) update(g_lastNowMs);
}

LocationData getCurrentLocation() { return g_out; }
LocationSource getLocationSource() { return g_selected; }

bool isLocationValid() {
  return g_inputEnabled && g_selected != LocationSource::NONE && g_fixState != FixState::NO_FIX;
}

void setInputEnabled(bool on) {
  if (on == g_inputEnabled) return;
  g_inputEnabled = on;
  g_betterSrc = LocationSource::NONE;
  LOCMGR_LOG("[LOC] input %s\n", on ? "ON" : "OFF");
  if (g_haveNow) update(g_lastNowMs);
}

bool inputEnabled() { return g_inputEnabled; }
LocationMode locationMode() { return g_mode; }

void invalidateSource(LocationSource src, uint32_t nowMs) {
  if (src == LocationSource::NONE) return;
  Candidate& c = cand(src);
  c.d.fixValid = false;
  c.d.updatedMs = nowMs;
  c.validCount = 0;
  c.seq++;
  c.d.seq = c.seq;
  if (g_haveNow) update(nowMs);
}

LocationData candidate(LocationSource src) { return cand(src).d; }

Status status() {
  Status s;
  s.mode = g_mode;
  s.inputEnabled = g_inputEnabled;
  s.source = g_selected;
  s.fixState = g_fixState;
  s.current = g_out;
  s.raw = g_raw;
  s.blended = g_blended;
  s.ageMs = (g_selected != LocationSource::NONE && g_fixState != FixState::NO_FIX)
                ? ageOf(g_lastNowMs, g_raw.updatedMs)
                : 0;
  s.switchCount = g_switchCount;
  s.lastSwitchMs = g_lastSwitchMs;
  s.lastJumpM = g_lastJumpM;
  s.lastJumpBlended = g_lastJumpBlended;
  return s;
}

FixState fixState() { return g_fixState; }
bool isFresh() { return g_fixState == FixState::FIX; }
bool isStale() { return g_fixState == FixState::STALE; }

uint32_t statusAgeMs() {
  if (g_selected == LocationSource::NONE || g_fixState == FixState::NO_FIX || !g_haveNow) return 0;
  return ageOf(g_lastNowMs, g_raw.updatedMs);
}

const char* modeName(LocationMode m) {
  switch (m) {
    case LocationMode::PHONE: return "PHONE";
    case LocationMode::GNSS: return "GNSS";
    default: return "AUTO";
  }
}

const char* sourceName(LocationSource s) {
  switch (s) {
    case LocationSource::PHONE: return "PHONE";
    case LocationSource::GNSS: return "GNSS";
    case LocationSource::SIM: return "SIM";
    default: return "NONE";
  }
}

const char* fixStateName(FixState s) {
  switch (s) {
    case FixState::FIX: return "FIX";
    case FixState::STALE: return "STALE";
    default: return "NO_FIX";
  }
}

const char* statusText() {
  if (g_fixState == FixState::NO_FIX || g_selected == LocationSource::NONE) return "NO FIX";
  if (g_selected == LocationSource::SIM) return "SIM";
  const bool stale = (g_fixState == FixState::STALE);
  if (g_mode == LocationMode::PHONE) return stale ? "PHONE STALE" : "PHONE FIX";
  if (g_mode == LocationMode::GNSS) return stale ? "GNSS STALE" : "GNSS FIX";
  // AUTO
  if (stale) return "AUTO STALE";
  return (g_selected == LocationSource::PHONE) ? "AUTO PHONE" : "AUTO GNSS";
}

}  // namespace locmgr
