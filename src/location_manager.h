#pragma once

#include <stdint.h>

/*
 * LocationManager (V0.5) - unified dual-source location management.
 *
 * Single point of truth for "where are we". The map, the top-bar badge and
 * the GPS dashboard read location ONLY from here; they no longer touch the
 * BLE (PHONE) or UART (GNSS) parse results directly.
 *
 *   setPhoneLocation()  pushed by the BLE NMEA parser (phone NUS write /
 *                       BLE NMEA bridge). Missing fields are marked
 *                       unavailable (hasXxx=false) - satellites/HDOP are
 *                       never taken from the phone stream.
 *   setGnssLocation()   pushed by the UART NMEA parser (PG-131F, GPIO21).
 *   setLocationMode()   PHONE / GNSS / AUTO (persisted in NVS loc_mode).
 *   getCurrentLocation()/getLocationSource()/isLocationValid()  read side.
 *
 * Modes:
 *   PHONE  only the phone (BLE) candidate is used
 *   GNSS   only the external GNSS (UART) candidate is used
 *   AUTO   valid > invalid, fresh > stale, quality (HDOP / satellites) only
 *          when both candidates report it and the other one is clearly
 *          better for a sustained period. No unconditional GNSS preference:
 *          the current source is kept while it stays fresh & valid
 *          (hysteresis), a source switch needs >= 2 valid fixes from the new
 *          source, and a 5 s dwell time protects against ping-pong.
 *
 * Freshness (mapcfg::kLocStaleMs / kLocInvalidMs):
 *   age <= 3 s            FIX (fresh)
 *   3 s < age <= 10 s     STALE (delayed, last position is kept)
 *   age > 10 s            invalid -> another valid source is used or NO FIX
 *
 * Continuity: when switching between two valid sources the displayed
 * position is linearly blended over kLocBlendMs if the jump is at most
 * kLocBlendMaxM (100 m); larger jumps switch directly (a blend would sweep
 * across the map). The raw candidate fix is always available in raw.
 *
 * PPS is NOT part of LocationData: PPS is a GNSS-module signal and is read
 * separately from gps_pps. A phone (BLE) location never inherits PPS state.
 */

namespace locmgr {

enum class LocationSource : uint8_t {
  NONE = 0,
  PHONE = 1,
  GNSS = 2,
  SIM = 3,   // bench simulation (config page), never a real receiver
};

enum class LocationMode : uint8_t {
  PHONE = 0,
  GNSS = 1,
  AUTO = 2,
};

enum class FixState : uint8_t {
  NO_FIX = 0,
  FIX = 1,
  STALE = 2,
};

struct LocationData {
  bool fixValid = false;
  double latitude = 0.0;
  double longitude = 0.0;
  float altitudeM = 0.0f;
  bool hasAltitude = false;
  float speedKmh = 0.0f;
  bool hasSpeed = false;
  float courseDeg = 0.0f;   // 0..359.9, degrees true
  bool hasCourse = false;
  uint8_t satellites = 0;
  bool hasSatellites = false;   // false for PHONE (never 0 pretending to be real)
  float hdop = 0.0f;
  bool hasHdop = false;         // false for PHONE
  uint32_t utcEpoch = 0;        // GPS UTC from NMEA RMC (seconds since 1970)
  bool hasUtc = false;
  LocationSource source = LocationSource::NONE;
  uint32_t updatedMs = 0;       // millis() when this fix reached the manager
  uint32_t seq = 0;             // increments on every push of this candidate
};

struct Status {
  LocationMode mode = LocationMode::AUTO;
  bool inputEnabled = true;     // false = "关闭输入" (legacy OFF)
  LocationSource source = LocationSource::NONE;
  FixState fixState = FixState::NO_FIX;
  LocationData current;         // displayed output (may be blended)
  LocationData raw;             // raw selected candidate fix
  bool blended = false;         // current position is inside a switch blend
  uint32_t ageMs = 0;           // age of raw fix at the last update
  uint32_t switchCount = 0;     // automatic/manual source switches (not first acquisition)
  uint32_t lastSwitchMs = 0;
  float lastJumpM = 0.0f;       // distance between the two sources at the last switch
  bool lastJumpBlended = false;
};

void begin();
void update(uint32_t nowMs);

// ---- required interface -------------------------------------------------
void setPhoneLocation(const LocationData& d, uint32_t nowMs);
void setGnssLocation(const LocationData& d, uint32_t nowMs);
void setLocationMode(LocationMode m);
LocationData getCurrentLocation();
LocationSource getLocationSource();
bool isLocationValid();   // FIX or STALE (a valid candidate at the current source)

// ---- extras -------------------------------------------------------------
void setSimLocation(const LocationData& d, uint32_t nowMs);
void setInputEnabled(bool on);          // legacy "关闭输入" switch
bool inputEnabled();
LocationMode locationMode();
void invalidateSource(LocationSource src, uint32_t nowMs);
LocationData candidate(LocationSource src);
Status status();
FixState fixState();
bool isFresh();                         // fixState == FIX
bool isStale();                         // fixState == STALE
uint32_t statusAgeMs();
const char* modeName(LocationMode m);
const char* sourceName(LocationSource s);
const char* fixStateName(FixState s);
// Combined badge text: "PHONE FIX" / "GNSS FIX" / "AUTO PHONE" / "AUTO GNSS" /
// "PHONE STALE" / "GNSS STALE" / "AUTO STALE" / "SIM" / "NO FIX".
const char* statusText();

}  // namespace locmgr
