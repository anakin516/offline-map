#include "nav_core.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

namespace nav {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kEarthR = 6371000.0;
inline double deg2rad(double d) { return d * kPi / 180.0; }
inline double rad2deg(double r) { return r * 180.0 / kPi; }
}  // namespace

double distanceM(double lat1, double lon1, double lat2, double lon2) {
  const double p1 = deg2rad(lat1);
  const double p2 = deg2rad(lat2);
  const double dLat = p2 - p1;
  const double dLon = deg2rad(lon2 - lon1);
  const double s1 = sin(dLat * 0.5);
  const double s2 = sin(dLon * 0.5);
  double a = s1 * s1 + cos(p1) * cos(p2) * s2 * s2;
  if (a < 0.0) a = 0.0;
  if (a > 1.0) a = 1.0;
  return 2.0 * kEarthR * asin(sqrt(a));
}

double initialBearingDeg(double lat1, double lon1, double lat2, double lon2) {
  const double p1 = deg2rad(lat1);
  const double p2 = deg2rad(lat2);
  const double dLon = deg2rad(lon2 - lon1);
  const double y = sin(dLon) * cos(p2);
  const double x = cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dLon);
  double b = rad2deg(atan2(y, x));
  if (b < 0.0) b += 360.0;
  if (b >= 360.0) b -= 360.0;
  return b;
}

float normalizeDeg360(float deg) {
  if (!(deg == deg)) return 0.0f;  // NaN
  float d = fmodf(deg, 360.0f);
  if (d < 0.0f) d += 360.0f;
  if (d >= 360.0f) d -= 360.0f;
  return d;
}

float normalizeDeg180(float deg) {
  float d = normalizeDeg360(deg + 180.0f) - 180.0f;
  if (d < -180.0f) d = -180.0f;
  return d;
}

const char* compass8Cn(float deg) {
  static const char* kDirs[8] = {"北", "东北", "东", "东南", "南", "西南", "西", "西北"};
  const float d = normalizeDeg360(deg);
  int idx = static_cast<int>((d + 22.5f) / 45.0f);
  idx &= 7;
  return kDirs[idx];
}

void turnHintCn(float relDeg, char* out, size_t n) {
  if (!out || n == 0) return;
  const float r = normalizeDeg180(relDeg);
  if (r >= -15.0f && r <= 15.0f) {
    snprintf(out, n, "直行");
  } else if (r > 0.0f) {
    snprintf(out, n, "右转 %.0f°", static_cast<double>(r));
  } else {
    snprintf(out, n, "左转 %.0f°", static_cast<double>(-r));
  }
}

const char* stateName(NavState s) {
  switch (s) {
    case NavState::NO_FIX: return "NO_FIX";
    case NavState::NAVIGATING: return "NAVIGATING";
    case NavState::ARRIVED: return "ARRIVED";
    default: return "IDLE";
  }
}

NavigationManager::NavigationManager() {}

void NavigationManager::setConfig(const NavConfig& c) {
  cfg_ = c;
  if (cfg_.arriveRadiusM < 5.0f) cfg_.arriveRadiusM = 5.0f;
  if (cfg_.arriveRadiusM > 5000.0f) cfg_.arriveRadiusM = 5000.0f;
  if (cfg_.arriveConfirmSamples < 1) cfg_.arriveConfirmSamples = 1;
  d_.arriveRadiusM = cfg_.arriveRadiusM;
}

void NavigationManager::setArriveRadiusM(float r) {
  if (r < 5.0f) r = 5.0f;
  if (r > 5000.0f) r = 5000.0f;
  cfg_.arriveRadiusM = r;
  d_.arriveRadiusM = r;
}

void NavigationManager::reset() {
  active_ = false;
  arrivedLatch_ = false;
  haveEval_ = false;
  lastEvalMs_ = 0;
  d_ = NavData{};
  d_.arriveRadiusM = cfg_.arriveRadiusM;
}

void NavigationManager::setTarget(uint32_t id, const char* name, double lat, double lon) {
  active_ = true;
  arrivedLatch_ = false;
  haveEval_ = false;
  lastEvalMs_ = 0;
  d_ = NavData{};
  d_.active = true;
  d_.targetId = id;
  strncpy(d_.targetName, name ? name : "", sizeof(d_.targetName) - 1);
  d_.targetName[sizeof(d_.targetName) - 1] = '\0';
  d_.targetLat = lat;
  d_.targetLon = lon;
  d_.arriveRadiusM = cfg_.arriveRadiusM;
  d_.state = NavState::NO_FIX;  // until the first fresh fix arrives
}

void NavigationManager::clearTarget() {
  reset();
}

void NavigationManager::update(uint32_t nowMs, const locmgr::Status& loc) {
  d_.updateMs = nowMs;
  d_.arriveRadiusM = cfg_.arriveRadiusM;
  d_.active = active_;
  if (!active_) {
    d_.state = NavState::IDLE;
    d_.hasPosition = false;
    d_.hasCourse = false;
    d_.hasSpeed = false;
    d_.hasSatellites = false;
    d_.hasHdop = false;
    d_.arrivalCount = 0;
    return;
  }
  const locmgr::LocationData& cur = loc.current;
  d_.source = loc.source;
  d_.fixAgeMs = loc.ageMs;
  d_.hasSatellites = cur.hasSatellites;
  d_.satellites = cur.satellites;
  d_.hasHdop = cur.hasHdop;
  d_.hdop = cur.hdop;

  const bool fresh = loc.inputEnabled && loc.fixState == locmgr::FixState::FIX && cur.fixValid &&
                     loc.source != locmgr::LocationSource::NONE && loc.ageMs <= cfg_.maxFixAgeMs;
  if (!fresh) {
    // No valid position: keep the target, never compute a distance from a stale
    // position and never count arrival samples.
    d_.state = NavState::NO_FIX;
    d_.hasPosition = false;
    d_.hasCourse = false;
    d_.hasSpeed = false;
    d_.arrivalCount = 0;
    arrivedLatch_ = false;
    return;
  }

  d_.hasPosition = true;
  d_.latitude = cur.latitude;
  d_.longitude = cur.longitude;
  d_.distanceM = distanceM(cur.latitude, cur.longitude, d_.targetLat, d_.targetLon);
  d_.bearingDeg = static_cast<float>(initialBearingDeg(cur.latitude, cur.longitude, d_.targetLat, d_.targetLon));
  d_.bearingDir = compass8Cn(d_.bearingDeg);
  d_.hasSpeed = cur.hasSpeed;
  d_.speedKmh = cur.hasSpeed ? cur.speedKmh : 0.0f;
  // COURSE is the GPS reported movement direction (RMC course), separate from
  // the bearing to the target. It is only valid while moving: when the
  // receiver reports a speed below minCourseSpeedKmh (standstill; course is
  // meaningless and often 0) the course is treated as unavailable -> the
  // arrow falls back to the absolute north-up bearing and no turn hint is shown.
  const bool movingEnough = !cur.hasSpeed || cur.speedKmh >= cfg_.minCourseSpeedKmh;
  d_.hasCourse = cur.hasCourse && movingEnough;
  d_.courseDeg = d_.hasCourse ? normalizeDeg360(cur.courseDeg) : 0.0f;
  if (d_.hasCourse) {
    d_.arrowRelDeg = normalizeDeg180(d_.bearingDeg - d_.courseDeg);  // up = course
  } else {
    d_.arrowRelDeg = normalizeDeg180(d_.bearingDeg);  // up = north
  }

  // ---- arrival evaluation (at most once per sampleIntervalMs) ----
  if (!haveEval_ || static_cast<uint32_t>(nowMs - lastEvalMs_) >= cfg_.sampleIntervalMs) {
    haveEval_ = true;
    lastEvalMs_ = nowMs;
    const bool qualityOk = (!cur.hasHdop || cur.hdop <= cfg_.maxHdopForArrival) &&
                           (!cur.hasSatellites || cur.satellites >= cfg_.minSatsForArrival);
    const bool within = d_.distanceM <= static_cast<double>(cfg_.arriveRadiusM);
    const bool qualified = qualityOk && within;
    if (qualified) {
      if (d_.arrivalCount < 1000) d_.arrivalCount++;
      if (!arrivedLatch_ && static_cast<int>(d_.arrivalCount) >= cfg_.arriveConfirmSamples) {
        arrivedLatch_ = true;
      }
    } else {
      if (!arrivedLatch_) {
        d_.arrivalCount = 0;  // not consecutive: reset while not arrived
      } else if (within) {
        // arrived but quality dropped: keep the latch, do not confirm more
      } else if (d_.distanceM > static_cast<double>(cfg_.arriveRadiusM) * cfg_.rearmFactor + cfg_.rearmExtraM) {
        // clearly moved away: re-arm and start counting again
        arrivedLatch_ = false;
        d_.arrivalCount = 0;
      } else {
        // between radius and re-arm boundary: drop the counter but keep latch
        d_.arrivalCount = 0;
      }
    }
  }
  d_.state = arrivedLatch_ ? NavState::ARRIVED : NavState::NAVIGATING;
}

}  // namespace nav
