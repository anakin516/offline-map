#pragma once

#include <stddef.h>
#include <stdint.h>

#include "location_manager.h"

/*
 * Straight-line navigation core (V0.7) - pure C++ (no Arduino), host-testable.
 *
 *  - distanceM():          Haversine distance (metres)
 *  - initialBearingDeg():  spherical initial bearing current -> target (0..360)
 *  - NavigationManager:    target + state (IDLE / NO_FIX / NAVIGATING / ARRIVED)
 *
 * BEARING (current position -> target) and COURSE (GPS movement direction,
 * LocationData.courseDeg) are computed and reported separately:
 *   bearingDeg   = direction to the target (independent of movement)
 *   courseDeg    = GPS reported heading (only when LocationData.hasCourse)
 *   arrowRelDeg  = arrow rotation for the screen: normalize180(bearing - course)
 *                  when a usable course is available (up = direction of travel,
 *                  + = turn right, - = turn left; 0 = straight), otherwise
 *                  the absolute bearing (up = north). NEVER derived from the
 *                  bearing in place of the course. A GPS course is only
 *                  treated as usable when it is reported AND the receiver is
 *                  moving (hasSpeed -> speedKmh >= minCourseSpeedKmh); at
 *                  standstill the course is ignored instead of assuming 0.
 *
 * Distance/arrival are only evaluated with a FRESH fix (LocationManager
 * fixState == FIX, age <= 3 s). STALE / NO_FIX / input off => state NO_FIX,
 * distance not computed (stale position is never used), arrival counter reset.
 *
 * Arrival: qualified sample = fresh fix + fixValid + (hdop <= 5 if reported) +
 * (satellites >= 4 if reported) + distance <= arriveRadiusM. Needs
 * arriveConfirmSamples (3) consecutive 1 s samples to latch ARRIVED. The
 * waypoint is never deleted. After ARRIVED, the latch is released only when a
 * qualified sample shows the distance clearly beyond radius*1.5 + 10 m.
 */

namespace nav {

double distanceM(double lat1, double lon1, double lat2, double lon2);
double initialBearingDeg(double lat1, double lon1, double lat2, double lon2);
float normalizeDeg360(float deg);
float normalizeDeg180(float deg);
const char* compass8Cn(float deg);  // 8-point Chinese direction

// Turn hint text from the relative angle (bearing - course, -180..180):
//   |rel| <= 15 deg -> "直行"
//   rel > 15 deg    -> "右转 N°"   (target is to the right of the travel direction)
//   rel < -15 deg   -> "左转 N°"
// Used ONLY when a GPS course is available (relative / course-up arrow);
// without course the arrow is north-up and no turn hint is shown.
void turnHintCn(float relDeg, char* out, size_t n);

enum class NavState : uint8_t {
  IDLE = 0,
  NO_FIX = 1,
  NAVIGATING = 2,
  ARRIVED = 3,
};
const char* stateName(NavState s);  // "IDLE" / "NO_FIX" / "NAVIGATING" / "ARRIVED"

struct NavConfig {
  float arriveRadiusM = 30.0f;
  int arriveConfirmSamples = 3;
  uint32_t sampleIntervalMs = 1000;
  float maxHdopForArrival = 5.0f;
  uint8_t minSatsForArrival = 4;
  float rearmFactor = 1.5f;
  float rearmExtraM = 10.0f;
  uint32_t maxFixAgeMs = 3000;
  // A reported GPS course is only trusted as a heading while moving: at
  // standstill (speed ~ 0) RMC course is meaningless (often 0) and must NOT
  // be used as COURSE -> the arrow falls back to the absolute north-up bearing.
  float minCourseSpeedKmh = 1.0f;
};

struct NavData {
  NavState state = NavState::IDLE;
  bool active = false;
  uint32_t targetId = 0;
  char targetName[24] = "";
  double targetLat = 0.0;
  double targetLon = 0.0;
  bool hasPosition = false;   // fresh FIX position available
  double latitude = 0.0;
  double longitude = 0.0;
  double distanceM = 0.0;     // valid when hasPosition
  float bearingDeg = 0.0f;    // current -> target, 0..360
  const char* bearingDir = "";  // 8-point CN direction of bearing
  bool hasCourse = false;     // GPS reported heading available
  float courseDeg = 0.0f;     // 0..360
  float arrowRelDeg = 0.0f;   // -180..180 for the arrow (see header comment)
  bool hasSpeed = false;
  float speedKmh = 0.0f;
  bool hasSatellites = false;
  uint8_t satellites = 0;
  bool hasHdop = false;
  float hdop = 0.0f;
  locmgr::LocationSource source = locmgr::LocationSource::NONE;
  uint32_t fixAgeMs = 0;
  uint32_t arrivalCount = 0;  // consecutive qualified arrival samples
  float arriveRadiusM = 30.0f;
  uint32_t updateMs = 0;
};

class NavigationManager {
 public:
  NavigationManager();
  void reset();
  void setConfig(const NavConfig& c);
  const NavConfig& config() const { return cfg_; }
  void setArriveRadiusM(float r);  // clamped 5 .. 5000 m
  void setTarget(uint32_t id, const char* name, double lat, double lon);
  void clearTarget();
  bool active() const { return active_; }
  void update(uint32_t nowMs, const locmgr::Status& loc);
  const NavData& data() const { return d_; }

 private:
  NavConfig cfg_;
  NavData d_;
  bool active_ = false;
  bool arrivedLatch_ = false;
  bool haveEval_ = false;
  uint32_t lastEvalMs_ = 0;
};

}  // namespace nav
