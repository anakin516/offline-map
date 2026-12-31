#pragma once

#include <stdint.h>

/*
 * Heading filter (V0.8) - pure C++ (no Arduino), host-testable.
 *
 *  - angle-domain smoothing on the unit circle (vx = sin h, vy = cos h, EMA)
 *    so 359 deg <-> 0 deg / 1 deg never jump across the wrap-around.
 *  - course source: ONLY the GPS course (NMEA RMC ground track) supplied by
 *    LocationManager. No magnetometer / compass is simulated and no other
 *    value (e.g. target bearing) is ever used as a heading.
 *  - low-speed anti-jitter with hysteresis: the "moving" state is entered at
 *    >= enterMovingKmh (1.5) and left below exitMovingKmh (0.5). While not
 *    moving the heading is FROZEN (never updated from a noisy standstill
 *    course, and never replaced by 0).
 *  - PARKED / LOW SPEED: as long as the fix is fresh, the last valid heading
 *    is held INDEFINITELY (no automatic return to north while parked).
 *  - abnormal course jumps: a reported course that differs from the current
 *    filtered heading by more than jumpRejectDeg (120 deg) is treated as a
 *    suspect sample and ignored unless jumpConfirmSamples (3) consecutive
 *    consistent samples confirm it (real U-turn); accepted changes are rate
 *    limited to maxTurnRateDegPerS (120 deg/s) so the map never snaps/jitters.
 *  - missing / invalid heading policy:
 *      never had a heading               -> hasHeading = false (map stays North Up)
 *      fresh fix + not moving (parked)   -> frozen last heading, held indefinitely
 *      no fresh fix (NO_FIX / STALE) or
 *      moving without a reported course  -> hold the last heading for holdMs
 *                                           (5 s), then ease back to north
 *                                           (fallingBackNorth = true) until it
 *                                           reaches 0 and hasHeading becomes false.
 *    When a usable course returns (fresh fix, course reported, moving) the
 *    filter re-acquires immediately.
 *
 * The filter output is the smoothed GPS COURSE (movement direction, 0 = north,
 * clockwise). The map rotation for Course Up is rotDeg = -headingDeg.
 */

namespace heading {

struct Config {
  float enterMovingKmh = 1.5f;    // moving state starts at/above this speed
  float exitMovingKmh = 0.5f;     // moving state ends below this speed (hysteresis)
  float timeConstS = 0.7f;        // unit-vector EMA time constant (smoothing)
  float maxAlpha = 0.6f;          // max smoothing factor per update
  uint32_t holdMs = 5000;         // hold a valid heading this long when fix is lost / moving without course (NOT used while parked with fresh fix)
  float northEaseTimeConstS = 1.2f;  // ease back to north after holdMs
  float northDoneDeg = 0.5f;      // |heading| below this -> back to north, hasHeading = false
  float jumpRejectDeg = 120.0f;   // suspect course jump threshold (deg) vs current filtered heading
  uint8_t jumpConfirmSamples = 3; // consecutive consistent suspect samples before accepting a real large turn
  float maxTurnRateDegPerS = 120.0f;  // output heading rate limit (deg/s)
};

struct Output {
  bool hasHeading = false;       // a usable filtered heading exists
  float headingDeg = 0.0f;       // 0..360, 0 = north, clockwise
  bool frozen = false;           // low-speed / short hold: keep last heading
  bool fallingBackNorth = false; // course/fix lost beyond holdMs: easing to 0
  bool moving = false;           // hysteresis moving state
};

class HeadingFilter {
 public:
  explicit HeadingFilter(const Config& cfg = Config()) : cfg_(cfg) {}
  void reset();
  // Call from the main loop. freshFix = LocationManager FIX & fixValid & input enabled.
  void update(uint32_t nowMs, bool freshFix, bool hasCourse, float courseDeg, bool hasSpeed, float speedKmh);
  const Output& out() const { return out_; }
  const Config& config() const { return cfg_; }
  void setConfig(const Config& c) { cfg_ = c; }

 private:
  Config cfg_;
  Output out_;
  bool haveVec_ = false;
  float vx_ = 0.0f;  // sin(heading): east component
  float vy_ = 1.0f;  // cos(heading): north component
  bool haveLastMs_ = false;
  uint32_t lastMs_ = 0;
  bool courseLost_ = false;
  uint32_t courseLostSinceMs_ = 0;
  // last accepted raw course (jump gate reference, independent of rate-limited output)
  bool haveLastCourse_ = false;
  float lastCourseDeg_ = 0.0f;
  // suspect-jump confirmation
  bool jumpCandidateValid_ = false;
  float jumpCandidateDeg_ = 0.0f;
  uint8_t jumpCount_ = 0;
};

float normalizeDeg360(float deg);
float normalizeDeg180(float deg);
bool headingForCourseUp(const Output& o, float& rotDeg);  // true when heading drives rotation (rot = -heading)

}  // namespace heading
