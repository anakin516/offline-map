#include "heading_filter.h"

#include <math.h>

namespace heading {

namespace {
constexpr float kDeg2Rad = 3.14159265358979323846f / 180.0f;
constexpr float kRad2Deg = 180.0f / 3.14159265358979323846f;

float clampAlpha(float a) {
  if (a < 0.0f) a = 0.0f;
  if (a > 1.0f) a = 1.0f;
  return a;
}
}  // namespace

float normalizeDeg360(float deg) {
  if (!(deg == deg)) return 0.0f;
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

bool headingForCourseUp(const Output& o, float& rotDeg) {
  if (!o.hasHeading) {
    rotDeg = 0.0f;
    return false;
  }
  rotDeg = normalizeDeg180(-o.headingDeg);
  return true;
}

void HeadingFilter::reset() {
  out_ = Output{};
  haveVec_ = false;
  vx_ = 0.0f;
  vy_ = 1.0f;
  haveLastMs_ = false;
  lastMs_ = 0;
  courseLost_ = false;
  courseLostSinceMs_ = 0;
  haveLastCourse_ = false;
  lastCourseDeg_ = 0.0f;
  jumpCandidateValid_ = false;
  jumpCandidateDeg_ = 0.0f;
  jumpCount_ = 0;
}

void HeadingFilter::update(uint32_t nowMs, bool freshFix, bool hasCourse, float courseDeg, bool hasSpeed,
                           float speedKmh) {
  uint32_t dtMs = 0;
  if (haveLastMs_) {
    const int32_t d = static_cast<int32_t>(nowMs - lastMs_);
    dtMs = d > 0 ? static_cast<uint32_t>(d) : 0;
  }
  lastMs_ = nowMs;
  haveLastMs_ = true;
  const float dtS = static_cast<float>(dtMs) / 1000.0f;

  const float spd = hasSpeed ? speedKmh : 0.0f;
  // ---- low-speed hysteresis state machine ----
  if (!out_.moving) {
    if (hasSpeed && spd >= cfg_.enterMovingKmh) out_.moving = true;
  } else {
    if (!hasSpeed || spd < cfg_.exitMovingKmh) out_.moving = false;
  }

  const bool courseUsable = freshFix && hasCourse && out_.moving;
  if (courseUsable) {
    courseLost_ = false;
    const float ch = normalizeDeg360(courseDeg);
    const float rad = ch * kDeg2Rad;
    const float hx = sinf(rad);
    const float hy = cosf(rad);
    if (!haveVec_) {
      // first heading after power-up: take the reported course as-is
      vx_ = hx;
      vy_ = hy;
      haveVec_ = true;
      jumpCandidateValid_ = false;
      jumpCount_ = 0;
      haveLastCourse_ = true;
      lastCourseDeg_ = ch;
      out_.headingDeg = ch;
    } else {
      // ---- abnormal jump gate: reject a single wild course sample unless
      //      jumpConfirmSamples consecutive consistent samples confirm it ----
      // The gate compares the reported course against the last ACCEPTED raw
      // course (not the rate-limited output) so a confirmed turn can proceed.
      const float curH = out_.headingDeg;
      const float delta = haveLastCourse_ ? normalizeDeg180(ch - lastCourseDeg_) : 0.0f;
      bool accept = true;
      if (haveLastCourse_ && fabsf(delta) > cfg_.jumpRejectDeg) {
        if (!jumpCandidateValid_ || fabsf(normalizeDeg180(ch - jumpCandidateDeg_)) > 30.0f) {
          jumpCandidateValid_ = true;
          jumpCandidateDeg_ = ch;
          jumpCount_ = 0;
        }
        if (jumpCount_ < 255) ++jumpCount_;
        if (jumpCount_ < cfg_.jumpConfirmSamples) {
          accept = false;  // suspect outlier: ignore this sample, keep the heading
        } else {
          // confirmed real large turn (e.g. U-turn): accept and reset the gate
          jumpCandidateValid_ = false;
          jumpCount_ = 0;
        }
      } else {
        jumpCandidateValid_ = false;
        jumpCount_ = 0;
      }

      if (accept) {
        haveLastCourse_ = true;
        lastCourseDeg_ = ch;
        if (dtMs > 0) {
          // unit-circle EMA: alpha from elapsed time, capped so a long pause does
          // not snap and a burst of fast updates does not over-smooth.
          float a = 1.0f - expf(-dtS / cfg_.timeConstS);
          if (a > cfg_.maxAlpha) a = cfg_.maxAlpha;
          a = clampAlpha(a);
          vx_ = vx_ * (1.0f - a) + hx * a;
          vy_ = vy_ * (1.0f - a) + hy * a;
          const float mag = sqrtf(vx_ * vx_ + vy_ * vy_);
          if (mag > 1e-4f) {
            vx_ /= mag;
            vy_ /= mag;
          } else {
            vx_ = hx;
            vy_ = hy;
          }
        }
        const float newH = normalizeDeg360(atan2f(vx_, vy_) * kRad2Deg);
        // output rate limit: never rotate the map faster than maxTurnRateDegPerS
        if (dtMs > 0) {
          const float maxStep = cfg_.maxTurnRateDegPerS * dtS;
          const float step = normalizeDeg180(newH - curH);
          float limitedH = newH;
          if (fabsf(step) > maxStep) {
            limitedH = normalizeDeg360(curH + (step > 0.0f ? maxStep : -maxStep));
          }
          out_.headingDeg = limitedH;
        }
      }
    }
    out_.hasHeading = true;
    out_.frozen = false;
    out_.fallingBackNorth = false;
    return;
  }

  // ---- not usable: never had a heading -> stay north ----
  if (!haveVec_) {
    out_.hasHeading = false;
    out_.headingDeg = 0.0f;
    out_.frozen = false;
    out_.fallingBackNorth = false;
    courseLost_ = false;
    return;
  }

  // ---- fresh fix + parked / low speed (moving == false):
  //      HOLD the last valid heading INDEFINITELY. No automatic fallback to
  //      north while parked (GPS course is unreliable at standstill). ----
  if (freshFix && !out_.moving) {
    out_.hasHeading = true;
    out_.frozen = true;
    out_.fallingBackNorth = false;
    courseLost_ = false;
    jumpCandidateValid_ = false;
    jumpCount_ = 0;
    return;
  }

  // ---- no valid fix (NO_FIX / STALE / input off) or moving without a
  //      reported course: hold for holdMs, then ease back to north ----
  if (!courseLost_) {
    courseLost_ = true;
    courseLostSinceMs_ = nowMs;
  }
  const uint32_t lostFor = static_cast<uint32_t>(nowMs - courseLostSinceMs_);
  if (lostFor < cfg_.holdMs) {
    out_.hasHeading = true;
    out_.frozen = true;
    out_.fallingBackNorth = false;
    return;
  }
  out_.hasHeading = true;
  out_.frozen = false;
  out_.fallingBackNorth = true;
  if (dtMs > 0) {
    float a = 1.0f - expf(-dtS / cfg_.northEaseTimeConstS);
    a = clampAlpha(a);
    vx_ = vx_ * (1.0f - a);
    vy_ = vy_ * (1.0f - a) + 1.0f * a;
    const float mag = sqrtf(vx_ * vx_ + vy_ * vy_);
    if (mag > 1e-4f) {
      vx_ /= mag;
      vy_ /= mag;
    } else {
      vx_ = 0.0f;
      vy_ = 1.0f;
    }
  }
  const float h = normalizeDeg180(atan2f(vx_, vy_) * kRad2Deg);
  if (fabsf(h) < cfg_.northDoneDeg) {
    // fully north again: from now on the map is simply North Up (no heading)
    haveVec_ = false;
    haveLastCourse_ = false;
    vx_ = 0.0f;
    vy_ = 1.0f;
    out_.hasHeading = false;
    out_.headingDeg = 0.0f;
    out_.fallingBackNorth = false;
  } else {
    out_.headingDeg = normalizeDeg360(h);
  }
}

}  // namespace heading
