/*
 * Host unit test for V0.8:
 *   src/map_math.cpp      ViewTransform (rotation-aware world<->screen mapping)
 *   src/heading_filter.cpp HeadingFilter (angle-domain smoothing, low-speed hysteresis, north fallback)
 *
 *   g++ -std=c++11 -Wall -Wextra -Isrc -Iinclude tools/host_test_map_view.cpp \
 *       src/map_math.cpp src/heading_filter.cpp -o test_map_view.exe
 *   ./test_map_view.exe
 */
#include "heading_filter.h"
#include "map_math.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, msg)                           \
  do {                                             \
    if (cond) {                                    \
      g_pass++;                                    \
    } else {                                       \
      g_fail++;                                    \
      printf("FAIL line %d: %s\n", __LINE__, msg); \
    }                                              \
  } while (0)

using mapmath::ViewTransform;

static const double kPi = 3.14159265358979323846;
static const double kAX = 240.0, kAY = 152.0;
static const int kZoom = 15;

static ViewTransform mkView(double lon, double lat, double rot, double ax = kAX, double ay = kAY) {
  ViewTransform v;
  mapmath::viewMake(v, lon, lat, kZoom, rot, ax, ay);
  return v;
}

// independent reference forward transform (plain trig)
static void refForward(const ViewTransform& v, double wx, double wy, double& sx, double& sy) {
  const double r = v.rotDeg * kPi / 180.0;
  const double dx = wx - v.cwx, dy = wy - v.cwy;
  sx = v.anchorX + dx * cos(r) - dy * sin(r);
  sy = v.anchorY + dx * sin(r) + dy * cos(r);
}

static bool pointInScreenQuad(double sx, double sy, const ViewTransform& v, double w0x, double w0y, double w1x,
                              double w1y) {
  // A screen point is inside the transformed tile iff its inverse world point is inside the world rect.
  double wx = 0.0, wy = 0.0;
  if (!mapmath::viewScreenToWorld(v, sx, sy, wx, wy)) return false;
  return wx >= w0x && wx <= w1x && wy >= w0y && wy <= w1y;
}

int main() {
  const double cLon = 114.695000, cLat = 38.272000;

  // =====================================================================
  // A. ViewTransform: center, round trips, rotations
  // =====================================================================
  const double rots[] = {0.0, 90.0, 180.0, 270.0, 45.0, 37.5, -125.0, -90.0, 359.0};
  for (size_t ri = 0; ri < sizeof(rots) / sizeof(rots[0]); ++ri) {
    const double rot = rots[ri];
    ViewTransform v = mkView(cLon, cLat, rot);
    CHECK(v.valid, "view: valid");
    // center maps exactly to the anchor for every rotation
    double sx = 0.0, sy = 0.0;
    CHECK(mapmath::viewLonLatToScreen(v, cLon, cLat, sx, sy), "view: center project");
    CHECK(fabs(sx - kAX) < 1e-6 && fabs(sy - kAY) < 1e-6, "view: center -> anchor for any rotation");
    // round trips
    const double dLats[4] = {0.001, -0.002, 0.0005, -0.0007};
    const double dLons[4] = {0.0015, -0.001, -0.002, 0.003};
    for (int k = 0; k < 4; ++k) {
      const double lon = cLon + dLons[k], lat = cLat + dLats[k];
      double px = 0.0, py = 0.0;
      CHECK(mapmath::viewLonLatToScreen(v, lon, lat, px, py), "view: lonlat->screen");
      double lon2 = 0.0, lat2 = 0.0;
      CHECK(mapmath::viewScreenToLonLat(v, px, py, lon2, lat2), "view: screen->lonlat");
      CHECK(fabs(lon2 - lon) < 1e-9 && fabs(lat2 - lat) < 1e-9, "view: reverse round trip < 1e-9 deg");
      // world round trip
      double wx = 0.0, wy = 0.0, wx2 = 0.0, wy2 = 0.0, px2 = 0.0, py2 = 0.0;
      mapmath::lonLatToWorldPixel(lon, lat, kZoom, wx, wy);
      CHECK(mapmath::viewWorldToScreen(v, wx, wy, px2, py2), "view: world->screen");
      CHECK(fabs(px2 - px) < 1e-9 && fabs(py2 - py) < 1e-9, "view: lonlat->screen == world->screen");
      CHECK(mapmath::viewScreenToWorld(v, px, py, wx2, wy2), "view: screen->world");
      CHECK(fabs(wx2 - wx) < 1e-6 && fabs(wy2 - wy) < 1e-6, "view: screen->world round trip");
    }
    // distance from the anchor is rotation invariant
    double wx = 0.0, wy = 0.0;
    mapmath::lonLatToWorldPixel(cLon + 0.002, cLat - 0.001, kZoom, wx, wy);
    mapmath::viewWorldToScreen(v, wx, wy, sx, sy);
    const double d0 = hypot(wx - v.cwx, wy - v.cwy);
    const double d1 = hypot(sx - kAX, sy - kAY);
    CHECK(fabs(d0 - d1) < 1e-6, "view: rotation preserves distance from anchor");
  }

  // direction expectations (north / east on screen) per rotation
  {
    ViewTransform v0 = mkView(cLon, cLat, 0.0);
    double sx = 0.0, sy = 0.0;
    mapmath::viewLonLatToScreen(v0, cLon, cLat + 0.001, sx, sy);  // north
    CHECK(fabs(sx - kAX) < 1e-6 && sy < kAY, "rot0: north is up");
    mapmath::viewLonLatToScreen(v0, cLon + 0.001, cLat, sx, sy);  // east
    CHECK(sx > kAX && fabs(sy - kAY) < 1e-6, "rot0: east is right");

    ViewTransform v90 = mkView(cLon, cLat, 90.0);
    mapmath::viewLonLatToScreen(v90, cLon, cLat + 0.001, sx, sy);  // north -> right for clockwise map rotation
    CHECK(sx > kAX && fabs(sy - kAY) < 1e-6, "rot90: north is right (clockwise rotation)");
    mapmath::viewLonLatToScreen(v90, cLon + 0.001, cLat, sx, sy);  // east -> down
    CHECK(fabs(sx - kAX) < 1e-6 && sy > kAY, "rot90: east is down");

    ViewTransform v180 = mkView(cLon, cLat, 180.0);
    mapmath::viewLonLatToScreen(v180, cLon, cLat + 0.001, sx, sy);
    CHECK(fabs(sx - kAX) < 1e-6 && sy > kAY, "rot180: north is down");
    mapmath::viewLonLatToScreen(v180, cLon + 0.001, cLat, sx, sy);
    CHECK(sx < kAX && fabs(sy - kAY) < 1e-6, "rot180: east is left");

    ViewTransform v270 = mkView(cLon, cLat, 270.0);
    mapmath::viewLonLatToScreen(v270, cLon, cLat + 0.001, sx, sy);
    CHECK(sx < kAX && fabs(sy - kAY) < 1e-6, "rot270: north is left");
    mapmath::viewLonLatToScreen(v270, cLon + 0.001, cLat, sx, sy);
    CHECK(fabs(sx - kAX) < 1e-6 && sy < kAY, "rot270: east is up");

    // Course Up: heading east (90 deg) -> rot = -90 -> travel direction (east) is UP, north is LEFT
    float rot = 0.0f;
    heading::Output ho;
    ho.hasHeading = true;
    ho.headingDeg = 90.0f;
    CHECK(heading::headingForCourseUp(ho, rot), "courseup: heading available");
    CHECK(fabs(rot + 90.0f) < 1e-4f, "courseup: heading 90 -> rot -90");
    ViewTransform vc = mkView(cLon, cLat, rot);
    mapmath::viewLonLatToScreen(vc, cLon + 0.001, cLat, sx, sy);  // east
    CHECK(fabs(sx - kAX) < 1e-6 && sy < kAY, "courseup(90): east (travel direction) is up");
    mapmath::viewLonLatToScreen(vc, cLon, cLat + 0.001, sx, sy);  // north
    CHECK(sx < kAX && fabs(sy - kAY) < 1e-6, "courseup(90): north is left");
    // heading north (0) -> rot 0 -> unchanged North Up
    ho.headingDeg = 0.0f;
    CHECK(heading::headingForCourseUp(ho, rot) && fabs(rot) < 1e-4f, "courseup: heading 0 -> rot 0");
    // heading 350 -> rot normalized +10 (shortest)
    ho.headingDeg = 350.0f;
    heading::headingForCourseUp(ho, rot);
    CHECK(fabs(rot - 10.0f) < 1e-3f, "courseup: heading 350 -> rot +10 (normalized shortest)");
    ho.hasHeading = false;
    CHECK(!heading::headingForCourseUp(ho, rot) && rot == 0.0f, "courseup: no heading -> rot 0 (north up)");
  }

  // =====================================================================
  // B. layer consistency: tiles / waypoints / track points / nav line / marker use one transform
  // =====================================================================
  for (size_t ri = 0; ri < sizeof(rots) / sizeof(rots[0]); ++ri) {
    const double rot = rots[ri];
    ViewTransform v = mkView(cLon, cLat, rot);
    const double ws = mapmath::worldSize(kZoom);
    const double degToWx = ws / 360.0;
    // a waypoint at an arbitrary offset
    const double wLon = cLon - 0.0011, wLat = cLat + 0.0009;
    double wpsx = 0.0, wpsy = 0.0;
    CHECK(mapmath::viewLonLatToScreen(v, wLon, wLat, wpsx, wpsy), "layers: waypoint project");
    // GPS marker: LocationData lat/lon -> same transform
    double gpsx = 0.0, gpsy = 0.0;
    mapmath::viewLonLatToScreen(v, cLon + 0.0004, cLat - 0.0003, gpsx, gpsy);
    // tile under the waypoint: the tile rect in screen space must contain the waypoint screen position
    double wwx = 0.0, wwy = 0.0;
    mapmath::lonLatToWorldPixel(wLon, wLat, kZoom, wwx, wwy);
    const int tx = static_cast<int>(floor(wwx / 256.0)), ty = static_cast<int>(floor(wwy / 256.0));
    CHECK(pointInScreenQuad(wpsx, wpsy, v, tx * 256.0, ty * 256.0, (tx + 1) * 256.0, (ty + 1) * 256.0),
          "layers: waypoint screen point lies inside its tile quad");
    // tile center projected to screen equals the rotated tile blit pivot: forward of world center
    double tcx = 0.0, tcy = 0.0, rcx = 0.0, rcy = 0.0;
    mapmath::viewWorldToScreen(v, tx * 256.0 + 128.0, ty * 256.0 + 128.0, tcx, tcy);
    refForward(v, tx * 256.0 + 128.0, ty * 256.0 + 128.0, rcx, rcy);
    CHECK(fabs(tcx - rcx) < 1e-9 && fabs(tcy - rcy) < 1e-9, "layers: tile pivot == reference rotation matrix");
    // track point: the renderer computes wx from lon (degToWx) and wy from the cached world-Y
    const double trLon = cLon + 0.0007, trLat = cLat + 0.0006;
    double trwy = mapmath::latToWorldY(trLat, kZoom);
    double trwx = (trLon + 180.0) * degToWx;
    double tsx = 0.0, tsy = 0.0, rsx = 0.0, rsy = 0.0;
    mapmath::viewWorldToScreen(v, trwx, trwy, tsx, tsy);
    refForward(v, trwx, trwy, rsx, rsy);
    CHECK(fabs(tsx - rsx) < 1e-9 && fabs(tsy - rsy) < 1e-9, "layers: track renderer formula == view transform");
    double tx2 = 0.0, ty2 = 0.0;
    mapmath::viewLonLatToScreen(v, trLon, trLat, tx2, ty2);
    CHECK(fabs(tx2 - tsx) < 1e-6 && fabs(ty2 - tsy) < 1e-6, "layers: track point == waypoint/marker transform");
    // navigation line endpoints: current position & target use the same transform
    double nsx = 0.0, nsy = 0.0;
    mapmath::viewLonLatToScreen(v, wLon, wLat, nsx, nsy);
    CHECK(fabs(nsx - wpsx) < 1e-9 && fabs(nsy - wpsy) < 1e-9, "layers: nav line target == waypoint position");
    // long-press inverse: a screen point -> lon/lat -> forward again is identical (same transform both ways)
    const double pressX = 321.0, pressY = 87.0;
    double lon = 0.0, lat = 0.0, back = 0.0, backY = 0.0;
    CHECK(mapmath::viewScreenToLonLat(v, pressX, pressY, lon, lat), "layers: screen->lonlat");
    CHECK(mapmath::viewLonLatToScreen(v, lon, lat, back, backY), "layers: lonlat->screen back");
    CHECK(fabs(back - pressX) < 1e-6 && fabs(backY - pressY) < 1e-6, "layers: long-press inverse exact");
    // hit test: inverse of waypoint screen point lands within 1e-9 deg of the waypoint
    double hl = 0.0, hla = 0.0;
    mapmath::viewScreenToLonLat(v, wpsx, wpsy, hl, hla);
    CHECK(fabs(hl - wLon) < 1e-9 && fabs(hla - wLat) < 1e-9, "layers: hit-test inverse recovers waypoint coords");
  }

  // =====================================================================
  // C. rotated visible world AABB covers all visible tiles
  // =====================================================================
  for (size_t ri = 0; ri < sizeof(rots) / sizeof(rots[0]); ++ri) {
    const double rot = rots[ri];
    ViewTransform v = mkView(cLon, cLat, rot);
    const double vx0 = 0.0, vy0 = 28.0, vx1 = 480.0, vy1 = 276.0;
    double minWx = 0.0, minWy = 0.0, maxWx = 0.0, maxWy = 0.0;
    CHECK(mapmath::viewScreenRectToWorldAabb(v, vx0, vy0, vx1, vy1, minWx, minWy, maxWx, maxWy), "aabb: ok");
    const int minTx = static_cast<int>(floor(minWx / 256.0)), maxTx = static_cast<int>(floor(maxWx / 256.0));
    const int minTy = static_cast<int>(floor(minWy / 256.0)), maxTy = static_cast<int>(floor(maxWy / 256.0));
    bool allInside = true;
    for (double sy = vy0 + 0.5; sy < vy1; sy += 16.0) {
      for (double sx = vx0 + 0.5; sx < vx1; sx += 16.0) {
        double wx = 0.0, wy = 0.0;
        mapmath::viewScreenToWorld(v, sx, sy, wx, wy);
        if (wx < minWx - 1e-6 || wx > maxWx + 1e-6 || wy < minWy - 1e-6 || wy > maxWy + 1e-6) allInside = false;
        const int ttx = static_cast<int>(floor(wx / 256.0)), tty = static_cast<int>(floor(wy / 256.0));
        if (ttx < minTx || ttx > maxTx || tty < minTy || tty > maxTy) allInside = false;
      }
    }
    CHECK(allInside, "aabb: every visible screen sample maps inside the computed tile range");
    // at rotation 0 the AABB tile range matches the legacy visibleTileRange()
    if (rot == 0.0) {
      int lMinX = 0, lMaxX = 0, lMinY = 0, lMaxY = 0;
      mapmath::visibleTileRange(cLon, cLat, kZoom, 0, 28, 480, 276 - 28, kAX, kAY, lMinX, lMaxX, lMinY, lMaxY);
      CHECK(minTx == lMinX && maxTx == lMaxX && minTy == lMinY && maxTy == lMaxY,
            "aabb: rot0 range == legacy visibleTileRange");
    }
    // the AABB is not absurdly larger than the rotated view rect (diagonal bound)
    const double diag = hypot(480.0, 248.0);
    CHECK((maxWx - minWx) <= diag + 2.0 && (maxWy - minWy) <= diag + 2.0, "aabb: bounded by view diagonal");
  }

  // =====================================================================
  // D. pan under rotation: content follows the finger
  // =====================================================================
  for (size_t ri = 0; ri < sizeof(rots) / sizeof(rots[0]); ++ri) {
    const double rot = rots[ri];
    ViewTransform v = mkView(cLon, cLat, rot);
    double s0x = 0.0, s0y = 0.0;
    mapmath::viewLonLatToScreen(v, cLon + 0.0013, cLat - 0.0009, s0x, s0y);
    const double dx = 13.0, dy = -7.0;
    double dWx = 0.0, dWy = 0.0;
    mapmath::viewPanWorldDelta(rot, dx, dy, dWx, dWy);
    const double ncwx = v.cwx - dWx, ncwy = v.cwy - dWy;
    double nLon = 0.0, nLat = 0.0;
    CHECK(mapmath::worldPixelToLonLat(ncwx, ncwy, kZoom, nLon, nLat), "pan: new center back to lonlat");
    ViewTransform v2 = mkView(nLon, nLat, rot);
    CHECK(fabs(v2.cwx - ncwx) < 1e-6 && fabs(v2.cwy - ncwy) < 1e-6, "pan: center restored");
    double s1x = 0.0, s1y = 0.0;
    mapmath::viewLonLatToScreen(v2, cLon + 0.0013, cLat - 0.0009, s1x, s1y);
    CHECK(fabs((s1x - s0x) - dx) < 1e-3 && fabs((s1y - s0y) - dy) < 1e-3, "pan: fixed point moves exactly by drag delta");
  }
  {
    ViewTransform bad;
    CHECK(!mapmath::viewMake(bad, cLon, cLat, -1, 0.0, kAX, kAY), "view: invalid zoom rejected");
    ViewTransform cur = mkView(cLon, cLat, 0.0);
    double wdx = 0.0, wdy = 0.0;
    mapmath::viewPanWorldDelta(0.0, 5.0, -3.0, wdx, wdy);
    CHECK(wdx == 5.0 && wdy == -3.0, "pan: rot0 delta is identity");
    (void)cur;
  }

  // =====================================================================
  // E. HeadingFilter: smoothing in the angle domain
  // =====================================================================
  {
    heading::HeadingFilter f;
    uint32_t t = 1000;
    // never moving -> no heading, never a fake 0
    for (int i = 0; i < 10; ++i) {
      t += 100;
      f.update(t, true, true, 90.0f, true, 0.2f);
    }
    CHECK(!f.out().hasHeading && f.out().headingDeg == 0.0f && !f.out().moving, "hf: standstill never acquires heading");
    // start moving with course 90
    t += 100;
    f.update(t, true, true, 90.0f, true, 10.0f);
    CHECK(f.out().hasHeading && f.out().moving, "hf: acquire while moving");
    CHECK(fabs(f.out().headingDeg - 90.0f) < 0.01f, "hf: first sample = course");
    // 350 -> 10 wrap: no jump through 180; every fitted step is small
    heading::HeadingFilter g;
    t = 0;
    for (int i = 0; i < 30; ++i) {
      t += 100;
      g.update(t, true, true, 350.0f, true, 10.0f);
    }
    CHECK(fabs(heading::normalizeDeg180(g.out().headingDeg - 350.0f)) < 1.0f, "hf: settled at 350");
    float prev = g.out().headingDeg;
    float maxStep = 0.0f;
    for (int i = 0; i < 30; ++i) {
      t += 100;
      g.update(t, true, true, 10.0f, true, 10.0f);  // course jumps across 0
      const float step = fabsf(heading::normalizeDeg180(g.out().headingDeg - prev));
      if (step > maxStep) maxStep = step;
      prev = g.out().headingDeg;
    }
    CHECK(maxStep < 20.0f, "hf: 350->10 transition has no large angular jump");
    CHECK(fabs(heading::normalizeDeg180(g.out().headingDeg - 10.0f)) < 6.0f, "hf: converges to 10 within ~3 s");
    CHECK(g.out().headingDeg > 340.0f || g.out().headingDeg < 30.0f, "hf: path stays around the 0 wrap");
    // alternate 359/1 (noisy around north): output stays near north, never flips to 180
    heading::HeadingFilter n;
    t = 0;
    for (int i = 0; i < 60; ++i) {
      t += 100;
      n.update(t, true, true, (i & 1) ? 1.0f : 359.0f, true, 8.0f);
    }
    double d = heading::normalizeDeg180(n.out().headingDeg);
    CHECK(fabs(d) <= 3.0f, "hf: 359/1 jitter averages to north (not 180)");
    CHECK(n.out().hasHeading, "hf: jitter keeps heading");
  }
  {
    // smoothing is not sluggish: 90 deg step reaches < 15% after 1.5 s (10 Hz)
    heading::HeadingFilter f;
    uint32_t t = 0;
    for (int i = 0; i < 40; ++i) {
      t += 100;
      f.update(t, true, true, 0.0f, true, 10.0f);
    }
    for (int i = 0; i < 15; ++i) {
      t += 100;
      f.update(t, true, true, 90.0f, true, 10.0f);
    }
    CHECK(f.out().headingDeg > 90.0f - 90.0f * 0.15f, "hf: step nearly complete after 1.5 s (no long tail)");
    CHECK(f.out().headingDeg < 90.0f - 2.0f, "hf: still smoothed (not already snapped on the first sample)");
  }

  // =====================================================================
  // F. low-speed anti-jitter hysteresis
  // =====================================================================
  {
    heading::HeadingFilter f;
    uint32_t t = 0;
    for (int i = 0; i < 5; ++i) {
      t += 100;
      f.update(t, true, true, 80.0f, true, 10.0f);
    }
    CHECK(f.out().moving && !f.out().frozen && fabs(f.out().headingDeg - 80.0f) < 1.0f, "hyst: moving at 10 km/h");
    // between exit (0.5) and enter (1.5) while already moving -> stays moving, keeps updating
    for (int i = 0; i < 20; ++i) {
      t += 100;
      f.update(t, true, true, 100.0f, true, 1.0f);
    }
    CHECK(f.out().moving && !f.out().frozen, "hyst: 1.0 km/h keeps moving state (hysteresis)");
    CHECK(fabs(heading::normalizeDeg180(f.out().headingDeg - 100.0f)) < 5.0f, "hyst: heading updated while 1.0 km/h + moving");
    // drop below exit (0.5): freeze the heading even if the reported course changes
    const float frozenAt = f.out().headingDeg;
    for (int i = 0; i < 20; ++i) {
      t += 100;
      f.update(t, true, true, 200.0f, true, 0.4f);
    }
    CHECK(!f.out().moving && f.out().frozen, "hyst: 0.4 km/h -> frozen");
    CHECK(fabs(f.out().headingDeg - frozenAt) < 1e-4f, "hyst: heading frozen while slow (course 200 ignored)");
    CHECK(f.out().hasHeading, "hyst: frozen heading still usable");
    // 1.0 km/h from stopped (below enter 1.5): must NOT restart
    for (int i = 0; i < 10; ++i) {
      t += 100;
      f.update(t, true, true, 200.0f, true, 1.0f);
    }
    CHECK(!f.out().moving && f.out().frozen && fabs(f.out().headingDeg - frozenAt) < 1e-4f,
          "hyst: 1.0 km/h does not restart from stop (enter threshold 1.5)");
    // 1.6 km/h: re-enters moving and updates again
    for (int i = 0; i < 30; ++i) {
      t += 100;
      f.update(t, true, true, 200.0f, true, 1.6f);
    }
    CHECK(f.out().moving && !f.out().frozen && fabs(heading::normalizeDeg180(f.out().headingDeg - 200.0f)) < 10.0f,
          "hyst: 1.6 km/h re-enters moving and updates");
  }

  // =====================================================================
  // G. no fix / no course policy: freeze -> after holdMs ease back to north -> no heading
  // =====================================================================
  {
    heading::HeadingFilter f;
    uint32_t t = 0;
    for (int i = 0; i < 20; ++i) {
      t += 100;
      f.update(t, true, true, 123.0f, true, 10.0f);
    }
    const float h0 = f.out().headingDeg;
    CHECK(fabs(heading::normalizeDeg180(h0 - 123.0f)) < 2.0f, "policy: heading ~123");
    // fix lost (NO_FIX): frozen for holdMs
    for (int i = 0; i < 40; ++i) {  // 4 s
      t += 100;
      f.update(t, false, false, 0.0f, false, 0.0f);
    }
    CHECK(f.out().hasHeading && f.out().frozen && !f.out().fallingBackNorth, "policy: hold last heading < 5 s");
    CHECK(fabs(f.out().headingDeg - h0) < 1e-4f, "policy: heading unchanged during hold");
    // after > 5 s: ease back to north (shortest path from 123 is decreasing)
    for (int i = 0; i < 12; ++i) {
      t += 100;
      f.update(t, false, false, 0.0f, false, 0.0f);
    }
    CHECK(f.out().fallingBackNorth && !f.out().frozen, "policy: after holdMs -> falling back north");
    CHECK(f.out().headingDeg < h0 && f.out().headingDeg > 1.0f, "policy: heading eases down toward north");
    for (int i = 0; i < 120; ++i) {
      t += 100;
      f.update(t, false, false, 0.0f, false, 0.0f);
    }
    CHECK(!f.out().hasHeading && f.out().headingDeg == 0.0f && !f.out().fallingBackNorth,
          "policy: fully back north -> hasHeading false");
    // re-acquire when moving with a course again
    for (int i = 0; i < 20; ++i) {
      t += 100;
      f.update(t, true, true, 270.0f, true, 12.0f);
    }
    CHECK(f.out().hasHeading && !f.out().frozen && fabs(heading::normalizeDeg180(f.out().headingDeg + 90.0f)) < 3.0f,
          "policy: re-acquire heading 270 after fallback");
  }
  {
    // course missing (but fresh fix, moving): same hold -> north fallback
    heading::HeadingFilter f;
    uint32_t t = 0;
    for (int i = 0; i < 20; ++i) {
      t += 100;
      f.update(t, true, true, 45.0f, true, 10.0f);
    }
    for (int i = 0; i < 20; ++i) {
      t += 100;
      f.update(t, true, false, 0.0f, true, 10.0f);  // no course reported
    }
    CHECK(f.out().frozen && f.out().fallingBackNorth == false, "policy: no course -> hold");
    for (int i = 0; i < 100; ++i) {
      t += 100;
      f.update(t, true, false, 0.0f, true, 10.0f);
    }
    CHECK(!f.out().hasHeading && f.out().headingDeg == 0.0f, "policy: no course beyond hold -> north, no heading");
    // course returns before the hold expires -> no fallback, resumes
    heading::HeadingFilter r;
    t = 0;
    for (int i = 0; i < 20; ++i) {
      t += 100;
      r.update(t, true, true, 60.0f, true, 10.0f);
    }
    for (int i = 0; i < 10; ++i) {
      t += 100;
      r.update(t, false, false, 0.0f, false, 0.0f);  // 1 s loss
    }
    for (int i = 0; i < 20; ++i) {
      t += 100;
      r.update(t, true, true, 60.0f, true, 10.0f);
    }
    CHECK(r.out().hasHeading && !r.out().frozen && !r.out().fallingBackNorth && fabs(r.out().headingDeg - 60.0f) < 2.0f,
          "policy: short loss resumes without north fallback");
    // no speed information: course cannot confirm movement -> frozen
    heading::HeadingFilter ns;
    t = 0;
    for (int i = 0; i < 10; ++i) {
      t += 100;
      ns.update(t, true, true, 30.0f, false, 0.0f);
    }
    CHECK(!ns.out().moving && !ns.out().hasHeading, "policy: missing speed -> never moving -> no heading");
  }
  // =====================================================================
  // H. V0.8 steering: parked hold indefinitely, outlier rejection, rate limit
  // =====================================================================
  {
    heading::HeadingFilter p;
    uint32_t t = 0;
    for (int i = 0; i < 20; ++i) {
      t += 100;
      p.update(t, true, true, 123.0f, true, 10.0f);
    }
    const float h0 = p.out().headingDeg;
    CHECK(fabs(heading::normalizeDeg180(h0 - 123.0f)) < 2.0f, "park: acquired ~123");
    // parked at 0.2 km/h for 60 s: course noisy (and sometimes missing) with a fresh fix
    bool held = true;
    for (int i = 0; i < 600; ++i) {
      t += 100;
      const bool hasCourse = (i % 3) != 0;
      const float noisy = static_cast<float>((i * 37) % 360);
      p.update(t, true, hasCourse, noisy, true, 0.2f);
      if (!p.out().hasHeading || !p.out().frozen || p.out().fallingBackNorth || !(p.out().moving == false) ||
          fabsf(p.out().headingDeg - h0) > 1e-4f) {
        held = false;
      }
    }
    CHECK(held, "park: last valid heading held INDEFINITELY while parked (fresh fix, 60 s, no north fallback)");
    // parked with a totally missing course for 60 s: still held (fresh fix)
    for (int i = 0; i < 600; ++i) {
      t += 100;
      p.update(t, true, false, 0.0f, true, 0.1f);
    }
    CHECK(p.out().hasHeading && p.out().frozen && !p.out().fallingBackNorth && fabsf(p.out().headingDeg - h0) < 1e-4f,
          "park: fresh fix + no course while parked still holds heading");
    // ... but NO_FIX (no valid fix) is allowed to ease back to north
    for (int i = 0; i < 60; ++i) {
      t += 100;
      p.update(t, false, false, 0.0f, false, 0.0f);
    }
    CHECK(p.out().fallingBackNorth || !p.out().hasHeading, "park: NO_FIX triggers north fallback");
    for (int i = 0; i < 150; ++i) {
      t += 100;
      p.update(t, false, false, 0.0f, false, 0.0f);
    }
    CHECK(!p.out().hasHeading && p.out().headingDeg == 0.0f, "park: NO_FIX eventually returns to north up");
  }
  {
    // single wild course sample is rejected; 3 consistent samples confirm a real turn
    heading::HeadingFilter o;
    uint32_t t = 0;
    for (int i = 0; i < 30; ++i) {
      t += 100;
      o.update(t, true, true, 90.0f, true, 10.0f);
    }
    const float prev = o.out().headingDeg;
    t += 100;
    o.update(t, true, true, 250.0f, true, 10.0f);  // delta ~160 deg -> suspect
    CHECK(fabsf(heading::normalizeDeg180(o.out().headingDeg - prev)) < 1e-4f, "outlier: single 160 deg jump rejected");
    t += 100;
    o.update(t, true, true, 90.0f, true, 10.0f);  // back to normal
    CHECK(fabsf(heading::normalizeDeg180(o.out().headingDeg - prev)) < 0.5f, "outlier: recovers on next normal sample");
    // now a real U-turn: 3 consecutive consistent 250 samples confirm, then rate limited
    t += 100;
    o.update(t, true, true, 250.0f, true, 10.0f);
    CHECK(fabsf(heading::normalizeDeg180(o.out().headingDeg - prev)) < 1e-4f, "outlier: suspect #1 rejected");
    t += 100;
    o.update(t, true, true, 250.0f, true, 10.0f);
    CHECK(fabsf(heading::normalizeDeg180(o.out().headingDeg - prev)) < 1e-4f, "outlier: suspect #2 rejected");
    t += 100;
    const float beforeAccept = o.out().headingDeg;
    o.update(t, true, true, 250.0f, true, 10.0f);  // suspect #3 -> confirmed
    const float step1 = fabsf(heading::normalizeDeg180(o.out().headingDeg - beforeAccept));
    CHECK(step1 > 0.5f && step1 <= 12.01f, "outlier: confirmed turn accepted, first step rate-limited (<=120 deg/s * 0.1 s)");
    float prevStep = o.out().headingDeg;
    float maxStep = 0.0f;
    for (int i = 0; i < 50; ++i) {
      t += 100;
      o.update(t, true, true, 250.0f, true, 10.0f);
      const float st = fabsf(heading::normalizeDeg180(o.out().headingDeg - prevStep));
      if (st > maxStep) maxStep = st;
      prevStep = o.out().headingDeg;
    }
    CHECK(maxStep <= 12.01f, "outlier: every step <= 12 deg at 10 Hz (rate limit 120 deg/s)");
    CHECK(fabsf(heading::normalizeDeg180(o.out().headingDeg - 250.0f)) < 2.0f, "outlier: converges to confirmed 250");
  }
  {
    // rate limit on a normal (non-suspect) 100 deg change
    heading::HeadingFilter r;
    uint32_t t = 0;
    for (int i = 0; i < 30; ++i) {
      t += 100;
      r.update(t, true, true, 0.0f, true, 10.0f);
    }
    float prevH = r.out().headingDeg;
    float maxStep = 0.0f;
    for (int i = 0; i < 20; ++i) {
      t += 100;
      r.update(t, true, true, 100.0f, true, 10.0f);
      const float st = fabsf(heading::normalizeDeg180(r.out().headingDeg - prevH));
      if (st > maxStep) maxStep = st;
      prevH = r.out().headingDeg;
    }
    CHECK(maxStep <= 12.01f, "rate: 100 deg change limited to <=12 deg per 100 ms step");
    CHECK(fabsf(heading::normalizeDeg180(r.out().headingDeg - 100.0f)) < 8.0f, "rate: reaches 100 within 2 s");
  }
  {
    heading::HeadingFilter f;
    CHECK(heading::normalizeDeg180(350.0f) == -10.0f && heading::normalizeDeg180(-190.0f) == 170.0f,
          "hf: normalize helpers");
    CHECK(heading::normalizeDeg360(-10.0f) == 350.0f, "hf: normalize360");
    (void)f;
  }

  printf("map view / heading host test: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
