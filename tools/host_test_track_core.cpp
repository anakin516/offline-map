/*
 * Host unit test for the V0.6 track core (src/track_core.cpp).
 * Pure C++ (no Arduino): compile on a PC and run.
 *
 *   g++ -std=c++11 -Wall -Wextra -DTRACK_HOST_TEST -Isrc -Iinclude \
 *       tools/host_test_track_core.cpp src/track_core.cpp -o test_track_core.exe
 *   ./test_track_core.exe            # temp files are written in the current directory
 */
#include "track_core.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "location_manager.h"

using namespace track;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, msg)                                    \
  do {                                                      \
    if (cond) {                                             \
      g_pass++;                                             \
    } else {                                                \
      g_fail++;                                             \
      printf("FAIL line %d: %s\n", __LINE__, msg);          \
    }                                                       \
  } while (0)

static locmgr::LocationData makeFix(double lat, double lon, uint32_t utc, bool withAll = true) {
  locmgr::LocationData d;
  d.fixValid = true;
  d.latitude = lat;
  d.longitude = lon;
  d.source = locmgr::LocationSource::GNSS;
  if (withAll) {
    d.hasAltitude = true;
    d.altitudeM = 75.2f;
    d.hasSpeed = true;
    d.speedKmh = 5.4f;
    d.hasCourse = true;
    d.courseDeg = 123.0f;
  }
  d.hasUtc = utc != 0;
  d.utcEpoch = utc;
  return d;
}

static double worldY(double lat, int zoom) {
  const double ws = 256.0 * (double)(1ULL << zoom);
  const double rad = lat * 3.14159265358979323846 / 180.0;
  const double merc = log(tan(rad) + 1.0 / cos(rad));
  return (1.0 - merc / 3.14159265358979323846) * 0.5 * ws;
}
static double lonX(double lon, int zoom) {
  const double ws = 256.0 * (double)(1ULL << zoom);
  return (lon + 180.0) / 360.0 * ws;
}
static double perpD2(double px, double py, double ax, double ay, double bx, double by) {
  const double dx = bx - ax, dy = by - ay;
  const double len2 = dx * dx + dy * dy;
  if (len2 <= 0.0) return (px - ax) * (px - ax) + (py - ay) * (py - ay);
  double t = ((px - ax) * dx + (py - ay) * dy) / len2;
  if (t < 0.0) t = 0.0;
  if (t > 1.0) t = 1.0;
  const double cx = ax + t * dx, cy = ay + t * dy;
  return (px - cx) * (px - cx) + (py - cy) * (py - cy);
}

static double readFile(const char* path, char* out, size_t n) {
  FILE* f = fopen(path, "rb");
  if (!f) return -1;
  const size_t rd = fread(out, 1, n - 1, f);
  out[rd] = '\0';
  fclose(f);
  return static_cast<double>(rd);
}

int main() {
  const char* gpx1 = "host_test_track_1.gpx";
  const char* gpx2 = "host_test_track_2.gpx";
  const char* gpxExt = "host_test_track_ext.gpx";

  // ---- 1. haversine / time helpers ----
  CHECK(fabs(haversineM(38.0, 114.0, 38.001, 114.0) - 111.2) < 0.5, "haversine 0.001 lat ~ 111 m");
  CHECK(haversineM(38.0, 114.0, 38.0, 114.0) == 0.0, "haversine same point = 0");
  char iso[32];
  formatIsoUtc(1798609803u, iso, sizeof(iso));  // 2026-12-30 05:50:03 UTC
  CHECK(strcmp(iso, "2026-12-30T05:50:03Z") == 0, "formatIsoUtc");
  uint32_t ep = 0;
  CHECK(parseIsoUtc("2026-12-30T05:50:03Z", ep) && ep == 1798609803u, "parseIsoUtc");
  CHECK(!parseIsoUtc("garbage", ep), "parseIsoUtc rejects garbage");
  int y = 0, m = 0, d = 0;
  CHECK(utcDateYmd(1798609803u, y, m, d) && y == 2026 && m == 12 && d == 30, "utcDateYmd");
  char nm[24];
  makeTrackName(1798609803u, true, 7, nm, sizeof(nm));
  CHECK(strcmp(nm, "20261230_007") == 0, "makeTrackName dated");
  makeTrackName(0, false, 1, nm, sizeof(nm));
  CHECK(strcmp(nm, "00000000_001") == 0, "makeTrackName undated");

  // ---- 2. Sampler ----
  {
    Sampler s;
    uint32_t now = 100000;
    // first fix -> new segment
    CHECK(s.onFix(makeFix(38.0, 114.0, 0), now) == Sampler::RECORD_NEW_SEGMENT, "sampler: first fix records new segment");
    // 500 ms later: interval not reached
    CHECK(s.onFix(makeFix(38.0001, 114.0, 0), now + 500) == Sampler::SKIP, "sampler: min interval 1 s");
    // 1.5 s later, only moved 1 m: too close
    CHECK(s.onFix(makeFix(38.000009, 114.0, 0), now + 1500) == Sampler::SKIP, "sampler: min move 3 m");
    // 2.5 s later, moved ~6.7 m: record continuous
    const uint32_t t1 = now + 2500;
    CHECK(s.onFix(makeFix(38.00006, 114.0, 0), t1) == Sampler::RECORD, "sampler: record after moving >= 3 m");
    // same place again after 1 s: skip (stationary, no duplicate points)
    CHECK(s.onFix(makeFix(38.00006, 114.0, 0), t1 + 1000) == Sampler::SKIP, "sampler: stationary no duplicate");
    CHECK(s.onFix(makeFix(38.000061, 114.0, 0), t1 + 2000) == Sampler::SKIP, "sampler: stationary jitter < 3 m skipped");
    // jump: +500 m in 1 s (1800 km/h) -> rejected twice, third consistent fixes -> new segment there
    const uint32_t t2 = t1 + 3000;
    CHECK(s.onFix(makeFix(38.0045, 114.0, 0), t2) == Sampler::SKIP, "sampler: jump rejected (1)");
    CHECK(s.rejectedJumps() == 1, "sampler: rejectedJumps counter");
    CHECK(s.onFix(makeFix(38.0045, 114.0, 0), t2 + 1000) == Sampler::SKIP, "sampler: jump rejected (2)");
    CHECK(s.onFix(makeFix(38.0045, 114.0, 0), t2 + 2000) == Sampler::RECORD_NEW_SEGMENT, "sampler: 3rd consistent new position starts new segment");
    // invalid fix: never records, marks signal loss -> next valid starts new segment
    locmgr::LocationData bad = makeFix(38.0046, 114.0, 0);
    bad.fixValid = false;
    CHECK(s.onFix(bad, t2 + 3000) == Sampler::SKIP, "sampler: invalid fix skipped");
    CHECK(s.onFix(makeFix(38.0047, 114.0, 0), t2 + 4000) == Sampler::RECORD_NEW_SEGMENT, "sampler: fix loss -> new segment");
    // reset (pause/resume): next accepted fix starts a new segment
    s.reset();
    CHECK(!s.hasLast(), "sampler: reset clears state");
    CHECK(s.onFix(makeFix(38.00475, 114.0, 0), t2 + 5000) == Sampler::RECORD_NEW_SEGMENT, "sampler: after reset new segment");
    // normal move within limit
    CHECK(s.onFix(makeFix(38.00480, 114.0, 0), t2 + 7000) == Sampler::RECORD, "sampler: normal move recorded");
    CHECK(s.skippedTooClose() >= 3, "sampler: too-close counter");
  }

  // ---- 3. GPX writer / reader round trip ----
  {
    GpxWriter w;
    CHECK(w.open(gpx1, "20261230_001", 1798609803u, true), "gpx: writer open");
    CHECK(w.startSegment(), "gpx: start segment 1");
    TrackPoint p1;
    p1.lat = 38.272297;
    p1.lon = 114.694856;
    p1.ele = 75.2f;
    p1.hasEle = true;
    p1.speedKmh = 5.4f;
    p1.hasSpeed = true;
    p1.courseDeg = 123.4f;
    p1.hasCourse = true;
    p1.utcEpoch = 1798609803u;
    p1.hasUtc = true;
    p1.segStart = true;
    CHECK(w.writePoint(p1), "gpx: write point 1");
    TrackPoint p2;
    p2.lat = 38.272357;
    p2.lon = 114.694856;
    p2.utcEpoch = 1798609804u;
    p2.hasUtc = true;
    // no ele / speed / course -> those tags must be absent
    CHECK(w.writePoint(p2), "gpx: write point 2");
    TrackPoint p3;
    p3.lat = 38.272417;
    p3.lon = 114.694856;
    p3.utcEpoch = 1798609805u;
    p3.hasUtc = true;
    p3.segStart = true;
    p3.hasEle = true;
    p3.ele = 76.0f;
    CHECK(w.startSegment(), "gpx: start segment 2 (pause/resume)");
    CHECK(w.writePoint(p3), "gpx: write point 3");
    CHECK(w.finish(), "gpx: finish");
    CHECK(!w.isOpen(), "gpx: closed after finish");

    char buf[8192];
    const double len = readFile(gpx1, buf, sizeof(buf));
    CHECK(len > 0, "gpx: file exists");
    CHECK(strstr(buf, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>") != nullptr, "gpx: xml decl");
    CHECK(strstr(buf, "version=\"1.1\"") != nullptr, "gpx: version 1.1");
    CHECK(strstr(buf, "xmlns=\"http://www.topografix.com/GPX/1/1\"") != nullptr, "gpx: GPX 1.1 namespace");
    CHECK(strstr(buf, "xmlns:om=") != nullptr, "gpx: extension namespace");
    CHECK(strstr(buf, "<metadata>") != nullptr && strstr(buf, "<time>2026-12-30T05:50:03Z</time>") != nullptr, "gpx: metadata time");
    CHECK(strstr(buf, "<trkpt lat=\"38.272297\" lon=\"114.694856\">") != nullptr, "gpx: trkpt lat/lon");
    CHECK(strstr(buf, "<ele>75.2</ele>") != nullptr, "gpx: ele present");
    CHECK(strstr(buf, "<om:speed_kmh>5.4</om:speed_kmh>") != nullptr, "gpx: speed extension");
    CHECK(strstr(buf, "<om:course_deg>123.4</om:course_deg>") != nullptr, "gpx: course extension");
    CHECK(strstr(buf, "<trkpt lat=\"38.272357\" lon=\"114.694856\">\n        <time>") != nullptr, "gpx: point 2 has time but no ele/extensions");
    // count ele / extensions: only point 1 and point 3 have ele, only point 1 has speed
    int eleCount = 0, speedCount = 0, segCount = 0;
    for (const char* q = buf; (q = strstr(q, "<ele>")) != nullptr; ++q) eleCount++;
    for (const char* q = buf; (q = strstr(q, "<om:speed_kmh>")) != nullptr; ++q) speedCount++;
    for (const char* q = buf; (q = strstr(q, "<trkseg>")) != nullptr; ++q) segCount++;
    CHECK(eleCount == 2, "gpx: ele written only where present");
    CHECK(speedCount == 1, "gpx: speed written only where present");
    CHECK(segCount == 2, "gpx: two trkseg");
    CHECK(strstr(buf, "    </trkseg>\n  </trk>\n</gpx>\n") != nullptr, "gpx: closing structure complete");

    // read back
    GpxReader r;
    CHECK(r.open(gpx1), "reader: open");
    TrackPoint q;
    bool ns = false;
    int rc = r.next(q, ns);
    CHECK(rc == 1 && ns && fabs(q.lat - 38.272297) < 2e-6 && fabs(q.lon - 114.694856) < 2e-6, "reader: point 1 coords");
    CHECK(q.hasEle && fabs(q.ele - 75.2f) < 0.06f && q.hasUtc && q.utcEpoch == 1798609803u, "reader: point 1 ele/time");
    CHECK(q.hasSpeed && fabs(q.speedKmh - 5.4f) < 0.06f && q.hasCourse && fabs(q.courseDeg - 123.4f) < 0.06f, "reader: point 1 extensions");
    rc = r.next(q, ns);
    CHECK(rc == 1 && !ns && !q.hasEle && !q.hasSpeed && !q.hasCourse && q.hasUtc && q.utcEpoch == 1798609804u, "reader: point 2 only time");
    rc = r.next(q, ns);
    CHECK(rc == 1 && ns && q.hasEle && q.hasUtc && q.utcEpoch == 1798609805u, "reader: point 3 new segment");
    rc = r.next(q, ns);
    CHECK(rc == 0, "reader: eof");
    r.close();
  }

  // ---- 4. stats: distance / duration (pause excluded) / speeds / ele ----
  {
    TrackPoint pts[6] = {};
    // segment 1: 3 points, 1 s apart, ~6.67 m each step
    pts[0].lat = 38.0;
    pts[0].lon = 114.0;
    pts[0].hasUtc = true;
    pts[0].utcEpoch = 1000;
    pts[0].hasEle = true;
    pts[0].ele = 70.0f;
    pts[0].segStart = true;
    pts[1].lat = 38.00006;
    pts[1].lon = 114.0;
    pts[1].hasUtc = true;
    pts[1].utcEpoch = 1001;
    pts[1].hasEle = true;
    pts[1].ele = 72.5f;
    pts[1].hasSpeed = true;
    pts[1].speedKmh = 24.0f;  // ~6.67 m/s reported
    pts[2].lat = 38.00012;
    pts[2].lon = 114.0;
    pts[2].hasUtc = true;
    pts[2].utcEpoch = 1002;
    // segment 2 starts after a 600 s pause
    pts[3].lat = 38.00012;
    pts[3].lon = 114.00006;
    pts[3].hasUtc = true;
    pts[3].utcEpoch = 1602;
    pts[3].segStart = true;
    pts[4].lat = 38.00012;
    pts[4].lon = 114.00012;
    pts[4].hasUtc = true;
    pts[4].utcEpoch = 1603;
    pts[4].hasEle = true;
    pts[4].ele = 68.0f;
    pts[5].lat = 38.00012;
    pts[5].lon = 114.00024;
    pts[5].hasUtc = true;
    pts[5].utcEpoch = 1653;  // 50 s later, ~10.5 m: stationary-ish interval (0.21 m/s < 0.3)
    TrackStats st = computeStats(pts, 6);
    CHECK(st.points == 6 && st.segments == 2, "stats: points/segments");
    const double d = haversineM(38.0, 114.0, 38.00006, 114.0) * 2.0 +
                     haversineM(38.00012, 114.00006, 38.00012, 114.00012) +
                     haversineM(38.00012, 114.00012, 38.00012, 114.00024);
    CHECK(fabs(st.distanceM - d) < 0.3, "stats: distance = sum of in-segment haversine");
    CHECK(st.durationSec == 2 + 51, "stats: duration = per-segment last-first (pause gap excluded)");
    CHECK(st.movingSec == 1 + 1 + 1, "stats: moving time excludes 50 s slow interval");
    CHECK(st.hasEle && fabs(st.minEle - 68.0f) < 0.01f && fabs(st.maxEle - 72.5f) < 0.01f, "stats: ele min/max ignoring missing ele");
    CHECK(st.avgKmh > 0.0f && fabs(st.avgKmh - static_cast<float>((d / 1000.0) / (static_cast<double>(st.durationSec) / 3600.0))) < 0.01f, "stats: avg = distance/duration");
    CHECK(st.maxKmh >= 24.0f - 0.01f && st.maxKmh < 30.0f, "stats: max speed (reported 24 km/h or interval ~24 km/h)");
    CHECK(st.outliers == 0, "stats: no outliers");
    CHECK(st.hasBounds && st.minLat <= 38.0 && st.maxLat >= 38.00012, "stats: bounds");
    // reader stats == in-memory stats after GPX round trip
    {
      GpxWriter w;
      CHECK(w.open(gpx2, "stats_test", 0, false), "stats gpx: open");
      for (int i = 0; i < 6; ++i) {
        if (pts[i].segStart) CHECK(w.startSegment(), "stats gpx: start seg");
        CHECK(w.writePoint(pts[i]), "stats gpx: write point");
      }
      CHECK(w.finish(), "stats gpx: finish");
      TrackStats rs;
      CHECK(GpxReader::fileStats(gpx2, rs), "stats gpx: fileStats ok");
      CHECK(rs.points == st.points && rs.segments == st.segments, "stats gpx: same points/segments");
      CHECK(fabs(rs.distanceM - st.distanceM) < 0.6, "stats gpx: same distance (rounding tolerance)");
      CHECK(rs.durationSec == st.durationSec, "stats gpx: same duration");
      CHECK(rs.movingSec == st.movingSec, "stats gpx: same moving time");
      CHECK(fabs(rs.maxKmh - st.maxKmh) < 0.2f, "stats gpx: same max speed");
      CHECK(fabs(rs.avgKmh - st.avgKmh) < 0.05f, "stats gpx: same avg speed");
      CHECK(rs.hasEle && fabs(rs.minEle - st.minEle) < 0.06f && fabs(rs.maxEle - st.maxEle) < 0.06f, "stats gpx: same ele range");
    }
  }

  // ---- 5. speed outlier filtering ----
  {
    TrackPoint pts[3] = {};
    pts[0].lat = 38.0;
    pts[0].lon = 114.0;
    pts[0].hasUtc = true;
    pts[0].utcEpoch = 100;
    pts[0].hasSpeed = true;
    pts[0].speedKmh = 500.0f;  // reported outlier -> ignored
    pts[1].lat = 38.01;        // ~1.11 km in 1 s -> 4000 km/h interval outlier
    pts[1].lon = 114.0;
    pts[1].hasUtc = true;
    pts[1].utcEpoch = 101;
    pts[2].lat = 38.01006;     // normal 6.7 m step
    pts[2].lon = 114.0;
    pts[2].hasUtc = true;
    pts[2].utcEpoch = 102;
    pts[2].hasSpeed = true;
    pts[2].speedKmh = 12.0f;
    TrackStats st = computeStats(pts, 3);
    CHECK(st.outliers >= 2, "outlier: reported 500 + interval 4000 km/h filtered");
    CHECK(st.distanceM < 20.0, "outlier: jump distance not counted");
    CHECK(st.maxKmh < 30.0f && st.maxKmh > 0.0f, "outlier: max speed uses valid values only");
    CHECK(st.movingSec == 1, "outlier: moving time excludes outlier interval");
  }

  // ---- 6. empty / single point ----
  {
    TrackStats e = computeStats(nullptr, 0);
    CHECK(e.points == 0 && e.distanceM == 0.0 && e.durationSec == 0 && e.avgKmh == 0.0f && !e.hasEle && !e.hasBounds, "stats: empty");
    TrackPoint p;
    p.lat = 38.0;
    p.lon = 114.0;
    p.hasUtc = true;
    p.utcEpoch = 1000;
    p.segStart = true;
    TrackStats one = computeStats(&p, 1);
    CHECK(one.points == 1 && one.segments == 1 && one.distanceM == 0.0 && one.durationSec == 0, "stats: single point");
  }

  // ---- 7. display load cache: full load under the cap, pixel-neighbour merge above ----
  {
    const char* gpx3 = "host_test_track_3.gpx";
    {
      GpxWriter w;
      CHECK(w.open(gpx3, "cache_a", 0, false), "cache: open a");
      for (int i = 0; i < 100; ++i) {
        if (i == 0 || i == 50) CHECK(w.startSegment(), "cache: start seg a");
        TrackPoint p;
        p.lat = 38.0 + i * 0.0001;
        p.lon = 114.0;
        p.hasUtc = true;
        p.utcEpoch = 1000 + i;
        p.segStart = (i == 0 || i == 50);
        CHECK(w.writePoint(p), "cache: write a");
      }
      CHECK(w.finish(), "cache: finish a");
      static TrackPoint buf2[200];
      size_t n2 = GpxReader::loadDecimated(gpx3, buf2, 200);
      CHECK(n2 == 100, "cache: under cap -> every point loaded (no decimation)");
      CHECK(buf2[0].segStart && buf2[50].segStart && fabs(buf2[50].lat - (38.0 + 50 * 0.0001)) < 1e-6,
            "cache: full load keeps every point and segment start");
      static TrackPoint buf[20];
      size_t n = GpxReader::loadDecimated(gpx3, buf, 20);
      CHECK(n > 0 && n <= 20, "cache: cap exceeded -> count within cap");
      CHECK(fabs(buf[0].lat - 38.0) < 1e-6, "cache: keeps first point");
      CHECK(fabs(buf[n - 1].lat - (38.0 + 99 * 0.0001)) < 1e-6, "cache: keeps last point");
    }
    {
      const char* gpx4 = "host_test_track_4.gpx";
      GpxWriter w;
      CHECK(w.open(gpx4, "cache_b", 0, false), "cache: open b");
      w.startSegment();
      for (int i = 0; i < 1000; ++i) {
        TrackPoint p;
        p.lat = 38.0 + i * 0.000002;  // ~0.22 m per step (sub-pixel at zoom 16)
        p.lon = 114.0;
        p.hasUtc = true;
        p.utcEpoch = 1000 + i;
        p.segStart = (i == 0);
        w.writePoint(p);
      }
      CHECK(w.finish(), "cache: finish b");
      static TrackPoint buf[150];
      size_t n = GpxReader::loadDecimated(gpx4, buf, 150);
      CHECK(n >= 40 && n <= 150, "cache: dense track merged down to <= cap");
      CHECK(fabs(buf[0].lat - 38.0) < 1e-6, "cache: dense keeps first");
      CHECK(fabs(buf[n - 1].lat - (38.0 + 999 * 0.000002)) < 1e-6, "cache: dense keeps last");
      double minPx = 1e9, maxPx = 0.0;
      for (size_t i = 1; i < n; ++i) {
        const double dy = fabs(worldY(buf[i].lat, 16) - worldY(buf[i - 1].lat, 16));
        if (dy < minPx) minPx = dy;
        if (dy > maxPx) maxPx = dy;
      }
      CHECK(minPx >= 0.9, "cache: only pixel-nearby (<1 px at z16) neighbours are merged");
      CHECK(maxPx <= 3.0, "cache: no big holes introduced by merging");
      static TrackPoint buf5[5];
      size_t n5 = GpxReader::loadDecimated(gpx4, buf5, 5);
      CHECK(n5 > 0 && n5 <= 5 && fabs(buf5[n5 - 1].lat - (38.0 + 999 * 0.000002)) < 1e-6, "cache: tiny cap keeps last point");
      remove(gpx4);
    }
    remove(gpx3);
  }

  // ---- 8. external minimal GPX (Garmin/QGIS style) ----
  {
    FILE* f = fopen(gpxExt, "wb");
    CHECK(f != nullptr, "ext: create");
    if (f) {
      fputs("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\r\n"
            "<gpx creator=\"Garmin Test\" version=\"1.1\" xmlns=\"http://www.topografix.com/GPX/1/1\">\r\n"
            "<trk><name>ext</name><trkseg>\r\n"
            "<trkpt lon=\"114.500000\" lat=\"38.100000\"><ele>100.0</ele><time>2026-12-30T00:00:00Z</time></trkpt>\r\n"
            "<trkpt lon=\"114.500100\" lat=\"38.100100\"><ele>101.5</ele><time>2026-12-30T00:00:01Z</time></trkpt></trkseg>\r\n"
            "<trkseg><trkpt lon=\"114.500200\" lat=\"38.100200\"><time>2026-12-30T00:10:00Z</time></trkpt></trkseg>\r\n"
            "</trk></gpx>\r\n",
            f);
      fclose(f);
    }
    TrackStats st;
    CHECK(GpxReader::fileStats(gpxExt, st), "ext: fileStats ok");
    CHECK(st.points == 3 && st.segments == 2, "ext: 3 points 2 segments");
    CHECK(fabs(st.distanceM - haversineM(38.1, 114.5, 38.1001, 114.5001)) < 0.3, "ext: distance (cross-segment gap not counted)");
    CHECK(st.durationSec == 1 + 0, "ext: duration excludes pause gap");
    CHECK(st.hasEle && fabs(st.minEle - 100.0f) < 0.01f && fabs(st.maxEle - 101.5f) < 0.01f, "ext: ele (missing ele point ignored)");
    CHECK(fabs(st.avgKmh) > 0.0f, "ext: avg computed");
    static TrackPoint hb[10];
    size_t hn = GpxReader::loadDecimated(gpxExt, hb, 10);
    CHECK(hn == 3 && hb[2].segStart, "ext: decimated load keeps segments");
    remove(gpxExt);
  }

  // ---- 9. writer to nonexistent directory fails cleanly ----
  {
    GpxWriter w;
    CHECK(!w.open("no_such_dir_xyz/t.gpx", "x", 0, false), "writer: open nonexistent dir fails");
    CHECK(w.failed(), "writer: failed flag set");
  }

  // ---- 10. display-only shape-preserving simplification (RDP) ----
  {
    static TrackPoint pts[1024];
    static double wy[1024];
    static uint32_t kept[1024];
    static uint8_t scratch[32 * 1024];
    double eps = -1.0;
    // (a) n <= maxPoints -> identity list, eps 0 (full draw)
    for (int i = 0; i < 100; ++i) {
      pts[i] = TrackPoint{};
      pts[i].lat = 38.0 + i * 0.00001;
      pts[i].lon = 114.0;
      wy[i] = worldY(pts[i].lat, 16);
    }
    size_t k = simplifyForDisplay(pts, wy, 16, 100, 100, scratch, sizeof(scratch), kept, 1024, &eps);
    CHECK(k == 100 && kept[0] == 0 && kept[99] == 99 && eps == 0.0, "rdp: identity when n <= maxPoints");
    k = simplifyForDisplay(pts, wy, 16, 100, 700, scratch, sizeof(scratch), kept, 1024, &eps);
    CHECK(k == 100 && eps == 0.0, "rdp: identity below safety valve");
    // (b) straight line: only endpoints kept
    for (int i = 0; i < 1000; ++i) {
      pts[i] = TrackPoint{};
      pts[i].lat = 38.0 + i * 0.000004;
      pts[i].lon = 114.0 + i * 0.000005;
      pts[i].segStart = (i == 0);
      wy[i] = worldY(pts[i].lat, 16);
    }
    k = simplifyForDisplay(pts, wy, 16, 1000, 50, scratch, sizeof(scratch), kept, 1024, &eps);
    CHECK(k == 2 && kept[0] == 0 && kept[1] == 999, "rdp: straight line -> endpoints only");
    CHECK(fabs(eps - 0.75) < 1e-9, "rdp: tolerance starts at 0.75 px");
    // (c) L-shape with right-angle corner at index 250 -> corner + endpoints kept
    for (int i = 0; i < 501; ++i) {
      pts[i] = TrackPoint{};
      if (i <= 250) {
        pts[i].lat = 38.0;
        pts[i].lon = 114.0 + i * 0.00002;
      } else {
        pts[i].lat = 38.0 + (i - 250) * 0.00002;
        pts[i].lon = 114.0 + 250 * 0.00002;
      }
      pts[i].segStart = (i == 0);
      wy[i] = worldY(pts[i].lat, 16);
    }
    k = simplifyForDisplay(pts, wy, 16, 501, 20, scratch, sizeof(scratch), kept, 1024, &eps);
    bool hasCorner = false, hasLast = false;
    for (size_t j = 0; j < k; ++j) {
      if (kept[j] == 250) hasCorner = true;
      if (kept[j] == 500) hasLast = true;
    }
    CHECK(k <= 20 && k >= 3 && kept[0] == 0 && hasCorner && hasLast, "rdp: keeps right-angle corner + endpoints");
    // (d) multi-segment: segment start at index 600 always kept
    for (int i = 0; i < 801; ++i) {
      pts[i] = TrackPoint{};
      pts[i].lat = 38.0 + i * 0.00002;
      pts[i].lon = 114.0 + (i < 600 ? i * 0.00002 : (800 - i) * 0.00002);
      pts[i].segStart = (i == 0 || i == 600);
      wy[i] = worldY(pts[i].lat, 16);
    }
    k = simplifyForDisplay(pts, wy, 16, 801, 30, scratch, sizeof(scratch), kept, 1024, &eps);
    bool hasSeg600 = false;
    for (size_t j = 0; j < k; ++j) {
      if (kept[j] == 600) hasSeg600 = true;
    }
    CHECK(k <= 30 && kept[0] == 0 && hasSeg600, "rdp: keeps segment start (no cross-segment bridge)");
    // (e) wiggly track: simplified shape stays within eps px of every original point
    for (int i = 0; i < 1000; ++i) {
      pts[i] = TrackPoint{};
      pts[i].lon = 114.0 + i * 0.00002;
      pts[i].lat = 38.0 + 0.00003 * sin(i * 0.05);  // ~1.5 px amplitude at z16
      pts[i].segStart = (i == 0);
      wy[i] = worldY(pts[i].lat, 16);
    }
    k = simplifyForDisplay(pts, wy, 16, 1000, 60, scratch, sizeof(scratch), kept, 1024, &eps);
    CHECK(k <= 60 && k >= 2 && kept[0] == 0 && kept[k - 1] == 999, "rdp: wiggly track fits budget, endpoints kept");
    CHECK(eps >= 0.75 && eps <= 16.0, "rdp: adaptive tolerance in sane range");
    double worst = 0.0;
    for (int i = 0; i < 1000; ++i) {
      const double px = lonX(pts[i].lon, 16), py = wy[i];
      double best = 1e18;
      for (size_t j = 1; j < k; ++j) {
        const double ax = lonX(pts[kept[j - 1]].lon, 16), ay = wy[kept[j - 1]];
        const double bx = lonX(pts[kept[j]].lon, 16), by = wy[kept[j]];
        const double dd = perpD2(px, py, ax, ay, bx, by);
        if (dd < best) best = dd;
      }
      if (best > worst) worst = best;
    }
    CHECK(sqrt(worst) <= eps + 0.05, "rdp: max deviation of original points <= eps px (shape preserved)");
    // (f) guards
    CHECK(simplifyForDisplay(pts, wy, 16, 1000, 10, scratch, 16, kept, 1024, &eps) == 0, "rdp: scratch too small -> 0");
    CHECK(simplifyScratchBytes(1000) <= sizeof(scratch), "rdp: scratch size helper");
  }

  remove(gpx1);
  remove(gpx2);
  printf("track core host test: %d passed, %d failed\n", g_pass, g_fail);
  return g_fail ? 1 : 0;
}
