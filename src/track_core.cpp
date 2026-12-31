#include "track_core.h"

#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

namespace track {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEarthR = 6371000.0;

int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= (m <= 2) ? 1 : 0;
  const int64_t era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = static_cast<unsigned>(y - era * 400);
  const unsigned doy = (153u * (m + (m > 2 ? -3u : 9u)) + 2u) / 5u + d - 1u;
  const unsigned doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
  return era * 146097 + static_cast<int64_t>(doe) - 719468;
}

uint32_t epochFromYmdHms(int y, int m, int d, int hh, int mm, int ss) {
  const int64_t days = daysFromCivil(y, static_cast<unsigned>(m), static_cast<unsigned>(d));
  return static_cast<uint32_t>(days * 86400LL + hh * 3600LL + mm * 60LL + ss);
}

bool extractTag(const char* s, const char* end, const char* open, const char* close, double& out) {
  const char* a = strstr(s, open);
  if (!a || (end && a >= end)) return false;
  a += strlen(open);
  if (end && a >= end) return false;
  const char* b = strstr(a, close);
  if (!b || (end && b > end)) return false;
  char buf[40];
  size_t n = 0;
  for (const char* q = a; q < b && n + 1 < sizeof(buf); ++q) buf[n++] = *q;
  buf[n] = '\0';
  char* e = nullptr;
  out = strtod(buf, &e);
  return e != buf;
}

bool extractText(const char* s, const char* end, const char* open, const char* close, char* out, size_t outN) {
  if (!out || outN == 0) return false;
  const char* a = strstr(s, open);
  if (!a || (end && a >= end)) return false;
  a += strlen(open);
  const char* b = strstr(a, close);
  if (!b || (end && b > end)) return false;
  size_t n = 0;
  for (const char* q = a; q < b && n + 1 < outN; ++q) out[n++] = *q;
  out[n] = '\0';
  return n > 0;
}

void scanPointTags(const char* s, const char* end, TrackPoint& p) {
  double v = 0.0;
  if (extractTag(s, end, "<ele>", "</ele>", v)) {
    p.ele = static_cast<float>(v);
    p.hasEle = true;
  }
  if (extractTag(s, end, "<om:speed_kmh>", "</om:speed_kmh>", v) && v >= 0.0) {
    p.speedKmh = static_cast<float>(v);
    p.hasSpeed = true;
  }
  if (extractTag(s, end, "<om:course_deg>", "</om:course_deg>", v) && v >= 0.0) {
    p.courseDeg = static_cast<float>(v);
    p.hasCourse = true;
  }
  char tb[40];
  if (extractText(s, end, "<time>", "</time>", tb, sizeof(tb))) {
    uint32_t ep = 0;
    if (parseIsoUtc(tb, ep)) {
      p.utcEpoch = ep;
      p.hasUtc = true;
    }
  }
}

}  // namespace

double haversineM(double lat1, double lon1, double lat2, double lon2) {
  const double p = kPi / 180.0;
  const double dLat = (lat2 - lat1) * p;
  const double dLon = (lon2 - lon1) * p;
  const double s1 = sin(dLat * 0.5);
  const double s2 = sin(dLon * 0.5);
  double a = s1 * s1 + cos(lat1 * p) * cos(lat2 * p) * s2 * s2;
  if (a < 0.0) a = 0.0;
  if (a > 1.0) a = 1.0;
  return 2.0 * kEarthR * asin(sqrt(a));
}

bool utcDateYmd(uint32_t epoch, int& y, int& m, int& d) {
  int64_t days = static_cast<int64_t>(epoch) / 86400;
  const int64_t z = days + 719468;
  const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  const unsigned doe = static_cast<unsigned>(z - era * 146097);
  const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  const unsigned mp = (5 * doy + 2) / 153;
  d = static_cast<int>(doy - (153 * mp + 2) / 5 + 1);
  m = static_cast<int>(mp) + (mp < 10 ? 3 : -9);
  y = static_cast<int>(yoe) + static_cast<int>(era) * 400 + (m <= 2 ? 1 : 0);
  return y >= 1970 && y <= 2099;
}

void formatIsoUtc(uint32_t epoch, char* out, size_t n) {
  if (!out || n == 0) return;
  int y = 0, m = 0, d = 0;
  utcDateYmd(epoch, y, m, d);
  const uint32_t rem = epoch % 86400u;
  snprintf(out, n, "%04d-%02d-%02dT%02d:%02d:%02dZ", y, m, d, static_cast<int>(rem / 3600u),
           static_cast<int>((rem / 60u) % 60u), static_cast<int>(rem % 60u));
}

bool parseIsoUtc(const char* s, uint32_t& epoch) {
  if (!s) return false;
  int y = 0, mo = 0, d = 0, hh = 0, mi = 0, ss = 0;
  if (sscanf(s, "%d-%d-%dT%d:%d:%d", &y, &mo, &d, &hh, &mi, &ss) != 6) return false;
  if (y < 1970 || y > 2099 || mo < 1 || mo > 12 || d < 1 || d > 31) return false;
  if (hh < 0 || hh > 23 || mi < 0 || mi > 59 || ss < 0 || ss > 60) return false;
  epoch = epochFromYmdHms(y, mo, d, hh, mi, ss);
  return true;
}

void makeTrackName(uint32_t epoch, bool hasDate, uint16_t index, char* out, size_t n) {
  if (!out || n == 0) return;
  int y = 0, m = 0, d = 0;
  if (!hasDate || !utcDateYmd(epoch, y, m, d)) {
    y = 0;
    m = 0;
    d = 0;
  }
  snprintf(out, n, "%04d%02d%02d_%03u", y, m, d, static_cast<unsigned>(index));
}

// ---------------------------------------------------------------------------
// statistics
// ---------------------------------------------------------------------------
void StatsAccumulator::closeSegment() {
  if (segFirstHasT_ && segLastT_ >= segFirstT_) {
    s_.durationSec += static_cast<uint32_t>(segLastT_ - segFirstT_);
  }
  segFirstHasT_ = false;
  segFirstT_ = 0;
  segLastT_ = 0;
}

void StatsAccumulator::add(const TrackPoint& p, bool newSegment) {
  if (newSegment || s_.points == 0) {
    closeSegment();
    s_.segments++;
    hasPrev_ = false;
  }
  s_.points++;
  if (p.hasEle) {
    if (!s_.hasEle) {
      s_.hasEle = true;
      s_.minEle = s_.maxEle = p.ele;
    } else {
      if (p.ele < s_.minEle) s_.minEle = p.ele;
      if (p.ele > s_.maxEle) s_.maxEle = p.ele;
    }
  }
  if (!s_.hasBounds) {
    s_.hasBounds = true;
    s_.minLat = s_.maxLat = p.lat;
    s_.minLon = s_.maxLon = p.lon;
  } else {
    if (p.lat < s_.minLat) s_.minLat = p.lat;
    if (p.lat > s_.maxLat) s_.maxLat = p.lat;
    if (p.lon < s_.minLon) s_.minLon = p.lon;
    if (p.lon > s_.maxLon) s_.maxLon = p.lon;
  }
  if (p.hasUtc) {
    if (!segFirstHasT_) {
      segFirstHasT_ = true;
      segFirstT_ = p.utcEpoch;
      segLastT_ = p.utcEpoch;
    } else if (p.utcEpoch >= segLastT_) {
      segLastT_ = p.utcEpoch;
    }
  }
  // reported speed (already filtered): valid for every point
  if (p.hasSpeed && p.speedKmh >= 0.0f && p.speedKmh <= cfg_.maxSpeedKmh) {
    if (p.speedKmh > s_.maxKmh) s_.maxKmh = p.speedKmh;
  } else if (p.hasSpeed) {
    s_.outliers++;
  }

  if (hasPrev_) {
    const double dist = haversineM(prevLat_, prevLon_, p.lat, p.lon);
    bool haveDt = false;
    uint32_t dt = 0;
    if (prevHasUtc_ && p.hasUtc && p.utcEpoch >= prevUtc_) {
      haveDt = true;
      dt = p.utcEpoch - prevUtc_;
    }
    bool outlier = false;
    float vKmh = 0.0f;
    if (haveDt && dt > 0) {
      vKmh = static_cast<float>(dist * 3.6 / static_cast<double>(dt));
      if (vKmh > cfg_.maxSpeedKmh) outlier = true;
    }
    if (outlier) {
      s_.outliers++;
    } else {
      s_.distanceM += dist;
      if (haveDt && dt > 0) {
        if (dist / static_cast<double>(dt) >= static_cast<double>(cfg_.movingThresholdMps)) {
          s_.movingSec += dt;
        }
        if (vKmh > s_.maxKmh) s_.maxKmh = vKmh;
      }
    }
  }
  prevLat_ = p.lat;
  prevLon_ = p.lon;
  prevHasUtc_ = p.hasUtc;
  prevUtc_ = p.utcEpoch;
  hasPrev_ = true;
}

TrackStats StatsAccumulator::finish() {
  closeSegment();
  TrackStats out = s_;
  if (out.durationSec > 0) {
    out.avgKmh = static_cast<float>((out.distanceM / 1000.0) / (static_cast<double>(out.durationSec) / 3600.0));
  } else {
    out.avgKmh = 0.0f;
  }
  return out;
}

TrackStats computeStats(const TrackPoint* pts, size_t n, const TrackConfig& cfg) {
  StatsAccumulator acc(cfg);
  if (pts) {
    for (size_t i = 0; i < n; ++i) {
      acc.add(pts[i], i == 0 || pts[i].segStart);
    }
  }
  return acc.finish();
}

// ---------------------------------------------------------------------------
// sampler
// ---------------------------------------------------------------------------
void Sampler::reset() {
  hasLast_ = false;
  lastMs_ = 0;
  lastLat_ = 0.0;
  lastLon_ = 0.0;
  newSegNext_ = true;
  jumpRejects_ = 0;
}

void Sampler::noteNoFix() {
  if (hasLast_) newSegNext_ = true;
}

Sampler::Result Sampler::onFix(const locmgr::LocationData& loc, uint32_t nowMs) {
  if (!loc.fixValid) {
    noteNoFix();
    return SKIP;
  }
  if (!hasLast_) {
    hasLast_ = true;
    lastMs_ = nowMs;
    lastLat_ = loc.latitude;
    lastLon_ = loc.longitude;
    newSegNext_ = false;
    jumpRejects_ = 0;
    return RECORD_NEW_SEGMENT;
  }
  const uint32_t dtMs = static_cast<uint32_t>(nowMs - lastMs_);
  if (dtMs < cfg_.minIntervalMs) return SKIP;
  const double d = haversineM(lastLat_, lastLon_, loc.latitude, loc.longitude);
  if (d < static_cast<double>(cfg_.minMoveM)) {
    skippedTooClose_++;
    return SKIP;
  }
  const double dtSec = static_cast<double>(dtMs) / 1000.0;
  const double speedKmh = dtSec > 0.0 ? (d / dtSec) * 3.6 : 1e9;
  if (speedKmh > static_cast<double>(cfg_.maxSpeedKmh)) {
    // jump / glitch: do not move the reference point, do not record
    rejectedJumps_++;
    if (jumpRejects_ < 255) jumpRejects_++;
    if (jumpRejects_ >= cfg_.jumpRejectLimit) {
      // consistent new position (e.g. source switch): start a new segment there
      hasLast_ = true;
      lastMs_ = nowMs;
      lastLat_ = loc.latitude;
      lastLon_ = loc.longitude;
      jumpRejects_ = 0;
      newSegNext_ = false;
      return RECORD_NEW_SEGMENT;
    }
    return SKIP;
  }
  hasLast_ = true;
  lastMs_ = nowMs;
  lastLat_ = loc.latitude;
  lastLon_ = loc.longitude;
  jumpRejects_ = 0;
  if (newSegNext_) {
    newSegNext_ = false;
    return RECORD_NEW_SEGMENT;
  }
  return RECORD;
}

// ---------------------------------------------------------------------------
// GPX writer
// ---------------------------------------------------------------------------
bool GpxWriter::writeRaw(const char* s) {
  if (!f_ || failed_) return false;
  if (fputs(s, f_) == EOF) {
    failed_ = true;
    return false;
  }
  return true;
}

bool GpxWriter::writeFmt(const char* fmt, ...) {
  if (!f_ || failed_) return false;
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  return writeRaw(buf);
}

bool GpxWriter::open(const char* path, const char* trackName, uint32_t metaEpoch, bool hasMetaTime) {
  closeFail();
  failed_ = false;
  inSeg_ = false;
  closed_ = false;
  f_ = fopen(path, "wb");
  if (!f_) {
    failed_ = true;
    return false;
  }
  const char* nm = (trackName && trackName[0]) ? trackName : "track";
  bool ok = writeRaw("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
  ok = ok && writeRaw("<!-- GPX 1.1 written by Offline Map (WGS84); om:* extensions are optional -->\n");
  ok = ok && writeRaw("<gpx version=\"1.1\" creator=\"Offline Map\" "
                      "xmlns=\"http://www.topografix.com/GPX/1/1\" "
                      "xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" "
                      "xmlns:om=\"http://offline-map.local/gpx/1\" "
                      "xsi:schemaLocation=\"http://www.topografix.com/GPX/1/1 "
                      "http://www.topografix.com/GPX/1/1/gpx.xsd\">\n");
  ok = ok && writeRaw("  <metadata>\n");
  ok = ok && writeFmt("    <name>%s</name>\n", nm);
  if (hasMetaTime) {
    char iso[32];
    formatIsoUtc(metaEpoch, iso, sizeof(iso));
    ok = ok && writeFmt("    <time>%s</time>\n", iso);
  }
  ok = ok && writeRaw("  </metadata>\n");
  ok = ok && writeRaw("  <trk>\n");
  ok = ok && writeFmt("    <name>%s</name>\n", nm);
  return ok && !failed_;
}

bool GpxWriter::startSegment() {
  if (!f_ || failed_) return false;
  if (inSeg_) {
    if (!writeRaw("    </trkseg>\n")) return false;
    inSeg_ = false;
  }
  if (!writeRaw("    <trkseg>\n")) return false;
  inSeg_ = true;
  return true;
}

bool GpxWriter::endSegment() {
  if (!f_ || failed_ || !inSeg_) return inSeg_ && !failed_;
  if (!writeRaw("    </trkseg>\n")) return false;
  inSeg_ = false;
  return true;
}

bool GpxWriter::writePoint(const TrackPoint& p) {
  if (!f_ || failed_) return false;
  if (!inSeg_ && !startSegment()) return false;
  bool ok = writeFmt("      <trkpt lat=\"%.6f\" lon=\"%.6f\">\n", p.lat, p.lon);
  if (ok && p.hasEle) ok = writeFmt("        <ele>%.1f</ele>\n", static_cast<double>(p.ele));
  if (ok && p.hasUtc) {
    char iso[32];
    formatIsoUtc(p.utcEpoch, iso, sizeof(iso));
    ok = writeFmt("        <time>%s</time>\n", iso);
  }
  if (ok && (p.hasSpeed || p.hasCourse)) {
    ok = writeRaw("        <extensions>\n");
    if (ok && p.hasSpeed) {
      ok = writeFmt("          <om:speed_kmh>%.1f</om:speed_kmh>\n", static_cast<double>(p.speedKmh));
    }
    if (ok && p.hasCourse) {
      ok = writeFmt("          <om:course_deg>%.1f</om:course_deg>\n", static_cast<double>(p.courseDeg));
    }
    if (ok) ok = writeRaw("        </extensions>\n");
  }
  if (ok) ok = writeRaw("      </trkpt>\n");
  return ok && !failed_;
}

bool GpxWriter::flush() {
  if (!f_ || failed_) return false;
  if (fflush(f_) != 0) {
    failed_ = true;
    return false;
  }
  return true;
}

bool GpxWriter::finish() {
  if (!f_) return !failed_;
  bool ok = !failed_;
  if (ok && inSeg_) ok = writeRaw("    </trkseg>\n");
  if (ok) ok = writeRaw("  </trk>\n</gpx>\n");
  if (ok) ok = (fflush(f_) == 0);
  if (ok && ferror(f_)) ok = false;
  if (fclose(f_) != 0) ok = false;
  f_ = nullptr;
  inSeg_ = false;
  closed_ = true;
  if (!ok) failed_ = true;
  return ok && !failed_;
}

void GpxWriter::closeFail() {
  if (f_) {
    fclose(f_);
    f_ = nullptr;
  }
  inSeg_ = false;
}

// ---------------------------------------------------------------------------
// GPX reader
// ---------------------------------------------------------------------------
namespace {
double worldSizeAt(int zoom);
double lonToWorldXAt(double lon, double ws);
double latToWorldYAt(double lat, double ws);
}  // namespace

bool GpxReader::open(const char* path) {
  close();
  f_ = fopen(path, "rb");
  if (!f_) return false;
  pendingSeg_ = false;
  inPoint_ = false;
  cur_ = TrackPoint{};
  carry_[0] = '\0';
  return true;
}

void GpxReader::close() {
  if (f_) {
    fclose(f_);
    f_ = nullptr;
  }
  pendingSeg_ = false;
  inPoint_ = false;
  carry_[0] = '\0';
}

bool GpxReader::readLine(char* buf, size_t n) {
  if (!f_ || !fgets(buf, static_cast<int>(n), f_)) return false;
  // If the line was longer than the buffer, drain until newline so the parser
  // never sees a broken tag sequence.
  size_t len = strlen(buf);
  if (len > 0 && buf[len - 1] != '\n' && !feof(f_)) {
    int c;
    while ((c = fgetc(f_)) != EOF && c != '\n') {
    }
  }
  return true;
}

int GpxReader::next(TrackPoint& out, bool& newSegment) {
  newSegment = false;
  for (;;) {
    if (carry_[0] == '\0') {
      if (!f_) return 0;
      if (!readLine(carry_, sizeof(carry_))) {
        if (f_ && ferror(f_)) return -1;
        return 0;
      }
    }
    char work[640];
    strncpy(work, carry_, sizeof(work) - 1);
    work[sizeof(work) - 1] = '\0';
    carry_[0] = '\0';
    const char* p = work;
    while (*p) {
      if (inPoint_) {
        const char* end = strstr(p, "</trkpt>");
        if (end) {
          scanPointTags(p, end, cur_);
          cur_.segStart = pendingSeg_;
          inPoint_ = false;
          out = cur_;
          newSegment = pendingSeg_;
          pendingSeg_ = false;
          // keep any rest of this chunk for the next call
          const char* rest = end + 8;
          strncpy(carry_, rest, sizeof(carry_) - 1);
          carry_[sizeof(carry_) - 1] = '\0';
          return 1;
        }
        scanPointTags(p, nullptr, cur_);
        p += strlen(p);
      } else {
        const char* seg = strstr(p, "<trkseg");
        const char* pt = strstr(p, "<trkpt");
        if (seg && (!pt || seg < pt)) {
          pendingSeg_ = true;
          p = seg + 7;
        } else if (pt) {
          cur_ = TrackPoint{};
          const char* la = strstr(pt, "lat=\"");
          const char* lo = strstr(pt, "lon=\"");
          if (!la || !lo) {
            // skip malformed tag
            p = pt + 6;
            continue;
          }
          cur_.lat = strtod(la + 5, nullptr);
          cur_.lon = strtod(lo + 5, nullptr);
          inPoint_ = true;
          p = pt + 6;
        } else {
          p += strlen(p);
        }
      }
    }
  }
}

bool GpxReader::fileStats(const char* path, TrackStats& out, const TrackConfig& cfg) {
  GpxReader r;
  if (!r.open(path)) return false;
  StatsAccumulator acc(cfg);
  TrackPoint p;
  bool newSeg = false;
  int rc = 0;
  while ((rc = r.next(p, newSeg)) == 1) {
    acc.add(p, newSeg);
  }
  r.close();
  if (rc < 0) return false;
  out = acc.finish();
  return true;
}

size_t GpxReader::loadDecimated(const char* path, TrackPoint* out, size_t maxPoints) {
  if (!out || maxPoints == 0) return 0;
  // Pass 1: count points
  size_t total = 0;
  {
    GpxReader r;
    if (!r.open(path)) return 0;
    TrackPoint p;
    bool ns = false;
    int rc = 0;
    while ((rc = r.next(p, ns)) == 1) total++;
    r.close();
    if (rc < 0) return 0;
  }
  if (total == 0) return 0;
  if (total <= maxPoints) {
    // Display cache can hold the whole track: load EVERY point (no decimation).
    GpxReader r;
    if (!r.open(path)) return 0;
    size_t n = 0;
    TrackPoint p;
    bool ns = false;
    int rc = 0;
    while ((rc = r.next(p, ns)) == 1) {
      if (ns) p.segStart = true;
      if (n < maxPoints) out[n++] = p;
    }
    r.close();
    return rc < 0 ? 0 : n;
  }
  // Display cap exceeded (very long track): merge ONLY pixel-nearby neighbours
  // (world distance < 1 px at zoom 16, ~2 m). Segment starts, the first point
  // and the last point are always kept. This is a display cache only: the GPX
  // file, statistics and point counts are computed from the full stream and
  // are never affected.
  const int kRefZoom = 16;
  const double ws = worldSizeAt(kRefZoom);
  bool haveKept = false;
  double keptX = 0.0, keptY = 0.0;
  size_t n = 0;
  bool lastKept = false;
  TrackPoint last{};
  GpxReader r;
  if (!r.open(path)) return 0;
  TrackPoint p;
  bool ns = false;
  int rc = 0;
  while ((rc = r.next(p, ns)) == 1) {
    if (ns) p.segStart = true;
    last = p;
    const double x = lonToWorldXAt(p.lon, ws);
    const double y = latToWorldYAt(p.lat, ws);
    const bool keep = ns || !haveKept || fabs(x - keptX) >= 1.0 || fabs(y - keptY) >= 1.0;
    if (keep && n < maxPoints) {
      out[n++] = p;
      keptX = x;
      keptY = y;
      haveKept = true;
      lastKept = true;
    } else {
      lastKept = false;
    }
  }
  r.close();
  if (rc < 0) return 0;
  if (total > 0 && !lastKept) {
    if (n > 0 && !out[n - 1].segStart) {
      out[n - 1] = last;
    } else if (n < maxPoints) {
      out[n++] = last;
    }
  }
  return n;
}

// ---------------------------------------------------------------------------
// display-only shape-preserving simplification (RDP, world pixels at zoom)
// ---------------------------------------------------------------------------
namespace {

double worldSizeAt(int zoom) {
  if (zoom < 0) zoom = 0;
  if (zoom > 22) zoom = 22;
  return 256.0 * static_cast<double>(1ULL << zoom);
}

double lonToWorldXAt(double lon, double ws) {
  if (lon < -180.0) lon = -180.0;
  if (lon > 180.0) lon = 180.0;
  return (lon + 180.0) / 360.0 * ws;
}

double latToWorldYAt(double lat, double ws) {
  if (lat > 85.05112878) lat = 85.05112878;
  if (lat < -85.05112878) lat = -85.05112878;
  const double rad = lat * kPi / 180.0;
  const double merc = log(tan(rad) + 1.0 / cos(rad));
  return (1.0 - merc / kPi) * 0.5 * ws;
}

double perpDistSq(double px, double py, double ax, double ay, double bx, double by) {
  const double dx = bx - ax;
  const double dy = by - ay;
  const double len2 = dx * dx + dy * dy;
  if (len2 <= 0.0) {
    const double ex = px - ax;
    const double ey = py - ay;
    return ex * ex + ey * ey;
  }
  double t = ((px - ax) * dx + (py - ay) * dy) / len2;
  if (t < 0.0) {
    t = 0.0;
  } else if (t > 1.0) {
    t = 1.0;
  }
  const double cx = ax + t * dx;
  const double cy = ay + t * dy;
  const double ex = px - cx;
  const double ey = py - cy;
  return ex * ex + ey * ey;
}

}  // namespace

size_t simplifyScratchBytes(size_t n) {
  const size_t flags = (n + 7) & ~static_cast<size_t>(7);
  return flags + (n + 1) * 8 + 16;
}

size_t simplifyForDisplay(const TrackPoint* pts, const double* wy, int zoom, size_t n, size_t maxPoints,
                          void* scratch, size_t scratchBytes, uint32_t* keptIdx, size_t keptCap,
                          double* outEpsPx) {
  if (outEpsPx) *outEpsPx = 0.0;
  if (!pts || n == 0 || !keptIdx || keptCap == 0) return 0;
  if (n <= maxPoints) {
    // Under the safety valve: identity list -> caller draws every point.
    const size_t m = n < keptCap ? n : keptCap;
    for (size_t i = 0; i < m; ++i) keptIdx[i] = static_cast<uint32_t>(i);
    return m;
  }
  if (!wy || !scratch) return 0;
  const size_t flagsBytes = (n + 7) & ~static_cast<size_t>(7);
  if (scratchBytes < flagsBytes + (n + 1) * 8) return 0;
  uint8_t* keep = static_cast<uint8_t*>(scratch);
  struct Range {
    uint32_t a;
    uint32_t b;
  };
  Range* stack = reinterpret_cast<Range*>(static_cast<uint8_t*>(scratch) + flagsBytes);
  const double ws = worldSizeAt(zoom);
  double eps = 0.75;
  size_t count = 0;
  for (int iter = 0; iter < 12; ++iter) {
    memset(keep, 0, n);
    size_t segStart = 0;
    while (segStart < n) {
      size_t segEnd = segStart;
      while (segEnd + 1 < n && !pts[segEnd + 1].segStart) ++segEnd;
      keep[segStart] = 1;
      keep[segEnd] = 1;
      if (segEnd > segStart + 1) {
        size_t sp = 0;
        stack[sp].a = static_cast<uint32_t>(segStart);
        stack[sp].b = static_cast<uint32_t>(segEnd);
        ++sp;
        while (sp > 0) {
          --sp;
          const uint32_t a = stack[sp].a;
          const uint32_t b = stack[sp].b;
          if (b <= a + 1) continue;
          const double ax = lonToWorldXAt(pts[a].lon, ws);
          const double ay = wy[a];
          const double bx = lonToWorldXAt(pts[b].lon, ws);
          const double by = wy[b];
          double best = -1.0;
          uint32_t idx = a;
          for (uint32_t i = a + 1; i < b; ++i) {
            const double d2 = perpDistSq(lonToWorldXAt(pts[i].lon, ws), wy[i], ax, ay, bx, by);
            if (d2 > best) {
              best = d2;
              idx = i;
            }
          }
          if (best > eps * eps) {
            keep[idx] = 1;
            if (sp + 2 <= n + 1) {
              stack[sp].a = a;
              stack[sp].b = idx;
              ++sp;
              stack[sp].a = idx;
              stack[sp].b = b;
              ++sp;
            } else {
              // defensive: keep everything in this range (never happens for a valid stack size)
              for (uint32_t i = a + 1; i < b; ++i) keep[i] = 1;
            }
          }
        }
      }
      segStart = segEnd + 1;
    }
    count = 0;
    for (size_t i = 0; i < n; ++i) {
      if (keep[i]) count++;
    }
    if (count <= maxPoints || eps >= 64.0) break;
    eps *= 2.0;
  }
  if (outEpsPx) *outEpsPx = eps;
  if (count <= keptCap) {
    size_t k = 0;
    for (size_t i = 0; i < n; ++i) {
      if (keep[i]) keptIdx[k++] = static_cast<uint32_t>(i);
    }
    return k;
  }
  // Fallback for an extremely wiggly path (tolerance already 64 px): pick a
  // subset of the kept points, always keeping the first and the last point.
  size_t k = 0;
  size_t seen = 0;
  const double step = static_cast<double>(count) / static_cast<double>(keptCap);
  for (size_t i = 0; i < n; ++i) {
    if (!keep[i]) continue;
    if (seen == 0 || static_cast<double>(seen) >= static_cast<double>(k) * step) {
      if (k < keptCap) keptIdx[k++] = static_cast<uint32_t>(i);
    }
    ++seen;
  }
  if (k > 0) keptIdx[k - 1] = static_cast<uint32_t>(n - 1);
  return k;
}

}  // namespace track
