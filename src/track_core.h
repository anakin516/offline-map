#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "location_manager.h"

/*
 * Track core (V0.6) - pure logic shared by the device TrackManager and the
 * PC host unit test. No Arduino / SD / FreeRTOS dependencies (stdio only).
 *
 *   TrackPoint / TrackConfig / TrackStats
 *   Sampler        sampling policy (1 s, 3 m, FIX only, jump rejection, segments)
 *   GpxWriter      streaming GPX 1.1 writer (header, trkseg, trkpt, finish)
 *   GpxReader      line-streaming GPX reader (points, stats, decimated load)
 *   computeStats() the one statistics implementation used for live, saved and
 *                  history tracks so the numbers always match the GPX data.
 *
 * GPX 1.1 layout written by GpxWriter:
 *   <gpx version="1.1" creator="Offline Map" xmlns=topografix ...
 *        xmlns:om="http://offline-map.local/gpx/1">
 *     <metadata><name>YYYYMMDD_NNN</name>[<time>..Z</time>]</metadata>
 *     <trk><name>YYYYMMDD_NNN</name>
 *       <trkseg>
 *         <trkpt lat=".." lon="..">
 *           [<ele>..</ele>] [<time>..Z</time>]
 *           [<extensions><om:speed_kmh>..</om:speed_kmh><om:course_deg>..</om:course_deg></extensions>]
 *         </trkpt>...
 *       </trkseg>
 *       ... (one <trkseg> per pause/resume, signal loss or rejected jump)
 *     </trk>
 *   </gpx>
 * ele/time/speed/course are written only when the point really has them
 * (missing values are never faked as 0).
 */

namespace track {

struct TrackPoint {
  double lat = 0.0;
  double lon = 0.0;
  float ele = 0.0f;
  bool hasEle = false;
  float speedKmh = 0.0f;
  bool hasSpeed = false;
  float courseDeg = 0.0f;
  bool hasCourse = false;
  uint32_t utcEpoch = 0;  // GPS UTC seconds since 1970 (NMEA RMC)
  bool hasUtc = false;
  bool segStart = false;  // first point of a new <trkseg>
};

// Sampling / statistics parameters (concentrated, easy to tune).
struct TrackConfig {
  uint32_t minIntervalMs = 1000;      // sampling interval: at most one point per second
  float minMoveM = 3.0f;              // minimum movement from last recorded point
  uint32_t maxFixAgeMs = 10000;       // data older than 10 s is never recorded
  float maxSpeedKmh = 300.0f;         // outlier / jump speed filter (interval & reported speed)
  float movingThresholdMps = 0.3f;    // moving-time threshold (~1.08 km/h)
  uint8_t jumpRejectLimit = 3;        // consecutive rejected jumps before opening a new segment there
  uint32_t flushIntervalMs = 2000;    // periodic fflush while recording
};

struct TrackStats {
  uint32_t points = 0;
  uint32_t segments = 0;
  double distanceM = 0.0;
  uint32_t durationSec = 0;    // sum of per-segment (last.time - first.time); pause/gaps excluded
  uint32_t movingSec = 0;      // intervals with avg speed >= movingThresholdMps
  float avgKmh = 0.0f;         // distance / duration (0 when duration == 0)
  float maxKmh = 0.0f;         // max filtered interval speed or reported point speed
  bool hasEle = false;
  float minEle = 0.0f;
  float maxEle = 0.0f;
  uint32_t outliers = 0;       // intervals/values rejected by the speed filter
  bool hasBounds = false;
  double minLat = 0.0, maxLat = 0.0, minLon = 0.0, maxLon = 0.0;
};

double haversineM(double lat1, double lon1, double lat2, double lon2);

void formatIsoUtc(uint32_t epoch, char* out, size_t n);   // "2026-12-30T10:43:34Z"
bool parseIsoUtc(const char* s, uint32_t& epoch);
bool utcDateYmd(uint32_t epoch, int& y, int& m, int& d);
// "YYYYMMDD_NNN" (or "00000000_NNN" when hasDate == false)
void makeTrackName(uint32_t epoch, bool hasDate, uint16_t index, char* out, size_t n);

// Incremental statistics accumulator (used by computeStats and GpxReader::fileStats).
class StatsAccumulator {
 public:
  explicit StatsAccumulator(const TrackConfig& cfg = TrackConfig()) : cfg_(cfg) {}
  void add(const TrackPoint& p, bool newSegment);
  TrackStats finish();

 private:
  void closeSegment();
  TrackConfig cfg_;
  TrackStats s_;
  bool hasPrev_ = false;
  double prevLat_ = 0.0, prevLon_ = 0.0;
  bool prevHasUtc_ = false;
  uint32_t prevUtc_ = 0;
  bool segFirstHasT_ = false;
  uint32_t segFirstT_ = 0;
  uint32_t segLastT_ = 0;
};

TrackStats computeStats(const TrackPoint* pts, size_t n, const TrackConfig& cfg = TrackConfig());

// ---- sampling policy -------------------------------------------------------
class Sampler {
 public:
  enum Result : uint8_t { SKIP = 0, RECORD = 1, RECORD_NEW_SEGMENT = 2 };
  explicit Sampler(const TrackConfig& cfg = TrackConfig()) : cfg_(cfg) {}
  // Start of a track or resume after pause: the next accepted point starts a new segment.
  void reset();
  // Called whenever there is no fresh valid fix; the next accepted point starts a new segment.
  void noteNoFix();
  // Feed one LocationManager fix sample. Returns what the recorder should do.
  Result onFix(const locmgr::LocationData& loc, uint32_t nowMs);
  bool hasLast() const { return hasLast_; }
  uint32_t rejectedJumps() const { return rejectedJumps_; }
  uint32_t skippedTooClose() const { return skippedTooClose_; }
  const TrackConfig& config() const { return cfg_; }

 private:
  TrackConfig cfg_;
  bool hasLast_ = false;
  uint32_t lastMs_ = 0;
  double lastLat_ = 0.0, lastLon_ = 0.0;
  bool newSegNext_ = true;
  uint8_t jumpRejects_ = 0;
  uint32_t rejectedJumps_ = 0;
  uint32_t skippedTooClose_ = 0;
};

// ---- GPX writer ------------------------------------------------------------
class GpxWriter {
 public:
  GpxWriter() = default;
  ~GpxWriter() { closeFail(); }
  GpxWriter(const GpxWriter&) = delete;
  GpxWriter& operator=(const GpxWriter&) = delete;

  // Creates/truncates the stream at path and writes the XML header + metadata +
  // <trk><name>. The caller is responsible for never passing an existing final
  // file path (TrackManager writes to a .part path).
  bool open(const char* path, const char* trackName, uint32_t metaEpoch, bool hasMetaTime);
  bool startSegment();
  bool writePoint(const TrackPoint& p);
  bool endSegment();
  // Closes the open <trkseg>, </trk>, </gpx>, flushes and closes the file.
  bool finish();
  // Closes the handle without closing tags (error / discard path).
  void closeFail();
  bool flush();
  bool isOpen() const { return f_ != nullptr; }
  bool failed() const { return failed_; }

 private:
  bool writeRaw(const char* s);
  bool writeFmt(const char* fmt, ...);
  FILE* f_ = nullptr;
  bool failed_ = false;
  bool inSeg_ = false;
  bool closed_ = false;
};

// ---- GPX reader (line streaming, never loads a whole file) ------------------
class GpxReader {
 public:
  GpxReader() = default;
  ~GpxReader() { close(); }
  bool open(const char* path);
  void close();
  // 1 = point returned, 0 = eof, -1 = read error
  int next(TrackPoint& out, bool& newSegment);
  // Stream the file and compute statistics (no point array needed).
  static bool fileStats(const char* path, TrackStats& out, const TrackConfig& cfg = TrackConfig());
  // Stream the file and keep at most maxPoints points for DISPLAY only.
  // Up to maxPoints every point is kept (no decimation). Beyond that, only
  // pixel-nearby points (sub-pixel neighbours at zoom 16) are merged; segment
  // starts, the first point and the last point are always kept. The GPX file,
  // statistics and point counts are never affected by this display cache.
  static size_t loadDecimated(const char* path, TrackPoint* out, size_t maxPoints);

 private:
  bool readLine(char* buf, size_t n);
  FILE* f_ = nullptr;
  bool pendingSeg_ = false;
  bool inPoint_ = false;
  TrackPoint cur_;
  char carry_[640] = "";
};

// ---- display-only shape-preserving simplification (Ramer-Douglas-Peucker) ----
// Used ONLY for the map drawing layer when a track has more points than the
// drawing safety valve. Works in world-pixel space at the given zoom, per
// <trkseg>. Corners/extrema are kept; the tolerance starts at 0.75 px and is
// doubled until the result fits maxPoints (or 64 px is reached). When
// n <= maxPoints the identity list 0..n-1 is returned (eps = 0): full draw.
//   wy      world Y of each point at `zoom` (mapmath::latToWorldY)
//   scratch temporary buffer, size >= simplifyScratchBytes(n)
size_t simplifyScratchBytes(size_t n);
size_t simplifyForDisplay(const TrackPoint* pts, const double* wy, int zoom, size_t n, size_t maxPoints,
                          void* scratch, size_t scratchBytes, uint32_t* keptIdx, size_t keptCap,
                          double* outEpsPx);

}  // namespace track
