#include "track_manager.h"

#include <Arduino.h>
#include <dirent.h>
#include <errno.h>
#include <esp_heap_caps.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include "app_log.h"
#include "location_manager.h"
#include "map_config.h"
#include "map_math.h"
#include "tf_storage.h"

namespace trackmgr {

namespace {

const char* const kTracksDir = "/sdcard/tracks";
const track::TrackConfig kCfg = track::TrackConfig();

track::GpxWriter g_writer;
track::Sampler g_sampler(kCfg);
track::TrackPoint* g_pts = nullptr;        // PSRAM: current track
size_t g_ptCount = 0;
uint32_t g_jumpBase = 0;

State g_state = State::IDLE;
char g_file[28] = "";
char g_error[64] = "";
char g_partPath[72] = "";
char g_finalPath[72] = "";
uint32_t g_accMs = 0;
uint32_t g_segStartMs = 0;
uint32_t g_lastFlushMs = 0;
bool g_currVisible = true;
bool g_loggedFull = false;

// cached statistics of the current points
track::TrackStats g_stats;
bool g_statsDirty = true;

// history
HistEntry g_hist[kMaxHistory];
int g_histN = 0;
int g_histTotal = 0;
int g_partial = 0;
int g_sel = -1;
bool g_histVisible = true;
track::TrackPoint* g_histPts = nullptr;    // PSRAM: display cache of the selected history track
size_t g_histPtN = 0;

// ---- display-layer caches (PSRAM): world-Y projection + RDP kept indices ----
// These NEVER feed back into the GPX file, the statistics or the point count.
double* g_curWy = nullptr;
double* g_histWy = nullptr;
uint32_t* g_curKept = nullptr;
uint32_t* g_histKept = nullptr;
void* g_rdpScratch = nullptr;
size_t g_rdpScratchBytes = 0;
uint32_t g_curGen = 0;
uint32_t g_histGen = 0;
int g_curWyZoom = -1;
size_t g_curWyN = 0;
int g_histWyZoom = -1;
size_t g_histWyN = 0;
struct SimCache {
  bool valid = false;
  int zoom = -1;
  size_t maxPts = 0;
  size_t srcN = 0;
  uint32_t gen = 0;
  size_t keptN = 0;
  double epsPx = 0.0;
};
SimCache g_curSim;
SimCache g_histSim;

void* psAlloc(size_t bytes) {
  void* p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (!p) p = malloc(bytes);
  return p;
}

bool pathExists(const char* p) {
  struct stat st;
  return p && stat(p, &st) == 0;
}

bool endsWith(const char* s, const char* suf) {
  if (!s || !suf) return false;
  const size_t a = strlen(s);
  const size_t b = strlen(suf);
  return a >= b && strcmp(s + a - b, suf) == 0;
}

const track::TrackStats& cachedStats() {
  if (g_statsDirty) {
    g_stats = track::computeStats(g_pts, g_ptCount, kCfg);
    g_statsDirty = false;
  }
  return g_stats;
}

void setError(const char* msg) {
  g_state = State::ERROR;
  strlcpy(g_error, msg ? msg : "错误", sizeof(g_error));
}

void refreshHistoryInternal(bool keepSelectionByName);

// Write/flush failed while RECORDING: close the handle, keep the .part file
// (boot recovery may salvage it), report ERROR; never crash.
void failRecording(const char* msg) {
  g_writer.closeFail();
  setError(msg);
  APPLOG("[TRK] ERROR %s file=%s points=%u\n", g_error, g_file, static_cast<unsigned>(g_ptCount));
}

void finalizeNow() {
  const bool ok = g_writer.finish();
  if (!ok) {
    setError("写入/关闭文件失败");
    APPLOG("[TRK] finalize failed: writer error file=%s\n", g_file);
    return;
  }
  if (pathExists(g_finalPath)) {
    setError("目标文件已存在，拒绝覆盖");
    APPLOG("[TRK] finalize refused: %s exists\n", g_finalPath);
    return;
  }
  if (rename(g_partPath, g_finalPath) != 0) {
    setError("文件改名失败");
    APPLOG("[TRK] rename failed errno=%d %s -> %s\n", errno, g_partPath, g_finalPath);
    return;
  }
  g_state = State::SAVED;
  g_error[0] = '\0';
  const track::TrackStats& s = cachedStats();
  APPLOG("[TRK] saved file=%s points=%u dist=%.1fm dur=%lus avg=%.1fkm/h max=%.1fkm/h\n", g_file,
         static_cast<unsigned>(s.points), s.distanceM, static_cast<unsigned long>(s.durationSec),
         static_cast<double>(s.avgKmh), static_cast<double>(s.maxKmh));
  // the new .gpx is now part of the history list
  if (tf::mounted()) refreshHistoryInternal(true);
}

// Recover leftover .part files from an abnormal exit (power loss / reset):
// if the file ends on a complete </trkpt> or <trkseg>, append the closing
// tags and rename to .gpx. Otherwise leave it as .part (counted in the UI).
void recoverIncomplete() {
  DIR* d = opendir(kTracksDir);
  if (!d) return;
  int recovered = 0;
  struct dirent* e = nullptr;
  while ((e = readdir(d)) != nullptr) {
    if (!endsWith(e->d_name, ".gpx.part")) continue;
    char nm[40];
    strlcpy(nm, e->d_name, sizeof(nm));
    char part[80];
    char fin[80];
    snprintf(part, sizeof(part), "%s/%s", kTracksDir, nm);
    const size_t nl = strlen(nm);
    snprintf(fin, sizeof(fin), "%s/%.*s", kTracksDir, static_cast<int>(nl > 5 ? nl - 5 : 0), nm);
    if (pathExists(fin)) {
      APPLOG("[TRK] recovery skipped (final exists): %s\n", nm);
      continue;
    }
    FILE* f = fopen(part, "r+b");
    if (!f) continue;
    if (fseek(f, 0, SEEK_END) != 0) {
      fclose(f);
      continue;
    }
    const long sz = ftell(f);
    if (sz <= 0) {
      fclose(f);
      continue;
    }
    const long back = sz > 160 ? 160 : sz;
    fseek(f, -back, SEEK_END);
    char tail[200];
    const size_t rd = fread(tail, 1, static_cast<size_t>(back), f);
    tail[rd] = '\0';
    // trim trailing whitespace
    size_t tl = rd;
    while (tl > 0 && (tail[tl - 1] == '\n' || tail[tl - 1] == '\r' || tail[tl - 1] == ' ' || tail[tl - 1] == '\t')) {
      tail[--tl] = '\0';
    }
    const bool endPoint = (tl >= 8) && (strcmp(tail + tl - 8, "</trkpt>") == 0);
    const bool endSeg = (tl >= 8) && (strcmp(tail + tl - 8, "<trkseg>") == 0);
    if (!endPoint && !endSeg) {
      fclose(f);
      APPLOG("[TRK] recovery skipped (incomplete tail): %s\n", nm);
      continue;
    }
    fseek(f, 0, SEEK_END);
    unsigned char nlc = '\n';
    (void)fwrite(&nlc, 1, 1, f);
    const char* closing = "    </trkseg>\n  </trk>\n</gpx>\n";
    const bool wok = fputs(closing, f) != EOF && fflush(f) == 0;
    fclose(f);
    if (!wok) {
      APPLOG("[TRK] recovery write failed: %s\n", nm);
      continue;
    }
    if (rename(part, fin) == 0) {
      recovered++;
      APPLOG("[TRK] recovered incomplete file -> %s\n", fin);
    } else {
      APPLOG("[TRK] recovery rename failed errno=%d: %s\n", errno, nm);
    }
  }
  closedir(d);
  if (recovered > 0) APPLOG("[TRK] recovered %d incomplete file(s)\n", recovered);
}

void refreshHistoryInternal(bool keepSelectionByName) {
  char selName[28] = "";
  if (keepSelectionByName && g_sel >= 0 && g_sel < g_histN) strlcpy(selName, g_hist[g_sel].name, sizeof(selName));
  g_histN = 0;
  g_histTotal = 0;
  g_partial = 0;
  if (!tf::mounted()) {
    clearHistorySelection();
    return;
  }
  DIR* d = opendir(kTracksDir);
  if (!d) return;
  char names[48][28];
  int n = 0;
  struct dirent* e = nullptr;
  while ((e = readdir(d)) != nullptr) {
    if (endsWith(e->d_name, ".gpx")) {
      if (n < 48) strlcpy(names[n++], e->d_name, sizeof(names[0]));
      g_histTotal++;
    } else if (endsWith(e->d_name, ".gpx.part")) {
      g_partial++;
    }
  }
  closedir(d);
  // newest first (names are YYYYMMDD_NNN.gpx -> lexicographic order is chronological)
  for (int i = 1; i < n; ++i) {
    char key[28];
    strlcpy(key, names[i], sizeof(key));
    int j = i - 1;
    while (j >= 0 && strcmp(names[j], key) < 0) {
      strlcpy(names[j + 1], names[j], sizeof(names[0]));
      --j;
    }
    strlcpy(names[j + 1], key, sizeof(names[0]));
  }
  const int m = (n < static_cast<int>(kMaxHistory)) ? n : static_cast<int>(kMaxHistory);
  for (int i = 0; i < m; ++i) {
    strlcpy(g_hist[i].name, names[i], sizeof(g_hist[i].name));
    char path[80];
    snprintf(path, sizeof(path), "%s/%.27s", kTracksDir, names[i]);
    g_hist[i].statsOk = track::GpxReader::fileStats(path, g_hist[i].stats, kCfg);
    if (!g_hist[i].statsOk) g_hist[i].stats = track::TrackStats{};
  }
  g_histN = m;
  // keep the selection only if the same file is still in the list
  if (g_sel >= 0) {
    int found = -1;
    for (int i = 0; i < g_histN; ++i) {
      if (strcmp(g_hist[i].name, selName) == 0) {
        found = i;
        break;
      }
    }
    if (found < 0) {
      clearHistorySelection();
    } else {
      g_sel = found;
    }
  }
  APPLOG("[TRK] history files=%d shown=%d partial=%d\n", g_histTotal, g_histN, g_partial);
}

}  // namespace

const char* stateName(State s) {
  switch (s) {
    case State::RECORDING: return "RECORDING";
    case State::PAUSED: return "PAUSED";
    case State::SAVING: return "SAVING";
    case State::SAVED: return "SAVED";
    case State::ERROR: return "ERROR";
    default: return "IDLE";
  }
}

void begin() {
  if (!g_pts) g_pts = static_cast<track::TrackPoint*>(psAlloc(sizeof(track::TrackPoint) * kMaxCurrentPoints));
  if (!g_histPts) g_histPts = static_cast<track::TrackPoint*>(psAlloc(sizeof(track::TrackPoint) * kMaxHistCacheMax));
  if (!g_curWy) g_curWy = static_cast<double*>(psAlloc(sizeof(double) * kMaxCurrentPoints));
  if (!g_histWy) g_histWy = static_cast<double*>(psAlloc(sizeof(double) * kMaxHistCacheMax));
  if (!g_curKept) g_curKept = static_cast<uint32_t*>(psAlloc(sizeof(uint32_t) * kMaxCurrentPoints));
  if (!g_histKept) g_histKept = static_cast<uint32_t*>(psAlloc(sizeof(uint32_t) * kMaxHistCacheMax));
  if (!g_rdpScratch) {
    const size_t nmax = kMaxCurrentPoints > kMaxHistCacheMax ? kMaxCurrentPoints : kMaxHistCacheMax;
    g_rdpScratchBytes = track::simplifyScratchBytes(nmax);
    g_rdpScratch = psAlloc(g_rdpScratchBytes);
  }
  g_ptCount = 0;
  g_state = State::IDLE;
  g_file[0] = '\0';
  g_error[0] = '\0';
  g_partPath[0] = '\0';
  g_finalPath[0] = '\0';
  g_accMs = 0;
  g_statsDirty = true;
  g_histN = 0;
  g_histTotal = 0;
  g_partial = 0;
  g_sel = -1;
  g_histPtN = 0;
  g_histVisible = true;
  g_currVisible = true;
  g_curGen++;
  g_histGen++;
  g_curWyN = 0;
  g_curWyZoom = -1;
  g_histWyN = 0;
  g_histWyZoom = -1;
  g_curSim = SimCache{};
  g_histSim = SimCache{};
  if (tf::mounted()) {
    mkdir(kTracksDir, 0777);  // ignore EEXIST
    recoverIncomplete();
  }
  APPLOG("[TRK] manager ready dir=%s currentCap=%u histCacheCap=%u psram pts=%d hist=%d wy=%d/%d kept=%d/%d rdp=%uB\n",
         kTracksDir, static_cast<unsigned>(kMaxCurrentPoints), static_cast<unsigned>(kMaxHistCacheMax),
         g_pts ? 1 : 0, g_histPts ? 1 : 0, g_curWy ? 1 : 0, g_histWy ? 1 : 0, g_curKept ? 1 : 0,
         g_histKept ? 1 : 0, static_cast<unsigned>(g_rdpScratchBytes));
}

void loop(uint32_t nowMs) {
  if (g_state == State::SAVING) {
    finalizeNow();
    return;
  }
  if (g_state != State::RECORDING) return;
  if (!tf::mounted()) {
    failRecording("TF 卡未挂载/已拔出");
    return;
  }
  if (!g_pts) {
    failRecording("内存不足");
    return;
  }
  const locmgr::Status ls = locmgr::status();
  const bool fresh = ls.inputEnabled && ls.fixState == locmgr::FixState::FIX && ls.current.fixValid &&
                     ls.ageMs <= kCfg.maxFixAgeMs;
  if (!fresh) {
    g_sampler.noteNoFix();  // invalid / stale data is never written; next fix starts a new segment
  } else {
    const track::Sampler::Result r = g_sampler.onFix(ls.current, nowMs);
    if (r != track::Sampler::SKIP) {
      if (g_ptCount >= kMaxCurrentPoints) {
        // point cap reached: stop with an explicit reason (never silently drop
        // points). The .part file holds all recorded points and is recovered as
        // a .gpx on the next boot.
        if (!g_loggedFull) {
          g_loggedFull = true;
          APPLOG("[TRK] point cap %u reached -> ERROR (stop recording)\n", static_cast<unsigned>(kMaxCurrentPoints));
          failRecording("点数达上限 20000，已停止记录（.part 保留，重启可恢复）");
        }
        return;
      }
      track::TrackPoint p;
      p.lat = ls.current.latitude;
      p.lon = ls.current.longitude;
      if (ls.current.hasAltitude) {
        p.hasEle = true;
        p.ele = ls.current.altitudeM;
      }
      if (ls.current.hasSpeed) {
        p.hasSpeed = true;
        p.speedKmh = ls.current.speedKmh;
      }
      if (ls.current.hasCourse) {
        p.hasCourse = true;
        p.courseDeg = ls.current.courseDeg;
      }
      if (ls.current.hasUtc && ls.current.utcEpoch > 0) {
        p.hasUtc = true;
        p.utcEpoch = ls.current.utcEpoch;
      }
      p.segStart = (r == track::Sampler::RECORD_NEW_SEGMENT);
      if (p.segStart) {
        if (!g_writer.startSegment()) {
          failRecording("写入失败（TF 卡异常？）");
          return;
        }
      }
      if (!g_writer.writePoint(p)) {
        failRecording("写入失败（TF 卡异常？）");
        return;
      }
      g_pts[g_ptCount++] = p;
      g_statsDirty = true;
      g_curGen++;
    }
  }
  if (static_cast<uint32_t>(nowMs - g_lastFlushMs) >= kCfg.flushIntervalMs) {
    g_lastFlushMs = nowMs;
    if (!g_writer.flush()) {
      failRecording("写入刷新失败（TF 卡异常？）");
      return;
    }
  }
}

void start(uint32_t nowMs) {
  if (g_state == State::RECORDING || g_state == State::PAUSED || g_state == State::SAVING) return;
  // new track: clear previous current track (SAVED/ERROR/IDLE)
  g_ptCount = 0;
  g_statsDirty = true;
  g_curGen++;
  g_curWyN = 0;
  g_curWyZoom = -1;
  g_curSim = SimCache{};
  g_sampler.reset();
  g_jumpBase = g_sampler.rejectedJumps();
  g_accMs = 0;
  g_segStartMs = nowMs;
  g_error[0] = '\0';
  g_file[0] = '\0';
  g_partPath[0] = '\0';
  g_finalPath[0] = '\0';
  g_loggedFull = false;
  g_currVisible = true;
  if (!tf::mounted()) {
    setError("TF 卡未挂载，无法记录");
    APPLOG("[TRK] start failed: TF not mounted\n");
    return;
  }
  mkdir(kTracksDir, 0777);  // ignore EEXIST
  // date for the file name: NMEA UTC of the current fix first, system time second
  const locmgr::Status ls = locmgr::status();
  uint32_t dateEpoch = 0;
  bool hasDate = false;
  if (ls.current.hasUtc && ls.current.utcEpoch > 0) {
    dateEpoch = ls.current.utcEpoch;
    hasDate = true;
  } else {
    const time_t t = time(nullptr);
    if (t > 1600000000) {
      dateEpoch = static_cast<uint32_t>(t);
      hasDate = true;
    }
  }
  char base[24];
  char tpath[72];
  char fpath[72];
  bool found = false;
  for (uint16_t idx = 1; idx <= 9999; ++idx) {
    track::makeTrackName(dateEpoch, hasDate, idx, base, sizeof(base));
    snprintf(tpath, sizeof(tpath), "%s/%s.gpx.part", kTracksDir, base);
    snprintf(fpath, sizeof(fpath), "%s/%s.gpx", kTracksDir, base);
    if (!pathExists(tpath) && !pathExists(fpath)) {
      found = true;
      break;
    }
  }
  if (!found) {
    setError("轨迹文件序号已满");
    APPLOG("[TRK] start failed: no free file index\n");
    return;
  }
  if (!g_writer.open(tpath, base, dateEpoch, hasDate)) {
    setError("创建轨迹文件失败（TF 卡异常？）");
    APPLOG("[TRK] start failed: cannot create %s\n", tpath);
    return;
  }
  strlcpy(g_partPath, tpath, sizeof(g_partPath));
  strlcpy(g_finalPath, fpath, sizeof(g_finalPath));
  snprintf(g_file, sizeof(g_file), "%s.gpx", base);
  g_state = State::RECORDING;
  g_lastFlushMs = nowMs;
  APPLOG("[TRK] start file=%s tmp=%s\n", g_file, g_partPath);
}

void pause(uint32_t nowMs) {
  if (g_state != State::RECORDING) return;
  g_accMs += static_cast<uint32_t>(nowMs - g_segStartMs);
  g_state = State::PAUSED;
  if (!g_writer.flush()) {
    failRecording("写入刷新失败（TF 卡异常？）");
    return;
  }
  APPLOG("[TRK] pause file=%s points=%u elapsed=%lums\n", g_file, static_cast<unsigned>(g_ptCount),
         static_cast<unsigned long>(g_accMs));
}

void resume(uint32_t nowMs) {
  if (g_state != State::PAUSED) return;
  g_segStartMs = nowMs;
  g_state = State::RECORDING;
  g_sampler.reset();  // next accepted fix opens a new <trkseg> in the same <trk>
  APPLOG("[TRK] resume file=%s (new segment)\n", g_file);
}

void stop(uint32_t nowMs) {
  if (g_state == State::RECORDING) {
    g_accMs += static_cast<uint32_t>(nowMs - g_segStartMs);
    g_state = State::SAVING;
    APPLOG("[TRK] stop file=%s points=%u elapsed=%lums\n", g_file, static_cast<unsigned>(g_ptCount),
           static_cast<unsigned long>(g_accMs));
  } else if (g_state == State::PAUSED) {
    g_state = State::SAVING;
    APPLOG("[TRK] stop file=%s (paused) points=%u elapsed=%lums\n", g_file, static_cast<unsigned>(g_ptCount),
           static_cast<unsigned long>(g_accMs));
  }
}

void discard() {
  if (g_state == State::RECORDING || g_state == State::PAUSED || g_state == State::ERROR) {
    g_writer.closeFail();
    if (g_partPath[0]) {
      remove(g_partPath);
      APPLOG("[TRK] discard removed tmp=%s\n", g_partPath);
    }
  } else if (g_state == State::SAVING) {
    g_writer.closeFail();
    if (g_partPath[0]) remove(g_partPath);
  }
  g_ptCount = 0;
  g_statsDirty = true;
  g_curGen++;
  g_curWyN = 0;
  g_curWyZoom = -1;
  g_curSim = SimCache{};
  g_accMs = 0;
  g_error[0] = '\0';
  g_file[0] = '\0';
  g_partPath[0] = '\0';
  g_finalPath[0] = '\0';
  g_sampler.reset();
  g_currVisible = true;
  const State prev = g_state;
  g_state = State::IDLE;
  APPLOG("[TRK] discard from %s -> IDLE\n", stateName(prev));
}

void toggleCurrentVisible() { g_currVisible = !g_currVisible; }

Status status() {
  Status st;
  st.state = g_state;
  strlcpy(st.file, g_file, sizeof(st.file));
  strlcpy(st.error, g_error, sizeof(st.error));
  st.elapsedMs = g_accMs;
  if (g_state == State::RECORDING) {
    st.elapsedMs += static_cast<uint32_t>(millis() - g_segStartMs);
  }
  st.points = static_cast<uint32_t>(g_ptCount);
  st.rejectedJumps = g_sampler.rejectedJumps() - g_jumpBase;
  st.currentVisible = g_currVisible;
  st.stats = cachedStats();
  st.distanceM = st.stats.distanceM;
  return st;
}

const track::TrackPoint* currentPoints() { return g_pts; }
size_t currentPointCount() { return g_ptCount; }

bool currentBounds(double& west, double& south, double& east, double& north) {
  const track::TrackStats& s = cachedStats();
  if (!s.hasBounds) return false;
  west = s.minLon;
  south = s.minLat;
  east = s.maxLon;
  north = s.maxLat;
  return true;
}

// ---------------------------------------------------------------------------
// history
// ---------------------------------------------------------------------------
void refreshHistory() { refreshHistoryInternal(true); }
int historyCount() { return g_histN; }
int historyTotal() { return g_histTotal; }
int partialCount() { return g_partial; }

const HistEntry* historyEntry(int index) {
  if (index < 0 || index >= g_histN) return nullptr;
  return &g_hist[index];
}

bool selectHistory(int index) {
  if (index < 0 || index >= g_histN) return false;
  if (!g_histPts) return false;
  char path[80];
  snprintf(path, sizeof(path), "%s/%.27s", kTracksDir, g_hist[index].name);
  const size_t n = track::GpxReader::loadDecimated(path, g_histPts, kMaxHistCacheMax);
  g_histGen++;
  g_histWyN = 0;
  g_histWyZoom = -1;
  g_histSim = SimCache{};
  if (n == 0) {
    g_sel = -1;
    g_histPtN = 0;
    APPLOG("[TRK] history load failed: %s\n", path);
    return false;
  }
  g_histPtN = n;
  g_sel = index;
  g_histVisible = true;
  APPLOG("[TRK] history select %s points=%lu shown=%u (display cache, full track stats from file)\n",
         g_hist[index].name, static_cast<unsigned long>(g_hist[index].stats.points), static_cast<unsigned>(n));
  return true;
}

int selectedHistory() { return g_sel; }
bool historyVisible() { return g_histVisible; }
void toggleHistoryVisible() { g_histVisible = !g_histVisible; }

void clearHistorySelection() {
  g_sel = -1;
  g_histPtN = 0;
  g_histVisible = true;
  g_histGen++;
  g_histWyN = 0;
  g_histWyZoom = -1;
  g_histSim = SimCache{};
}

bool deleteHistory(int index) {
  if (index < 0 || index >= g_histN) return false;
  char path[80];
  snprintf(path, sizeof(path), "%s/%s", kTracksDir, g_hist[index].name);
  if (remove(path) != 0) {
    APPLOG("[TRK] delete failed errno=%d: %s\n", errno, path);
    return false;
  }
  APPLOG("[TRK] deleted %s\n", path);
  if (g_sel == index) {
    clearHistorySelection();
    refreshHistoryInternal(false);
  } else {
    refreshHistoryInternal(true);
  }
  return true;
}

const track::TrackPoint* historyPoints() { return g_histPts; }
size_t historyPointCount() { return g_histPtN; }

bool selectedBounds(double& west, double& south, double& east, double& north) {
  if (g_sel < 0 || g_sel >= g_histN) return false;
  const track::TrackStats& s = g_hist[g_sel].stats;
  if (!s.hasBounds) return false;
  west = s.minLon;
  south = s.minLat;
  east = s.maxLon;
  north = s.maxLat;
  return true;
}

// ---------------------------------------------------------------------------
// display layer: PSRAM world-Y projection cache + shape-preserving RDP only
// when a track exceeds the drawing safety valve.
// ---------------------------------------------------------------------------
namespace {

bool ensureWy(const track::TrackPoint* pts, size_t n, double* wy, int zoom, int& wyZoom, size_t& wyN) {
  if (!pts || !wy) return false;
  if (wyZoom != zoom || wyN > n) {
    wyN = 0;
    wyZoom = zoom;
  }
  for (size_t i = wyN; i < n; ++i) {
    wy[i] = mapmath::latToWorldY(pts[i].lat, zoom);
  }
  wyN = n;
  return true;
}

bool buildView(const track::TrackPoint* pts, size_t n, double* wy, int zoom,
               int& wyZoom, size_t& wyN, SimCache& sim, uint32_t gen, uint32_t* kept, size_t keptCap,
               size_t maxPts, DisplayView& out) {
  out = DisplayView{};
  if (!pts || n == 0 || !wy || !kept) return false;
  if (!ensureWy(pts, n, wy, zoom, wyZoom, wyN)) return false;
  out.pts = pts;
  out.wy = wy;
  out.total = n;
  if (n <= maxPts) {
    // Under the safety valve: full draw, every recorded point.
    out.kept = nullptr;
    out.count = n;
    return true;
  }
  if (!(sim.valid && sim.zoom == zoom && sim.maxPts == maxPts && sim.srcN == n && sim.gen == gen)) {
    double eps = 0.0;
    const size_t kn = track::simplifyForDisplay(pts, wy, zoom, n, maxPts, g_rdpScratch, g_rdpScratchBytes,
                                                kept, keptCap, &eps);
    if (kn == 0 || kn > keptCap) return false;  // caller falls back to no overlay rather than wrong data
    sim.valid = true;
    sim.zoom = zoom;
    sim.maxPts = maxPts;
    sim.srcN = n;
    sim.gen = gen;
    sim.keptN = kn;
    sim.epsPx = eps;
    APPLOG("[TRK] display simplify %s points=%u -> %u (RDP eps=%.2fpx zoom=%d; GPX/stats unchanged)\n",
           kept == g_curKept ? "current" : "history", static_cast<unsigned>(n), static_cast<unsigned>(kn), eps, zoom);
  }
  out.kept = kept;
  out.count = sim.keptN;
  out.epsPx = sim.epsPx;
  return true;
}

}  // namespace

bool displayCurrent(int zoom, size_t maxPts, DisplayView& out) {
  return buildView(g_pts, g_ptCount, g_curWy, zoom, g_curWyZoom, g_curWyN, g_curSim, g_curGen, g_curKept,
                   kMaxCurrentPoints, maxPts, out);
}

bool displayHistory(int zoom, size_t maxPts, DisplayView& out) {
  if (g_sel < 0) {
    out = DisplayView{};
    return false;
  }
  return buildView(g_histPts, g_histPtN, g_histWy, zoom, g_histWyZoom, g_histWyN, g_histSim, g_histGen, g_histKept,
                   kMaxHistCacheMax, maxPts, out);
}

}  // namespace trackmgr
