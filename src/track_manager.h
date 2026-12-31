#pragma once

#include <stddef.h>
#include <stdint.h>

#include "track_core.h"

/*
 * TrackManager (V0.6) - GPX 1.1 track recorder + TF file manager.
 *
 * Device side glue around track_core:
 *   - state machine IDLE / RECORDING / PAUSED / SAVING / SAVED / ERROR
 *   - streaming GPX writer to /sdcard/tracks/YYYYMMDD_NNN.gpx.part, finalised
 *     (closing tags + rename) to .gpx on STOP; never overwrites an existing file
 *   - sampling driven ONLY from the main loop (trackmgr::loop(now)), never from
 *     GPS UART / BLE / PPS callbacks; reads LocationManager's current fix
 *   - history: directory scan (newest first), streaming stats per file,
 *     decimated PSRAM point cache for the selected track (map overlay)
 *   - boot recovery of leftover .part files (append closing tags + rename)
 */

namespace trackmgr {

enum class State : uint8_t {
  IDLE = 0,
  RECORDING,
  PAUSED,
  SAVING,
  SAVED,
  ERROR,
};

constexpr size_t kMaxHistory = 4;           // entries shown / scanned with stats
constexpr size_t kMaxCurrentPoints = 20000; // current track points in PSRAM (~0.96 MB); cap -> ERROR with reason
constexpr size_t kMaxHistCacheMax = 20000;  // display cache for ONE history track (~0.96 MB PSRAM)

// Display-only view of a track for the map overlay.
//   kept == nullptr : draw all `count` points (no decimation)
//   kept != nullptr : draw the `count` indices kept by the shape-preserving
//                     simplification (only used when a track exceeds the
//                     drawing safety valve). GPX / statistics are not affected.
struct DisplayView {
  const track::TrackPoint* pts = nullptr;
  const double* wy = nullptr;   // world Y at zoom (projection cache)
  const uint32_t* kept = nullptr;
  size_t count = 0;             // number of points (full) or kept indices
  size_t total = 0;             // total points in the track
  double epsPx = 0.0;           // RDP tolerance used (0 = full draw)
};

struct Status {
  State state = State::IDLE;
  char file[28] = "";        // final name, e.g. 20261230_001.gpx
  char error[64] = "";       // ERROR message
  uint32_t elapsedMs = 0;    // recording time excluding pause (live clock)
  uint32_t points = 0;
  double distanceM = 0.0;
  uint32_t rejectedJumps = 0;
  bool currentVisible = true;
  track::TrackStats stats;   // cached stats of the recorded points
};

struct HistEntry {
  char name[28] = "";        // e.g. 20261230_001.gpx
  bool statsOk = false;
  track::TrackStats stats;
};

void begin();
void loop(uint32_t nowMs);

// current recording control
void start(uint32_t nowMs);
void pause(uint32_t nowMs);
void resume(uint32_t nowMs);
void stop(uint32_t nowMs);
void discard();
void toggleCurrentVisible();
Status status();
const char* stateName(State s);

const track::TrackPoint* currentPoints();
size_t currentPointCount();
bool currentBounds(double& west, double& south, double& east, double& north);

// history files (newest first, at most kMaxHistory with stats)
void refreshHistory();
int historyCount();
int historyTotal();   // total *.gpx files in /tracks
int partialCount();   // leftover *.gpx.part files (incomplete recordings)
const HistEntry* historyEntry(int index);
bool selectHistory(int index);
int selectedHistory();
bool historyVisible();
void toggleHistoryVisible();
void clearHistorySelection();
bool deleteHistory(int index);
const track::TrackPoint* historyPoints();
size_t historyPointCount();
bool selectedBounds(double& west, double& south, double& east, double& north);

// Display layer (PSRAM projection cache + optional RDP simplification for the
// map overlay only). maxPts is the drawing safety valve: when the track has
// <= maxPts points the view is the full track (kept == nullptr).
bool displayCurrent(int zoom, size_t maxPts, DisplayView& out);
bool displayHistory(int zoom, size_t maxPts, DisplayView& out);

}  // namespace trackmgr
