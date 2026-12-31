#include "gps_pps.h"

#include <Arduino.h>
#include <esp_timer.h>
#include <stdio.h>
#include <string.h>
#include <sys/time.h>

#include "app_log.h"
#include "map_config.h"

using pps::State;  // the anonymous-namespace code below uses the enum unqualified

/*
 * PPS edge capture + statistics + GPS time sync.
 *
 * ISR contract: read esp_timer_get_time() into a 64-bit slot guarded by a
 * portMUX (64-bit access is not atomic on ESP32) and bump a counter. No
 * logging, no NVS, no float, no blocking call inside the ISR.
 *
 * Everything else (statistics, lock decision, settimeofday, logging) runs in
 * poll() on the main loop task, at most once per edge (1 Hz).
 */

namespace {

constexpr int kPin = mapcfg::kGpsPpsPin;

const char* modeName() {
#if PPS_INPUT_MODE == PPS_INPUT_PULL_UP
  return "INPUT_PULL_UP";
#elif PPS_INPUT_MODE == PPS_INPUT_FLOAT
  return "INPUT_FLOAT";
#else
  return "INPUT_PULL_DOWN";
#endif
}

}  // namespace

#if PPS_ENABLE

namespace {

constexpr int64_t kGlitchMinUs = 200000;    // 200 ms
constexpr int64_t kGlitchMaxUs = 2000000;   // 2 s
constexpr int64_t kLockTolUs = 50000;       // +-50 ms around 1 s
constexpr uint32_t kLockNeed = 3;           // consecutive good intervals
constexpr int kWindow = 15;                 // median/avg window (odd)
constexpr uint32_t kSignalLostMs = 3000;    // no edge for 3 s -> lost
constexpr uint32_t kStatsLogMs = 10000;     // periodic stats line
constexpr uint32_t kIdleLogMs = 30000;      // periodic "not detected" line
constexpr uint32_t kFirstIdleLogMs = 3000;  // first "not detected" line
constexpr uint32_t kResyncMs = 60000;       // re-apply settimeofday
constexpr uint32_t kRmcWaitMs = 1200;       // wait for the RMC after an edge

portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
volatile int64_t g_edgeUs = 0;
volatile uint32_t g_edgeCount = 0;

bool g_haveEdge = false;
bool g_edgeRising = true;   // decided once at begin() from the idle level
uint32_t g_seenCount = 0;
int64_t g_prevEdgeUs = 0;
uint32_t g_lastEdgeMs = 0;

int32_t g_window[kWindow];
int g_windowLen = 0;
int g_windowPos = 0;

uint32_t g_validIntervals = 0;
uint32_t g_glitchCount = 0;
uint32_t g_lostCount = 0;
uint32_t g_streak = 0;
int32_t g_lastIntervalUs = 0;
int32_t g_avgUs = 0;
int32_t g_medianUs = 0;
State g_state = State::PPS_NOT_DETECTED;

// Latest RMC UTC (pushed by the NMEA parser)
bool g_haveRmc = false;
bool g_rmcActive = false;
int64_t g_rmcEpoch = 0;
int64_t g_rmcRxUs = 0;

// Pending sync triggered by an edge
bool g_syncPending = false;
bool g_syncBaseHave = false;
int64_t g_syncBaseEpoch = 0;
int64_t g_syncEdgeUs = 0;
uint32_t g_syncPendingMs = 0;

bool g_timeSynced = false;
uint32_t g_syncCount = 0;
int32_t g_lastPhaseUs = 0;
int32_t g_lastRmcDelayUs = 0;
int32_t g_driftPpm = 0;
uint32_t g_lastSyncMs = 0;
int64_t g_lastSyncEspUs = 0;
int64_t g_lastSyncSysUs = 0;
char g_lastSyncUtc[24] = "";

uint32_t g_lastStatsLogMs = 0;
uint32_t g_lastIdleLogMs = 0;
bool g_loggedNoRmc = false;

void IRAM_ATTR ppsIsr() {
  const int64_t t = esp_timer_get_time();
  portENTER_CRITICAL_ISR(&g_mux);
  g_edgeUs = t;
  g_edgeCount = g_edgeCount + 1;
  portEXIT_CRITICAL_ISR(&g_mux);
}

int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= (m <= 2) ? 1 : 0;
  const int64_t era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = static_cast<unsigned>(y - era * 400);
  const unsigned doy = (153u * (m + (m > 2 ? -3u : 9u)) + 2u) / 5u + d - 1u;
  const unsigned doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
  return era * 146097 + static_cast<int64_t>(doe) - 719468;
}

int64_t utcToEpoch(int year, int month, int day, int hour, int minute, int second) {
  return daysFromCivil(year, static_cast<unsigned>(month), static_cast<unsigned>(day)) * 86400LL +
         hour * 3600LL + minute * 60LL + second;
}

void formatUtc(int64_t epoch, char* out, size_t outLen) {
  if (!out || outLen == 0) return;
  int64_t days = epoch / 86400;
  int64_t rem = epoch % 86400;
  if (rem < 0) {
    rem += 86400;
    days -= 1;
  }
  const int64_t z = days + 719468;
  const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
  const unsigned doe = static_cast<unsigned>(z - era * 146097);
  const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  const unsigned mp = (5 * doy + 2) / 153;
  const unsigned d = doy - (153 * mp + 2) / 5 + 1;
  const int m = static_cast<int>(mp) + (mp < 10 ? 3 : -9);
  const int y = static_cast<int>(yoe) + static_cast<int>(era) * 400 + (m <= 2 ? 1 : 0);
  snprintf(out, outLen, "%04d-%02u-%02u %02u:%02u:%02u", y, static_cast<unsigned>(m), d,
           static_cast<unsigned>(rem / 3600), static_cast<unsigned>((rem / 60) % 60),
           static_cast<unsigned>(rem % 60));
}

void recomputeWindow() {
  if (g_windowLen == 0) {
    g_avgUs = 0;
    g_medianUs = 0;
    return;
  }
  int32_t sorted[kWindow];
  int64_t sum = 0;
  for (int i = 0; i < g_windowLen; ++i) {
    sorted[i] = g_window[i];
    sum += g_window[i];
  }
  for (int i = 1; i < g_windowLen; ++i) {
    const int32_t v = sorted[i];
    int j = i - 1;
    while (j >= 0 && sorted[j] > v) {
      sorted[j + 1] = sorted[j];
      --j;
    }
    sorted[j + 1] = v;
  }
  g_avgUs = static_cast<int32_t>(sum / g_windowLen);
  g_medianUs = sorted[g_windowLen / 2];
}

void processInterval(int64_t intervalUs) {
  g_lastIntervalUs = static_cast<int32_t>(intervalUs > 4000000000LL ? 4000000000LL : intervalUs);
  if (intervalUs < kGlitchMinUs || intervalUs > kGlitchMaxUs) {
    g_glitchCount++;
    g_streak = 0;  // glitch / noise: never counts towards a lock
    return;
  }
  g_validIntervals++;
  g_window[g_windowPos] = static_cast<int32_t>(intervalUs);
  g_windowPos = (g_windowPos + 1) % kWindow;
  if (g_windowLen < kWindow) g_windowLen++;
  recomputeWindow();
  const int64_t diff = intervalUs - 1000000LL;
  if (diff >= -kLockTolUs && diff <= kLockTolUs) {
    if (g_streak < 1000000u) g_streak++;
  } else {
    g_streak = 0;
  }
}

State computeState(uint32_t nowMs) {
  if (!g_haveEdge) return State::PPS_NOT_DETECTED;
  if ((nowMs - g_lastEdgeMs) > kSignalLostMs) return State::PPS_NOT_DETECTED;
  return (g_streak >= kLockNeed) ? State::PPS_LOCKED : State::PPS_UNLOCKED;
}

void logStateChange(State from, State to) {
  APPLOG("[GPS] PPS state %s -> %s (pulses=%lu streak=%lu idle=%s)\n", pps::stateName(from),
         pps::stateName(to), static_cast<unsigned long>(g_seenCount), static_cast<unsigned long>(g_streak),
         digitalRead(kPin) ? "HIGH" : "LOW");
}

void logStatsLine() {
  const int32_t devUs = (g_windowLen > 0) ? (g_medianUs - 1000000) : 0;  // 1 s interval => 1 us == 1 ppm
  APPLOG("[GPS] PPS pulses=%lu valid=%lu glitch=%lu lost=%lu last=%ldus avg=%ldus median=%ldus dev=%+ldus(%+ldppm) "
         "idle=%s state=%s phase=%+ldus sync=%lu\n",
         static_cast<unsigned long>(g_seenCount), static_cast<unsigned long>(g_validIntervals),
         static_cast<unsigned long>(g_glitchCount), static_cast<unsigned long>(g_lostCount),
         static_cast<long>(g_lastIntervalUs), static_cast<long>(g_avgUs), static_cast<long>(g_medianUs),
         static_cast<long>(devUs), static_cast<long>(devUs), digitalRead(kPin) ? "HIGH" : "LOW",
         pps::stateName(g_state), static_cast<long>(g_lastPhaseUs), static_cast<unsigned long>(g_syncCount));
}

void logIdleLine() {
  APPLOG("[GPS] PPS not detected: pulses=%lu idle=%s pin=GPIO%d mode=%s (no %s edge seen)\n",
         static_cast<unsigned long>(g_seenCount), digitalRead(kPin) ? "HIGH" : "LOW", kPin, modeName(),
         g_edgeRising ? "rising" : "falling");
}

void applyTimeSync(int64_t rmcEpoch, int64_t edgeUs, uint32_t nowMs) {
  const int64_t nowUs = esp_timer_get_time();
  const int64_t elapsed = nowUs - edgeUs;  // already spent since the edge
  const int64_t targetUs = (rmcEpoch + PPS_RMC_OFFSET_SEC) * 1000000LL + elapsed;
  struct timeval tv;
  tv.tv_sec = static_cast<time_t>(targetUs / 1000000LL);
  tv.tv_usec = static_cast<suseconds_t>(targetUs % 1000000LL);
  const int rc = settimeofday(&tv, nullptr);

  struct timeval nowTv;
  gettimeofday(&nowTv, nullptr);
  const int64_t sysUs = static_cast<int64_t>(nowTv.tv_sec) * 1000000LL + nowTv.tv_usec;

  // system clock drift against esp_timer since the previous sync
  if (g_timeSynced) {
    const int64_t espDelta = nowUs - g_lastSyncEspUs;
    const int64_t sysDelta = sysUs - g_lastSyncSysUs;
    if (espDelta > 1000000LL) {
      g_driftPpm = static_cast<int32_t>((sysDelta - espDelta) * 1000000LL / espDelta);
    }
  }
  g_lastSyncEspUs = nowUs;
  g_lastSyncSysUs = sysUs;
  g_lastRmcDelayUs = static_cast<int32_t>(g_rmcRxUs - edgeUs);
  g_lastSyncMs = nowMs;
  g_timeSynced = (rc == 0);
  g_syncCount++;
  formatUtc(rmcEpoch + PPS_RMC_OFFSET_SEC, g_lastSyncUtc, sizeof(g_lastSyncUtc));
  APPLOG("[GPS] PPS sync #%lu utc=%s rc=%d edge_comp=%lldus rmc_delay=%ldus drift=%+ldppm\n",
         static_cast<unsigned long>(g_syncCount), g_lastSyncUtc, rc, static_cast<long long>(elapsed),
         static_cast<long>(g_lastRmcDelayUs), static_cast<long>(g_driftPpm));
}

void measurePhase(int64_t edgeUs) {
  if (!g_timeSynced) return;
  struct timeval tv;
  gettimeofday(&tv, nullptr);
  const int64_t elapsed = esp_timer_get_time() - edgeUs;
  int64_t frac = static_cast<int64_t>(tv.tv_usec) - elapsed;
  while (frac < -500000LL) frac += 1000000LL;
  while (frac > 500000LL) frac -= 1000000LL;
  g_lastPhaseUs = static_cast<int32_t>(frac);
}

void trySync(uint32_t nowMs) {
  if (!g_syncPending) return;
  if (g_state != State::PPS_LOCKED) {
    g_syncPending = false;
    return;
  }
  if (!g_haveRmc || g_rmcRxUs <= g_syncEdgeUs) {
    if ((nowMs - g_syncPendingMs) > kRmcWaitMs) {
      g_syncPending = false;
      if (!g_loggedNoRmc) {
        g_loggedNoRmc = true;
        APPLOG("[GPS] PPS edge seen but no new RMC UTC within %lums -> time sync skipped (NMEA not running?)\n",
               static_cast<unsigned long>(kRmcWaitMs));
      }
    }
    return;
  }
  g_syncPending = false;
  if (g_syncBaseHave && (g_rmcEpoch - g_syncBaseEpoch) != 1) {
    APPLOG("[GPS] PPS sync skipped: RMC UTC step=%llds (expected 1)\n",
           static_cast<long long>(g_rmcEpoch - g_syncBaseEpoch));
    return;
  }
  if (!g_rmcActive) {
    APPLOG("[GPS] PPS sync skipped: RMC status is not 'A' (no valid UTC yet)\n");
    return;
  }
  if (g_timeSynced && (nowMs - g_lastSyncMs) < kResyncMs) return;
  applyTimeSync(g_rmcEpoch, g_syncEdgeUs, nowMs);
}

}  // namespace

#endif  // PPS_ENABLE

namespace pps {

void begin() {
#if PPS_ENABLE
  const uint8_t mode = (PPS_INPUT_MODE == PPS_INPUT_PULL_UP)  ? INPUT_PULLUP
                       : (PPS_INPUT_MODE == PPS_INPUT_FLOAT) ? INPUT
                                                             : INPUT_PULLDOWN;
  pinMode(kPin, mode);
  bool idleHigh = digitalRead(kPin) != 0;
#if PPS_EDGE == PPS_EDGE_AUTO
  // opt-in: settle the input, then vote on the idle level
  delay(20);
  int highVotes = 0;
  for (int i = 0; i < 8; ++i) {
    if (digitalRead(kPin) != 0) highVotes++;
    delay(2);
  }
  idleHigh = highVotes >= 4;
  g_edgeRising = !idleHigh;  // idle LOW -> rising edge, idle HIGH -> falling edge
#elif PPS_EDGE == PPS_EDGE_FALLING
  g_edgeRising = false;
#else
  g_edgeRising = true;  // verified default: push-pull, idle LOW, HIGH pulse
#endif
  attachInterrupt(digitalPinToInterrupt(kPin), ppsIsr, g_edgeRising ? RISING : FALLING);
  g_state = State::PPS_NOT_DETECTED;
  g_lastStatsLogMs = millis();
  g_lastIdleLogMs = millis() - (kIdleLogMs - kFirstIdleLogMs);
#if PPS_EDGE == PPS_EDGE_AUTO
  APPLOG("[GPS] PPS pin=GPIO%d mode=%s edge=AUTO(%s by idle=%s) idle=%s enable=1 rmc_offset=%ds\n", kPin,
         modeName(), g_edgeRising ? "rising" : "falling", idleHigh ? "HIGH" : "LOW", idleHigh ? "HIGH" : "LOW",
         static_cast<int>(PPS_RMC_OFFSET_SEC));
#else
  APPLOG("[GPS] PPS pin=GPIO%d mode=%s edge=%s idle=%s enable=1 rmc_offset=%ds\n", kPin, modeName(),
         g_edgeRising ? "RISING" : "FALLING", idleHigh ? "HIGH" : "LOW", static_cast<int>(PPS_RMC_OFFSET_SEC));
#endif
  APPLOG("[GPS] PPS note: GPIO14 is 3.3V only; a 5V CMOS PPS needs a divider/level shifter\n");
#else
  APPLOG("[GPS] PPS disabled at compile time (PPS_ENABLE=0)\n");
#endif
}

void poll(uint32_t nowMs) {
#if PPS_ENABLE
  int64_t edgeUs = 0;
  uint32_t count = 0;
  portENTER_CRITICAL(&g_mux);
  edgeUs = g_edgeUs;
  count = g_edgeCount;
  portEXIT_CRITICAL(&g_mux);

  if (count != g_seenCount) {
    const uint32_t delta = count - g_seenCount;
    if (g_haveEdge) {
      if (delta > 1) {
        // edges were missed while the loop was busy: count them, do not feed stats
        g_lostCount += (delta - 1);
        g_streak = 0;
        g_lastIntervalUs = static_cast<int32_t>((edgeUs - g_prevEdgeUs) / static_cast<int64_t>(delta));
      } else {
        processInterval(edgeUs - g_prevEdgeUs);
      }
    }
    g_prevEdgeUs = edgeUs;
    g_seenCount = count;
    g_haveEdge = true;
    g_lastEdgeMs = nowMs;

    measurePhase(edgeUs);

    g_syncPending = true;
    g_syncBaseHave = g_haveRmc;
    g_syncBaseEpoch = g_rmcEpoch;
    g_syncEdgeUs = edgeUs;
    g_syncPendingMs = nowMs;
  }

  if (g_haveEdge && (nowMs - g_lastEdgeMs) > kSignalLostMs && g_streak != 0) {
    g_streak = 0;  // signal went away: drop the lock
  }

  const State st = computeState(nowMs);
  if (st != g_state) {
    logStateChange(g_state, st);
    g_state = st;
  }

  trySync(nowMs);

  if (g_state == State::PPS_NOT_DETECTED) {
    if ((nowMs - g_lastIdleLogMs) >= kIdleLogMs) {
      g_lastIdleLogMs = nowMs;
      logIdleLine();
    }
  } else if ((nowMs - g_lastStatsLogMs) >= kStatsLogMs) {
    g_lastStatsLogMs = nowMs;
    logStatsLine();
  }
#else
  (void)nowMs;
#endif
}

void noteRmcUtc(int hour, int minute, int second, int day, int month, int year, bool active, int64_t rxUs) {
#if PPS_ENABLE
  if (hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 60) return;
  if (month < 1 || month > 12 || day < 1 || day > 31 || year < 2000 || year > 2099) return;
  g_rmcEpoch = utcToEpoch(year, month, day, hour, minute, second);
  g_rmcRxUs = rxUs;
  g_rmcActive = active;
  g_haveRmc = true;
  g_loggedNoRmc = false;
#else
  (void)hour;
  (void)minute;
  (void)second;
  (void)day;
  (void)month;
  (void)year;
  (void)active;
  (void)rxUs;
#endif
}

Status status() {
  Status s;
  s.enabled = (PPS_ENABLE != 0);
  s.pin = kPin;
  s.modeName = modeName();
#if PPS_ENABLE
  s.state = g_state;
  s.idleHigh = digitalRead(kPin) != 0;
  s.edgeRising = g_edgeRising;
  s.pulseCount = g_seenCount;
  s.validIntervals = g_validIntervals;
  s.glitchCount = g_glitchCount;
  s.lostCount = g_lostCount;
  s.lockStreak = g_streak;
  s.lastIntervalUs = g_lastIntervalUs;
  s.avgIntervalUs = g_avgUs;
  s.medianIntervalUs = g_medianUs;
  s.deviationUs = (g_windowLen > 0) ? (g_medianUs - 1000000) : 0;
  s.deviationPpm = s.deviationUs;  // 1 s interval: 1 us == 1 ppm
  s.lastEdgeAgeMs = g_haveEdge ? (millis() - g_lastEdgeMs) : 0;
  s.timeSynced = g_timeSynced;
  s.syncCount = g_syncCount;
  s.lastPhaseUs = g_lastPhaseUs;
  s.lastRmcDelayUs = g_lastRmcDelayUs;
  s.driftPpm = g_driftPpm;
  strlcpy(s.lastSyncUtc, g_lastSyncUtc, sizeof(s.lastSyncUtc));
#endif
  return s;
}

const char* stateName(State s) {
  switch (s) {
    case State::PPS_LOCKED: return "LOCKED";
    case State::PPS_UNLOCKED: return "UNLOCKED";
    case State::PPS_NOT_DETECTED: return "NOT_DETECTED";
    default: return "DISABLED";
  }
}

const char* stateNameCn(State s) {
  switch (s) {
    case State::PPS_LOCKED: return "已锁定";
    case State::PPS_UNLOCKED: return "未锁定";
    case State::PPS_NOT_DETECTED: return "未检测到";
    default: return "已关闭";
  }
}

bool locked() {
#if PPS_ENABLE
  return g_state == State::PPS_LOCKED;
#else
  return false;
#endif
}

}  // namespace pps
