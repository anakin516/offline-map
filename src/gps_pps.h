#pragma once

#include <stdint.h>

/*
 * GPS PPS (1 pulse per second) input + NMEA UTC time sync.
 *
 * Hardware (verified on this board): module PIN5 PPS -> ESP32-S3 GPIO14.
 * GPIO14 is free on the LCDWIKI ES3C40P board profile (TFT SPI2, FT6336U
 * I2C, SDMMC 4-bit, battery ADC GPIO9, charge detect GPIO2, GPS UART RX
 * GPIO21). GPIO14 is ADC2_CH4 on ESP32-S3; it is used here as a plain
 * digital input with interrupt, never as an analog pin (ADC2 is unusable
 * while Wi-Fi is active).
 *
 * ELECTRICAL NOTE: ESP32-S3 GPIOs are 3.3V only. If the module outputs a
 * 5V CMOS PPS, a divider (e.g. 10k/10k -> 2.5V) or a level shifter is
 * mandatory BEFORE wiring GPIO14. Firmware cannot protect the pin.
 *
 * Compile-time switches (override with -D in platformio.ini build_flags):
 *   PPS_ENABLE         1 = build PPS input in (default), 0 = fully disabled
 *   PPS_INPUT_MODE     PPS_INPUT_PULL_DOWN (default) | PPS_INPUT_PULL_UP |
 *                      PPS_INPUT_FLOAT
 *   PPS_EDGE           PPS_EDGE_RISING (default) | PPS_EDGE_FALLING |
 *                      PPS_EDGE_AUTO (pick the edge from the idle level)
 *   PPS_RMC_OFFSET_SEC 0 (default) = the RMC sentence that follows a PPS
 *                      edge carries the UTC second that started at that
 *                      edge; 1 = it carries the previous second.
 *
 * DELIVERED / VERIFIED CONFIGURATION (field test 2026-12-30, window test):
 *   the module on this board is 3.3V powered, push-pull, idles LOW and emits
 *   a HIGH pulse -> INPUT_PULL_DOWN + RISING edge. Measured: interval
 *   999,993 us (-7 ppm), glitch 0, lost 0, LOCKED after 3 good intervals,
 *   UTC sync rc=0. The defaults below reproduce exactly this setup.
 *
 * OPTIONAL variants for other modules (not enabled in the delivered build):
 *   - open-drain PPS -> -DPPS_INPUT_MODE=PPS_INPUT_PULL_UP (internal
 *     ~45 kOhm pull-up; an external 10 kOhm to 3.3V is steadier).
 *   - active-low PPS (idles HIGH, pulses LOW) -> -DPPS_EDGE=PPS_EDGE_FALLING
 *     together with PULL_UP.
 *   - unknown module -> -DPPS_EDGE=PPS_EDGE_AUTO: begin() settles the input,
 *     votes on the idle level and picks RISING for idle LOW / FALLING for
 *     idle HIGH. NOTE: this variant has not been verified with real pulses
 *     on hardware yet (only the no-pulse behaviour was checked), so it is
 *     opt-in and not the delivered default.
 *   - Whatever the mode/edge, a lock still needs 3 consecutive intervals
 *     inside 1 s +-50 ms (and inside the 200 ms .. 2 s glitch window), so an
 *     unconnected pin stays NOT_DETECTED and the system clock is untouched.
 *
 * The module never blocks or alters NMEA positioning: when no pulse is
 * seen, nothing is written to the system clock and the state stays
 * NOT_DETECTED.
 */

#define PPS_INPUT_PULL_DOWN 0
#define PPS_INPUT_PULL_UP 1
#define PPS_INPUT_FLOAT 2

#define PPS_EDGE_RISING 0
#define PPS_EDGE_FALLING 1
#define PPS_EDGE_AUTO 2

#ifndef PPS_ENABLE
#define PPS_ENABLE 1
#endif

#ifndef PPS_INPUT_MODE
#define PPS_INPUT_MODE PPS_INPUT_PULL_DOWN
#endif

#ifndef PPS_EDGE
#define PPS_EDGE PPS_EDGE_RISING
#endif

#ifndef PPS_RMC_OFFSET_SEC
#define PPS_RMC_OFFSET_SEC 0
#endif

namespace pps {

enum class State : uint8_t {
  PPS_OFF = 0,          // compiled out (PPS_ENABLE=0)
  PPS_NOT_DETECTED = 1, // no pulse seen / signal lost
  PPS_UNLOCKED = 2,     // pulses seen but not yet a stable 1 Hz
  PPS_LOCKED = 3,       // >= 3 consecutive ~1 s intervals
};

struct Status {
  bool enabled = false;
  int pin = -1;
  const char* modeName = "";
  bool idleHigh = false;        // idle level read back from the pin
  bool edgeRising = true;       // edge chosen at begin() from the idle level
  State state = State::PPS_OFF;

  uint32_t pulseCount = 0;      // rising edges seen by the ISR
  uint32_t validIntervals = 0;  // intervals inside the 200 ms .. 2 s window
  uint32_t glitchCount = 0;     // intervals outside that window
  uint32_t lostCount = 0;       // edges missed between two polls
  uint32_t lockStreak = 0;      // consecutive ~1 s intervals
  int32_t lastIntervalUs = 0;
  int32_t avgIntervalUs = 0;
  int32_t medianIntervalUs = 0;
  int32_t deviationUs = 0;      // median - 1 s
  int32_t deviationPpm = 0;
  uint32_t lastEdgeAgeMs = 0;

  bool timeSynced = false;
  uint32_t syncCount = 0;
  int32_t lastPhaseUs = 0;      // system clock phase vs PPS edge
  int32_t lastRmcDelayUs = 0;   // PPS edge -> matching RMC arrival
  int32_t driftPpm = 0;         // system clock drift vs esp_timer
  char lastSyncUtc[24] = "";
};

void begin();
void poll(uint32_t nowMs);
Status status();
const char* stateName(State s);
const char* stateNameCn(State s);
bool locked();

// Called by the NMEA parser for every RMC sentence that carries a parsable
// UTC time + date. rxUs is esp_timer_get_time() at the moment the sentence
// was completed. Does nothing when PPS is compiled out.
void noteRmcUtc(int hour, int minute, int second, int day, int month, int year, bool active, int64_t rxUs);

}  // namespace pps
