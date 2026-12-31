#pragma once

#include <stddef.h>
#include <stdint.h>

#include "waypoint_core.h"

/*
 * WaypointManager (V0.7) - device side waypoint store.
 *   - PSRAM array of up to kMaxWaypoints (>= 200 required), loaded once at boot
 *     from /sdcard/waypoints/waypoints.json (never re-read on refresh)
 *   - CRUD with unique auto-increment ids and automatic save after each change
 *   - corrupt file: renamed to waypoints.json.bad, empty list, never crashes;
 *     TF missing: memory-only with explicit status/error (restart loses it)
 *   - statistics/rendering read from this array only; no GPS callback access
 */

namespace wpman {

constexpr size_t kMaxWaypoints = 256;  // >= 200 required
constexpr const char* kWpDir = "/sdcard/waypoints";
constexpr const char* kWpFile = "/sdcard/waypoints/waypoints.json";

void begin();

size_t count();
const wp::Waypoint* at(size_t index);
const wp::Waypoint* findById(uint32_t id);
int indexOfId(uint32_t id);
bool tfReady();
const char* lastError();
bool isDirty();

// Returns the new waypoint id (0 on failure: full / bad coordinates).
uint32_t add(double lat, double lon, bool hasAlt, float altM, uint8_t category, const char* name = nullptr,
             const char* note = "");
bool rename(uint32_t id, const char* name);
bool setNote(uint32_t id, const char* note);
bool setCategory(uint32_t id, uint8_t category);
bool remove(uint32_t id);
bool save();

void select(uint32_t id);
uint32_t selectedId();
void clearSelection();

// NMEA UTC when available, else system time (>2020), else 0 (unknown)
uint32_t nowUtcOrZero();

}  // namespace wpman
