#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

/*
 * Waypoint core (V0.7) - pure C++ (stdio only, no Arduino) so the JSON
 * storage and naming helpers can be unit-tested on a PC.
 *
 * File format /sdcard/waypoints/waypoints.json:
 * {
 *   "version": 1,
 *   "waypoints": [
 *     {"id": 1, "name": "WPT-001", "note": "", "latitude": 38.2722970,
 *      "longitude": 114.6948560, "has_altitude": true, "altitude": 75.2,
 *      "category": "HOME", "created_at": 1798609803}
 *   ]
 * }
 * altitude is written ONLY when has_altitude is true (missing altitude is
 * never stored as 0). created_at is UTC epoch seconds (0 = unknown).
 * Categories: HOME / PARKING / AIRPORT / FAVORITE / OTHER.
 */

namespace wp {

enum Category : uint8_t {
  CAT_HOME = 0,
  CAT_PARKING = 1,
  CAT_AIRPORT = 2,
  CAT_FAVORITE = 3,
  CAT_OTHER = 4,
  CAT_COUNT = 5,
};

struct Waypoint {
  uint32_t id = 0;
  char name[24] = "";
  char note[48] = "";
  double lat = 0.0;
  double lon = 0.0;
  float altitudeM = 0.0f;
  bool hasAltitude = false;
  uint8_t category = CAT_OTHER;
  uint32_t createdAt = 0;  // UTC epoch seconds, 0 = unknown
};

const char* categoryKey(uint8_t cat);      // "HOME", ...
const char* categoryNameCn(uint8_t cat);   // "家", "停车", ...
uint8_t categoryFromKey(const char* key);  // CAT_COUNT when unknown

// Default name for a new waypoint: "WPT-001" (id).
void defaultName(uint32_t id, char* out, size_t n);

// ---- JSON / file storage ----
bool jsonSerialize(FILE* f, const Waypoint* arr, size_t n);
// Streaming parse. out may be nullptr to only validate/count. Fails on
// malformed JSON or out-of-range coordinates.
bool jsonParse(FILE* f, Waypoint* out, size_t cap, size_t* outN);

// Returns false when the file is missing or invalid (caller keeps old data).
bool loadFile(const char* path, Waypoint* out, size_t cap, size_t* outN);
// Validate syntax and count records without keeping them.
bool validateFile(const char* path, size_t* countOut);

// Atomic-ish save: write <path>.tmp -> validate (syntax + count) -> move old
// file to <path>.bak -> rename tmp to path -> remove .bak. On any failure the
// previous file is restored and false is returned (never destroys the old data).
bool saveFile(const char* path, const Waypoint* arr, size_t n);

}  // namespace wp
