#pragma once

#include <stddef.h>
#include <stdint.h>

namespace tf {

enum class Mode : uint8_t { NONE, SDMMC_4BIT, SDMMC_1BIT };

struct ScanResult {
  bool ok = false;
  bool partial = false;
  int zoomCount = 0;
  int minZoom = 0;
  int maxZoom = 0;
  uint32_t tileCount = 0;
  uint32_t xDirCount = 0;
  uint32_t elapsedMs = 0;
};

bool mount();
void unmount();
bool mounted();
Mode mode();
const char* modeName();

bool readTextFile(const char* posixPath, char* out, size_t capacity, size_t* outLen);
bool fileExists(const char* posixPath);
bool scanPack(ScanResult& out);

}  // namespace tf
