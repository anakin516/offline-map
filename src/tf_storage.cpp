#include "tf_storage.h"

#include <Arduino.h>
#include <SD_MMC.h>
#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "app_log.h"
#include "board_pins.h"
#include "map_config.h"

namespace tf {
namespace {

Mode g_mode = Mode::NONE;
bool g_mounted = false;

bool tryMount(Mode mode, bool oneBit) {
  SD_MMC.end();
  if (oneBit) {
    if (!SD_MMC.setPins(PIN_SD_CLK, PIN_SD_CMD, PIN_SD_D0, -1, -1, -1)) return false;
  } else {
    if (!SD_MMC.setPins(PIN_SD_CLK, PIN_SD_CMD, PIN_SD_D0, PIN_SD_D1, PIN_SD_D2, PIN_SD_D3)) return false;
  }
  const bool ok = SD_MMC.begin(SD_MOUNT_POINT, oneBit, false, SD_MMC_FREQUENCY);
  if (ok) {
    g_mode = mode;
    g_mounted = true;
    APPLOG("[TF] mounted %s (clk=%d cmd=%d d0=%d 1bit=%d)\n",
           modeName(), PIN_SD_CLK, PIN_SD_CMD, PIN_SD_D0, oneBit ? 1 : 0);
  }
  return ok;
}

bool parseUnsignedName(const char* name, int& value) {
  if (!name || !name[0]) return false;
  char* end = nullptr;
  long v = strtol(name, &end, 10);
  if (end == name || *end != '\0' || v < 0 || v > 4096) return false;
  value = static_cast<int>(v);
  return true;
}

bool endsWithPng(const char* name) {
  if (!name) return false;
  const size_t n = strlen(name);
  if (n < 5) return false;
  const char* p = name + n - 4;
  return p[0] == '.' && (p[1] == 'p' || p[1] == 'P') &&
         (p[2] == 'n' || p[2] == 'N') && (p[3] == 'g' || p[3] == 'G');
}

}  // namespace

bool mount() {
  if (g_mounted) return true;
  g_mode = Mode::NONE;
  if (tryMount(Mode::SDMMC_4BIT, false)) return true;
  APPLOG("[TF] 4-bit mount failed, trying 1-bit fallback\n");
  if (tryMount(Mode::SDMMC_1BIT, true)) return true;
  g_mounted = false;
  g_mode = Mode::NONE;
  APPLOG("[TF] mount failed (both 4-bit and 1-bit)\n");
  return false;
}

void unmount() {
  SD_MMC.end();
  g_mounted = false;
  g_mode = Mode::NONE;
}

bool mounted() {
  return g_mounted;
}

Mode mode() {
  return g_mode;
}

const char* modeName() {
  switch (g_mode) {
    case Mode::SDMMC_4BIT: return "SDMMC-4bit";
    case Mode::SDMMC_1BIT: return "SDMMC-1bit";
    default: return "NONE";
  }
}

bool readTextFile(const char* posixPath, char* out, size_t capacity, size_t* outLen) {
  if (!out || capacity < 2 || !posixPath) return false;
  FILE* f = fopen(posixPath, "rb");
  if (!f) return false;
  if (fseek(f, 0, SEEK_END) != 0) {
    fclose(f);
    return false;
  }
  const long sz = ftell(f);
  if (sz < 0 || static_cast<size_t>(sz) >= capacity) {
    fclose(f);
    return false;
  }
  rewind(f);
  const size_t rd = fread(out, 1, static_cast<size_t>(sz), f);
  fclose(f);
  out[rd] = '\0';
  if (outLen) *outLen = rd;
  return rd == static_cast<size_t>(sz);
}

bool fileExists(const char* posixPath) {
  struct stat st;
  return posixPath && stat(posixPath, &st) == 0 && S_ISREG(st.st_mode);
}

bool scanPack(ScanResult& out) {
  out = ScanResult{};
  const uint32_t start = millis();
  char root[128];
  snprintf(root, sizeof(root), "%s/osm", mapcfg::kPackRootPosix);
  DIR* zd = opendir(root);
  if (!zd) {
    APPLOG("[TF] scan failed: cannot open %s (errno=%d)\n", root, errno);
    return false;
  }
  out.ok = true;
  out.minZoom = 99;
  out.maxZoom = -1;

  static constexpr uint32_t kScanBudgetMs = 2500;
  static constexpr uint32_t kMaxTilesCounted = 60000;
  bool stop = false;
  struct dirent* ze = nullptr;
  while (!stop && (ze = readdir(zd)) != nullptr) {
    int z = 0;
    if (!parseUnsignedName(ze->d_name, z) || z < 1 || z > 22) continue;
    char zpath[180];
    snprintf(zpath, sizeof(zpath), "%s/%d", root, z);
    struct stat zst;
    if (stat(zpath, &zst) != 0 || !S_ISDIR(zst.st_mode)) continue;
    DIR* xd = opendir(zpath);
    if (!xd) continue;
    bool zHasTile = false;
    struct dirent* xe = nullptr;
    while ((xe = readdir(xd)) != nullptr) {
      int x = 0;
      if (!parseUnsignedName(xe->d_name, x)) continue;
      char xpath[220];
      snprintf(xpath, sizeof(xpath), "%s/%d", zpath, x);
      struct stat xst;
      if (stat(xpath, &xst) != 0 || !S_ISDIR(xst.st_mode)) continue;
      out.xDirCount++;
      DIR* yd = opendir(xpath);
      if (!yd) continue;
      struct dirent* ye = nullptr;
      while ((ye = readdir(yd)) != nullptr) {
        if (!endsWithPng(ye->d_name)) continue;
        out.tileCount++;
        zHasTile = true;
        if (out.tileCount >= kMaxTilesCounted) {
          out.partial = true;
          stop = true;
          break;
        }
      }
      closedir(yd);
      if (stop) break;
      if ((millis() - start) > kScanBudgetMs) {
        out.partial = true;
        stop = true;
        break;
      }
    }
    closedir(xd);
    if (zHasTile) {
      out.zoomCount++;
      if (z < out.minZoom) out.minZoom = z;
      if (z > out.maxZoom) out.maxZoom = z;
    }
    if ((millis() - start) > kScanBudgetMs) {
      out.partial = true;
      stop = true;
    }
  }
  closedir(zd);
  if (out.minZoom > out.maxZoom) {
    out.minZoom = 0;
    out.maxZoom = 0;
  }
  out.elapsedMs = millis() - start;
  APPLOG("[TF] scan osm: zooms=%d tiles=%lu xdirs=%lu range=Z%d-Z%d partial=%d %lums\n",
         out.zoomCount, static_cast<unsigned long>(out.tileCount),
         static_cast<unsigned long>(out.xDirCount), out.minZoom, out.maxZoom,
         out.partial ? 1 : 0, static_cast<unsigned long>(out.elapsedMs));
  return true;
}

}  // namespace tf
