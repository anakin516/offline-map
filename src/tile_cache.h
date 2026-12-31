#pragma once

#include <stddef.h>
#include <stdint.h>

#include <LovyanGFX.hpp>

#include "map_pack.h"

enum class TileState : uint8_t {
  EMPTY = 0,
  READY,
  PENDING,
  MISSING,
  DECODE_ERROR,
  IO_ERROR,
  OUT_OF_PACK,
};

struct TileResult {
  TileState state = TileState::EMPTY;
  LGFX_Sprite* sprite = nullptr;
  bool performedLoad = false;
};

struct CacheStats {
  uint32_t requests = 0;
  uint32_t hits = 0;
  uint32_t misses = 0;
  uint32_t loads = 0;
  uint32_t evictions = 0;
  uint32_t missingTiles = 0;
  uint32_t decodeFailures = 0;
  uint32_t ioErrors = 0;
  uint32_t negativeHits = 0;
  uint32_t maxUsedSlots = 0;
};

class TileCache {
public:
  bool begin(const MapPack* pack);
  void clear();
  TileResult get(int z, int x, int y, bool allowLoad);

  const CacheStats& stats() const { return stats_; }
  uint32_t usedSlots() const;
  size_t psramBytes() const;
  size_t scratchBytes() const { return scratchSize_; }
  bool ready() const { return slots_ != nullptr && scratch_ != nullptr; }

private:
  struct Slot {
    LGFX_Sprite sprite;
    TileState state = TileState::EMPTY;
    uint64_t key = 0;
    uint32_t lastUsed = 0;
    int z = -1;
    int x = -1;
    int y = -1;
  };

  static uint64_t makeKey(int z, int x, int y);
  Slot* chooseSlot();
  TileState loadTile(Slot& slot, int z, int x, int y);
  static bool validatePngHeader(const uint8_t* data, size_t len, int expectW, int expectH);
  void logLimited(const char* kind, int z, int x, int y, const char* detail);

  const MapPack* pack_ = nullptr;
  Slot* slots_ = nullptr;
  uint8_t* scratch_ = nullptr;
  size_t scratchSize_ = 0;
  uint32_t tick_ = 0;
  uint32_t logCount_ = 0;
  CacheStats stats_;
};
