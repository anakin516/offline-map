#include "tile_cache.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app_log.h"
#include "map_config.h"
#include "tf_storage.h"

uint64_t TileCache::makeKey(int z, int x, int y) {
  return (static_cast<uint64_t>(static_cast<uint32_t>(z)) << 32) |
         (static_cast<uint64_t>(static_cast<uint32_t>(x) & 0xFFFFu) << 16) |
         static_cast<uint64_t>(static_cast<uint32_t>(y) & 0xFFFFu);
}

bool TileCache::begin(const MapPack* pack) {
  pack_ = pack;
  stats_ = CacheStats{};
  tick_ = 0;
  logCount_ = 0;
  clear();

  if (!slots_) {
    slots_ = new Slot[mapcfg::kCacheSlots];
    if (!slots_) {
      APPLOG("[CACHE] slot metadata allocation failed\n");
      return false;
    }
  }
  for (int i = 0; i < mapcfg::kCacheSlots; ++i) {
    slots_[i].state = TileState::EMPTY;
    slots_[i].key = 0;
    slots_[i].lastUsed = 0;
    slots_[i].z = slots_[i].x = slots_[i].y = -1;
    slots_[i].sprite.setColorDepth(16);
    slots_[i].sprite.setPsram(true);
    void* buf = slots_[i].sprite.createSprite(mapcfg::kTileSize, mapcfg::kTileSize);
    if (!buf) {
      APPLOG("[CACHE] PSRAM sprite create failed at slot %d\n", i);
      return false;
    }
  }

  scratchSize_ = mapcfg::kPngScratchBytes;
  scratch_ = static_cast<uint8_t*>(heap_caps_malloc(scratchSize_, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!scratch_) {
    APPLOG("[CACHE] PSRAM scratch alloc failed, trying internal heap\n");
    scratch_ = static_cast<uint8_t*>(heap_caps_malloc(scratchSize_, MALLOC_CAP_8BIT));
  }
  if (!scratch_) {
    APPLOG("[CACHE] scratch allocation failed (%u bytes)\n", static_cast<unsigned>(scratchSize_));
    return false;
  }
  APPLOG("[CACHE] ready slots=%d tile=%dB slot=%uB total=%uB scratch=%uB psram=%d\n",
         mapcfg::kCacheSlots, mapcfg::kTileSize, static_cast<unsigned>(mapcfg::kTileSize * mapcfg::kTileSize * 2),
         static_cast<unsigned>(psramBytes()), static_cast<unsigned>(scratchSize_), 1);
  return true;
}

void TileCache::clear() {
  if (slots_) {
    for (int i = 0; i < mapcfg::kCacheSlots; ++i) {
      slots_[i].state = TileState::EMPTY;
      slots_[i].key = 0;
      slots_[i].lastUsed = 0;
      slots_[i].z = slots_[i].x = slots_[i].y = -1;
    }
  }
  tick_ = 0;
  stats_ = CacheStats{};
}

uint32_t TileCache::usedSlots() const {
  if (!slots_) return 0;
  uint32_t n = 0;
  for (int i = 0; i < mapcfg::kCacheSlots; ++i) {
    if (slots_[i].state != TileState::EMPTY) ++n;
  }
  return n;
}

size_t TileCache::psramBytes() const {
  return static_cast<size_t>(mapcfg::kCacheSlots) * mapcfg::kTileSize * mapcfg::kTileSize * 2;
}

TileCache::Slot* TileCache::chooseSlot() {
  Slot* oldest = &slots_[0];
  for (int i = 0; i < mapcfg::kCacheSlots; ++i) {
    if (slots_[i].state == TileState::EMPTY) return &slots_[i];
    if (slots_[i].lastUsed < oldest->lastUsed) oldest = &slots_[i];
  }
  if (oldest->state != TileState::EMPTY) stats_.evictions++;
  return oldest;
}

void TileCache::logLimited(const char* kind, int z, int x, int y, const char* detail) {
  if (logCount_ >= 16) return;
  ++logCount_;
  APPLOG("[TILE] %s %d/%d/%d %s\n", kind, z, x, y, detail ? detail : "");
}

bool TileCache::validatePngHeader(const uint8_t* data, size_t len, int expectW, int expectH) {
  static const uint8_t kSig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
  if (!data || len < 33 || memcmp(data, kSig, 8) != 0) return false;
  if (data[8] != 0 || data[9] != 0 || data[10] != 0 || data[11] != 13) return false;
  if (memcmp(data + 12, "IHDR", 4) != 0) return false;
  const uint32_t w = (static_cast<uint32_t>(data[16]) << 24) |
                     (static_cast<uint32_t>(data[17]) << 16) |
                     (static_cast<uint32_t>(data[18]) << 8) | data[19];
  const uint32_t h = (static_cast<uint32_t>(data[20]) << 24) |
                     (static_cast<uint32_t>(data[21]) << 16) |
                     (static_cast<uint32_t>(data[22]) << 8) | data[23];
  if (w != static_cast<uint32_t>(expectW) || h != static_cast<uint32_t>(expectH)) return false;
  const uint8_t bitDepth = data[24];
  const uint8_t colorType = data[25];
  if (!(bitDepth == 1 || bitDepth == 2 || bitDepth == 4 || bitDepth == 8 || bitDepth == 16)) return false;
  if (!(colorType == 0 || colorType == 2 || colorType == 3 || colorType == 4 || colorType == 6)) return false;
  if (data[26] != 0 || data[27] != 0 || (data[28] != 0 && data[28] != 1)) return false;
  return true;
}

TileState TileCache::loadTile(Slot& slot, int z, int x, int y) {
  char path[128];
  if (!pack_ || !pack_->buildTilePath(path, sizeof(path), z, x, y)) return TileState::IO_ERROR;

  FILE* f = fopen(path, "rb");
  if (!f) {
    stats_.missingTiles++;
    logLimited("missing", z, x, y, path);
    return TileState::MISSING;
  }
  if (fseek(f, 0, SEEK_END) != 0) {
    fclose(f);
    stats_.ioErrors++;
    logLimited("seek-err", z, x, y, path);
    return TileState::IO_ERROR;
  }
  const long fileSize = ftell(f);
  if (fileSize < 33 || static_cast<size_t>(fileSize) > scratchSize_) {
    fclose(f);
    stats_.decodeFailures++;
    logLimited("bad-size", z, x, y, path);
    return TileState::DECODE_ERROR;
  }
  rewind(f);
  const size_t rd = fread(scratch_, 1, static_cast<size_t>(fileSize), f);
  fclose(f);
  if (rd != static_cast<size_t>(fileSize)) {
    stats_.ioErrors++;
    logLimited("short-read", z, x, y, path);
    return TileState::IO_ERROR;
  }
  if (!validatePngHeader(scratch_, rd, mapcfg::kTileSize, mapcfg::kTileSize)) {
    stats_.decodeFailures++;
    logLimited("bad-png", z, x, y, "IHDR invalid or non-256x256");
    return TileState::DECODE_ERROR;
  }

  slot.sprite.fillScreen(TFT_BLACK);
  const bool ok = slot.sprite.drawPng(scratch_, static_cast<uint32_t>(rd), 0, 0);
  if (!ok) {
    stats_.decodeFailures++;
    logLimited("decode-err", z, x, y, path);
    return TileState::DECODE_ERROR;
  }
  stats_.loads++;
  return TileState::READY;
}

TileResult TileCache::get(int z, int x, int y, bool allowLoad) {
  TileResult res;
  stats_.requests++;
  if (!pack_ || !pack_->loaded) {
    res.state = TileState::OUT_OF_PACK;
    return res;
  }
  if (!pack_->tileInPack(z, x, y)) {
    res.state = TileState::OUT_OF_PACK;
    return res;
  }
  if (!tf::mounted()) {
    res.state = TileState::IO_ERROR;
    return res;
  }
  if (!slots_ || !scratch_) {
    res.state = TileState::IO_ERROR;
    return res;
  }

  const uint64_t key = makeKey(z, x, y);
  for (int i = 0; i < mapcfg::kCacheSlots; ++i) {
    Slot& s = slots_[i];
    if (s.state == TileState::EMPTY || s.key != key) continue;
    s.lastUsed = ++tick_;
    res.state = s.state;
    if (s.state == TileState::READY) {
      stats_.hits++;
      res.sprite = &s.sprite;
    } else {
      stats_.negativeHits++;
    }
    return res;
  }

  if (!allowLoad) {
    res.state = TileState::PENDING;
    return res;
  }

  stats_.misses++;
  Slot* slot = chooseSlot();
  slot->key = key;
  slot->z = z;
  slot->x = x;
  slot->y = y;
  slot->lastUsed = ++tick_;
  slot->state = TileState::EMPTY;
  res.performedLoad = true;
  slot->state = loadTile(*slot, z, x, y);
  res.state = slot->state;
  if (slot->state == TileState::READY) res.sprite = &slot->sprite;
  const uint32_t used = usedSlots();
  if (used > stats_.maxUsedSlots) stats_.maxUsedSlots = used;
  return res;
}
