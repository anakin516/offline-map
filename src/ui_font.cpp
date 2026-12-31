#include "ui_font.h"

#include <LovyanGFX.hpp>
#include <string.h>

#include "fonts/font14.h"
#include "fonts/font18.h"
#include "fonts/font24.h"

namespace {

uint32_t utf8Next(const char*& p) {
  const uint8_t* u = reinterpret_cast<const uint8_t*>(p);
  uint32_t cp = 0;
  int extra = 0;
  if (u[0] < 0x80) {
    cp = u[0];
    extra = 0;
  } else if ((u[0] & 0xE0) == 0xC0) {
    cp = u[0] & 0x1F;
    extra = 1;
  } else if ((u[0] & 0xF0) == 0xE0) {
    cp = u[0] & 0x0F;
    extra = 2;
  } else if ((u[0] & 0xF8) == 0xF0) {
    cp = u[0] & 0x07;
    extra = 3;
  } else {
    ++p;
    return 0xFFFD;
  }
  for (int i = 1; i <= extra; ++i) {
    if ((u[i] & 0xC0) != 0x80) {
      ++p;
      return 0xFFFD;
    }
    cp = (cp << 6) | (u[i] & 0x3F);
  }
  p += extra + 1;
  return cp;
}

const ui_glyph_t* findGlyph(uint16_t cp, uint8_t size, const ui_glyph_t** tblOut, const uint8_t** bitsOut) {
  const ui_glyph_t* tbl = nullptr;
  const uint8_t* bits = nullptr;
  uint16_t cnt = 0;
  switch (size) {
    case uifont::SMALL:
      tbl = ui_font14_glyphs;
      bits = ui_font14_bits;
      cnt = ui_font14_glyph_count;
      break;
    case uifont::BODY:
      tbl = ui_font18_glyphs;
      bits = ui_font18_bits;
      cnt = ui_font18_glyph_count;
      break;
    case uifont::TITLE:
      tbl = ui_font24_glyphs;
      bits = ui_font24_bits;
      cnt = ui_font24_glyph_count;
      break;
    default:
      return nullptr;
  }
  if (tblOut) *tblOut = tbl;
  if (bitsOut) *bitsOut = bits;
  int lo = 0;
  int hi = static_cast<int>(cnt) - 1;
  while (lo <= hi) {
    const int mid = (lo + hi) / 2;
    if (tbl[mid].cp == cp) return &tbl[mid];
    if (tbl[mid].cp < cp)
      lo = mid + 1;
    else
      hi = mid - 1;
  }
  return nullptr;
}

inline uint16_t swap16(uint16_t v) {
  return static_cast<uint16_t>((v >> 8) | (v << 8));
}

inline uint16_t blend565(uint16_t fg, uint16_t bg, uint8_t a) {
  if (a == 0) return bg;
  if (a >= 255) return fg;
  const uint32_t fr = (fg >> 11) & 0x1F, fg6 = (fg >> 5) & 0x3F, fb = fg & 0x1F;
  const uint32_t br = (bg >> 11) & 0x1F, bg6 = (bg >> 5) & 0x3F, bb = bg & 0x1F;
  const uint32_t ia = 255 - a;
  const uint32_t r = (fr * a + br * ia + 127) / 255;
  const uint32_t g = (fg6 * a + bg6 * ia + 127) / 255;
  const uint32_t b = (fb * a + bb * ia + 127) / 255;
  return static_cast<uint16_t>((r << 11) | (g << 5) | b);
}

}  // namespace

namespace uifont {

int height(uint8_t size) { return size; }

int width(const char* utf8, uint8_t size) {
  if (!utf8) return 0;
  int w = 0;
  const char* p = utf8;
  while (*p) {
    const uint32_t cp = utf8Next(p);
    const ui_glyph_t* g = findGlyph(static_cast<uint16_t>(cp), size, nullptr, nullptr);
    if (g) {
      w += g->adv;
    } else if (cp == 0x20) {
      w += size / 4;
    } else {
      w += size;
    }
  }
  return w;
}

void draw(LGFX_Sprite& gfx, int x, int y, const char* utf8, uint16_t fg, uint16_t bg, uint8_t size) {
  if (!utf8 || !*utf8) return;
  uint16_t* fb = reinterpret_cast<uint16_t*>(gfx.getBuffer());
  if (!fb) return;
  const int sw = static_cast<int>(gfx.width());
  const int sh = static_cast<int>(gfx.height());
  const uint16_t fgStored = swap16(fg);
  const uint16_t bgStored = swap16(bg);

  const char* p = utf8;
  int cx = x;
  while (*p) {
    const uint32_t cp = utf8Next(p);
    const ui_glyph_t* g = findGlyph(static_cast<uint16_t>(cp), size, nullptr, nullptr);
    if (!g) {
      // 字库未收录：画空心方框提示，仍保证前进
      const int box = size - 4;
      const int bx = cx + 2;
      const int by = y + size / 4;
      for (int i = 0; i < box; ++i) {
        for (int t = 0; t < 2; ++t) {
          const int px1 = bx + i, py1 = by + t;
          const int px2 = bx + i, py2 = by + box - 1 - t;
          const int px3 = bx + t, py3 = by + i;
          const int px4 = bx + box - 1 - t, py4 = by + i;
          if (px1 >= 0 && px1 < sw && py1 >= 0 && py1 < sh) fb[py1 * sw + px1] = fgStored;
          if (px2 >= 0 && px2 < sw && py2 >= 0 && py2 < sh) fb[py2 * sw + px2] = fgStored;
          if (px3 >= 0 && px3 < sw && py3 >= 0 && py3 < sh) fb[py3 * sw + px3] = fgStored;
          if (px4 >= 0 && px4 < sw && py4 >= 0 && py4 < sh) fb[py4 * sw + px4] = fgStored;
        }
      }
      cx += size;
      continue;
    }
    if (g->w && g->h) {
      const uint8_t* bits = nullptr;
      findGlyph(static_cast<uint16_t>(cp), size, nullptr, &bits);
      if (bits) {
        const uint8_t* src = bits + g->off;
        const int px0 = cx + g->xoff;
        const int py0 = y + g->yoff;
        const int gw = g->w;
        const int gh = g->h;
        for (int ry = 0; ry < gh; ++ry) {
          const int py = py0 + ry;
          if (py < 0 || py >= sh) continue;
          const uint8_t* row = src + ry * gw;
          uint16_t* dst = fb + py * sw;
          for (int rx = 0; rx < gw; ++rx) {
            const uint8_t a = row[rx];
            if (a == 0) continue;
            const int px = px0 + rx;
            if (px < 0 || px >= sw) continue;
            const uint16_t outNative = (a >= 255) ? fg : blend565(fg, bg, a);
            dst[px] = swap16(outNative);
          }
        }
      }
    }
    cx += g->adv;
  }
}

void drawCenter(LGFX_Sprite& gfx, int cx, int cy, const char* utf8, uint16_t fg, uint16_t bg, uint8_t size) {
  if (!utf8) return;
  const int w = width(utf8, size);
  // 微软雅黑粗体字形墨迹中心约在行顶下方 0.69*size 处
  const int top = cy - (static_cast<int>(size) * 69 + 50) / 100;
  draw(gfx, cx - w / 2, top, utf8, fg, bg, size);
}

void clipUtf8(char* buf, size_t bufSize, int maxW, uint8_t size) {
  if (!buf || !buf[0] || bufSize < 4) return;
  if (width(buf, size) <= maxW) return;
  const char* kEll = "…";
  const int ellW = width(kEll, size);
  size_t len = strlen(buf);
  while (len > 0) {
    size_t cut = len - 1;
    while (cut > 0 && (static_cast<unsigned char>(buf[cut]) & 0xC0) == 0x80) --cut;
    len = cut;
    buf[len] = '\0';
    if (len == 0) break;
    if (width(buf, size) + ellW <= maxW) break;
  }
  if (len > 0 && len + strlen(kEll) + 1 <= bufSize) {
    strcat(buf, kEll);
  }
}

void drawClipped(LGFX_Sprite& gfx, int x, int y, int maxW, const char* utf8, uint16_t fg, uint16_t bg,
                 uint8_t size) {
  if (!utf8) return;
  char tmp[256];
  strlcpy(tmp, utf8, sizeof(tmp));
  clipUtf8(tmp, sizeof(tmp), maxW, size);
  draw(gfx, x, y, tmp, fg, bg, size);
}

}  // namespace uifont
