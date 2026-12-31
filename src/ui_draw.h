#pragma once

#include <Arduino.h>

#include <LovyanGFX.hpp>

#include "ui_font.h"
#include "waypoint_core.h"

/*
 * Shared drawing helpers and colour palette for the UI pages (V0.5).
 * Extracted from map_render.cpp without visual changes so the GPS dashboard
 * (gps_page.cpp) and the map pages use the same primitives.
 */
namespace uidraw {

constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return static_cast<uint16_t>(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

// Existing page palette
static constexpr uint16_t C_BG = rgb565(10, 16, 26);
static constexpr uint16_t C_TOP = rgb565(14, 22, 36);
static constexpr uint16_t C_NAV = rgb565(12, 19, 31);
static constexpr uint16_t C_NAV_ACTIVE = rgb565(24, 45, 66);
static constexpr uint16_t C_PANEL = rgb565(23, 34, 51);
static constexpr uint16_t C_PANEL_ALT = rgb565(18, 28, 43);
static constexpr uint16_t C_BORDER = rgb565(44, 62, 84);
static constexpr uint16_t C_TEXT = rgb565(238, 244, 250);
static constexpr uint16_t C_MUTED = rgb565(152, 172, 193);
static constexpr uint16_t C_DIM = rgb565(102, 122, 143);
static constexpr uint16_t C_ACCENT = rgb565(48, 198, 178);
static constexpr uint16_t C_BLUE = rgb565(72, 150, 235);
static constexpr uint16_t C_GREEN = rgb565(74, 214, 136);
static constexpr uint16_t C_RED = rgb565(245, 104, 104);
static constexpr uint16_t C_AMBER = rgb565(245, 184, 72);
static constexpr uint16_t C_MAP_BG = rgb565(18, 25, 36);
static constexpr uint16_t C_TILE_A = rgb565(31, 42, 58);
static constexpr uint16_t C_TILE_B = rgb565(25, 35, 49);
static constexpr uint16_t C_TILE_BORDER = rgb565(48, 64, 84);

// GPS dashboard palette: dark but not pitch black, card surfaces slightly lifted
static constexpr uint16_t D_BG = rgb565(17, 25, 37);
static constexpr uint16_t D_CARD = rgb565(30, 43, 61);
static constexpr uint16_t D_CARD_ALT = rgb565(24, 36, 52);
static constexpr uint16_t D_BORDER = rgb565(56, 78, 104);
static constexpr uint16_t D_TEXT = rgb565(240, 246, 252);
static constexpr uint16_t D_MUTED = rgb565(158, 178, 198);
static constexpr uint16_t D_DIM = rgb565(112, 132, 152);

// GPX track overlay colours (current track = orange, history = violet, GPS marker stays blue/white on top)
static constexpr uint16_t C_TRACK_CUR = rgb565(255, 152, 40);
static constexpr uint16_t C_TRACK_CUR_HALO = rgb565(70, 36, 8);
static constexpr uint16_t C_TRACK_HIST = rgb565(196, 128, 255);
static constexpr uint16_t C_TRACK_HIST_HALO = rgb565(46, 26, 70);

// V0.7 waypoint category colours + navigation line
static constexpr uint16_t C_WP_HOME = rgb565(74, 214, 136);
static constexpr uint16_t C_WP_PARKING = rgb565(72, 150, 235);
static constexpr uint16_t C_WP_AIRPORT = rgb565(245, 184, 72);
static constexpr uint16_t C_WP_FAVORITE = rgb565(245, 104, 104);
static constexpr uint16_t C_WP_OTHER = rgb565(176, 190, 206);
static constexpr uint16_t C_NAV_LINE = rgb565(64, 224, 255);
static constexpr uint16_t C_NAV_LINE_HALO = rgb565(8, 36, 52);

inline uint16_t wpCategoryColor(uint8_t cat) {
  switch (cat) {
    case wp::CAT_HOME: return C_WP_HOME;
    case wp::CAT_PARKING: return C_WP_PARKING;
    case wp::CAT_AIRPORT: return C_WP_AIRPORT;
    case wp::CAT_FAVORITE: return C_WP_FAVORITE;
    default: return C_WP_OTHER;
  }
}

// Map waypoint pin (radius 10): category colour + distinct shape/icon.
// selected -> white outer ring, navTarget -> cyan ring.
inline void drawWaypointPin(LGFX_Sprite& g, int cx, int cy, uint8_t cat, bool selected, bool navTarget) {
  const uint16_t col = wpCategoryColor(cat);
  if (navTarget) g.drawCircle(cx, cy, 15, C_NAV_LINE);
  if (selected) g.drawCircle(cx, cy, 13, C_TEXT);
  g.fillCircle(cx, cy, 10, C_TOP);
  g.fillCircle(cx, cy, 9, col);
  g.drawCircle(cx, cy, 9, C_TEXT);
  switch (cat) {
    case wp::CAT_HOME:  // house: roof + body
      g.fillTriangle(cx - 5, cy, cx, cy - 6, cx + 5, cy, C_TEXT);
      g.fillRect(cx - 3, cy, 7, 5, C_TEXT);
      break;
    case wp::CAT_PARKING:  // letter P
      uifont::drawCenter(g, cx, cy + 1, "P", C_TOP, col, uifont::SMALL);
      break;
    case wp::CAT_AIRPORT:  // plus / cross
      g.fillRect(cx - 1, cy - 5, 2, 10, C_TEXT);
      g.fillRect(cx - 5, cy - 1, 10, 2, C_TEXT);
      break;
    case wp::CAT_FAVORITE:  // diamond
      g.fillTriangle(cx, cy - 5, cx - 4, cy, cx + 4, cy, C_TEXT);
      g.fillTriangle(cx, cy + 5, cx - 4, cy, cx + 4, cy, C_TEXT);
      break;
    default:  // dot
      g.fillCircle(cx, cy, 3, C_TEXT);
      break;
  }
}

inline void textTop(LGFX_Sprite& g, int x, int y, const char* s, uint16_t fg, uint16_t bg, uint8_t size = uifont::BODY) {
  uifont::draw(g, x, y, s ? s : "", fg, bg, size);
}

inline void textCenter(LGFX_Sprite& g, int cx, int cy, const char* s, uint16_t fg, uint16_t bg,
                       uint8_t size = uifont::BODY) {
  uifont::drawCenter(g, cx, cy, s ? s : "", fg, bg, size);
}

inline void textClipped(LGFX_Sprite& g, int x, int y, int maxW, const char* s, uint16_t fg, uint16_t bg,
                        uint8_t size = uifont::BODY) {
  uifont::drawClipped(g, x, y, maxW, s ? s : "", fg, bg, size);
}

inline void textRight(LGFX_Sprite& g, int rightX, int y, const char* s, uint16_t fg, uint16_t bg,
                      uint8_t size = uifont::SMALL) {
  if (!s) return;
  const int w = uifont::width(s, size);
  uifont::draw(g, rightX - w, y, s, fg, bg, size);
}

// 左侧对齐、垂直居中于 cy
inline void textLeftVCenter(LGFX_Sprite& g, int x, int cy, const char* s, uint16_t fg, uint16_t bg,
                            uint8_t size = uifont::BODY) {
  if (!s) return;
  const int top = cy - (static_cast<int>(size) * 69 + 50) / 100;
  uifont::draw(g, x, top, s, fg, bg, size);
}

inline void drawPanel(LGFX_Sprite& g, int x, int y, int w, int h, uint16_t fill = C_PANEL,
                      uint16_t border = C_BORDER) {
  g.fillRoundRect(x, y, w, h, 8, fill);
  g.drawRoundRect(x, y, w, h, 8, border);
}

inline void drawButton(LGFX_Sprite& g, int x, int y, int w, int h, const char* label, uint16_t fill,
                       uint16_t border, uint16_t fg, uint8_t size = uifont::BODY) {
  g.fillRoundRect(x, y, w, h, 7, fill);
  g.drawRoundRect(x, y, w, h, 7, border);
  textCenter(g, x + w / 2, y + h / 2, label, fg, fill, size);
}

}  // namespace uidraw
