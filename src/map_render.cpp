#include "map_app.h"

#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "battery.h"
#include "gps_input.h"
#include "gps_pps.h"
#include "location_manager.h"
#include "ui_draw.h"
#include "ui_font.h"

namespace {

using namespace mapcfg;
using namespace uidraw;
using mapmath::ViewTransform;
using uifont::BODY;
using uifont::SMALL;
using uifont::TITLE;

void drawBatteryIcon(LGFX_Sprite& g, int x, int y, int w, int h, int pct, uint16_t col, bool charging) {
  g.drawRoundRect(x, y, w, h, 3, col);
  g.fillRect(x + w, y + h / 2 - 2, 2, 4, col);  // 电池正极凸起
  if (pct >= 0) {
    int fillW = (w - 4) * (pct > 100 ? 100 : pct) / 100;
    if (pct > 0 && fillW < 1) fillW = 1;
    if (fillW > 0) g.fillRect(x + 2, y + 2, fillW, h - 4, col);
  }
  if (charging) {
    // 小闪电：用两段斜线近似
    const int cx = x + w / 2;
    g.drawLine(cx + 2, y + 2, cx - 2, y + h / 2, C_TOP);
    g.drawLine(cx - 2, y + h / 2, cx + 1, y + h / 2, C_TOP);
    g.drawLine(cx + 1, y + h / 2, cx - 2, y + h - 2, C_TOP);
  }
}

// 逐字符/词换行：中文按字、ASCII 按词，保持 UTF-8 完整
int drawWrapped(LGFX_Sprite& g, int x, int y, int maxW, int lineH, const char* text,
                uint16_t fg, uint16_t bg, int maxLines, uint8_t size = SMALL) {
  if (!text) return 0;
  char line[192] = "";
  size_t lineLen = 0;
  int lines = 0;
  const char* p = text;
  while (*p && lines < maxLines) {
    while (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t') ++p;
    if (!*p) break;
    const char* start = p;
    if (static_cast<unsigned char>(*p) < 0x80) {
      while (*p && *p != ' ' && *p != '\n' && *p != '\r' && *p != '\t') ++p;
    } else {
      ++p;
      while ((static_cast<unsigned char>(*p) & 0xC0) == 0x80) ++p;
    }
    size_t tl = static_cast<size_t>(p - start);
    char tok[64];
    if (tl >= sizeof(tok)) tl = sizeof(tok) - 1;
    memcpy(tok, start, tl);
    tok[tl] = '\0';

    char cand[192];
    if (lineLen > 0) {
      const bool needSpace = (static_cast<unsigned char>(tok[0]) < 0x80) &&
                             (static_cast<unsigned char>(line[lineLen - 1]) < 0x80);
      if (needSpace) {
        snprintf(cand, sizeof(cand), "%s %s", line, tok);
      } else {
        snprintf(cand, sizeof(cand), "%s%s", line, tok);
      }
    } else {
      strlcpy(cand, tok, sizeof(cand));
    }
    if (lineLen > 0 && uifont::width(cand, size) > maxW) {
      textClipped(g, x, y, maxW, line, fg, bg, size);
      lines++;
      y += lineH;
      line[0] = '\0';
      lineLen = 0;
      if (lines >= maxLines) break;
      strlcpy(line, tok, sizeof(line));
      lineLen = strlen(line);
      continue;
    }
    strlcpy(line, cand, sizeof(line));
    lineLen = strlen(line);
  }
  if (lineLen > 0 && lines < maxLines) {
    textClipped(g, x, y, maxW, line, fg, bg, size);
    lines++;
  }
  return lines;
}

void drawPlaceholderTile(LGFX_Sprite& g, TileState state, int sx, int sy, int z, int x, int y) {
  const bool alt = ((x + y) & 1) != 0;
  const uint16_t bg = alt ? C_TILE_B : C_TILE_A;
  g.fillRect(sx, sy, 256, 256, bg);
  g.drawRect(sx, sy, 256, 256, C_TILE_BORDER);

  if (state == TileState::PENDING) return;

  uint16_t fg = C_DIM;
  const char* label = "…";
  switch (state) {
    case TileState::MISSING: fg = C_AMBER; label = "缺片"; break;
    case TileState::DECODE_ERROR: fg = C_RED; label = "解码失败"; break;
    case TileState::IO_ERROR: fg = C_RED; label = "读卡失败"; break;
    case TileState::OUT_OF_PACK: fg = C_DIM; label = "范围外"; break;
    default: break;
  }
  if (state != TileState::OUT_OF_PACK) {
    g.drawLine(sx + 10, sy + 10, sx + 246, sy + 246, C_TILE_BORDER);
    g.drawLine(sx + 246, sy + 10, sx + 10, sy + 246, C_TILE_BORDER);
  }
  char id[32];
  snprintf(id, sizeof(id), "%d/%d/%d", z, x, y);
  textCenter(g, sx + 128, sy + 114, label, fg, bg, BODY);
  textCenter(g, sx + 128, sy + 136, id, C_DIM, bg, SMALL);
}

bool bleRecentBytes(const GpsStatus& gs, uint32_t now) {
  return gs.lastByteMs != 0 && static_cast<uint32_t>(now - gs.lastByteMs) <= 5000UL;
}

// ---- V0.6 track overlay helpers (screen-space clipping + decimated polyline) ----
bool clipSegment(double& x0, double& y0, double& x1, double& y1, double xmin, double ymin, double xmax,
                 double ymax) {
  // Liang-Barsky
  double t0 = 0.0, t1 = 1.0;
  const double dx = x1 - x0;
  const double dy = y1 - y0;
  const double p[4] = {-dx, dx, -dy, dy};
  const double q[4] = {x0 - xmin, xmax - x0, y0 - ymin, ymax - y0};
  for (int i = 0; i < 4; ++i) {
    if (p[i] == 0.0) {
      if (q[i] < 0.0) return false;
    } else {
      const double r = q[i] / p[i];
      if (p[i] < 0.0) {
        if (r > t1) return false;
        if (r > t0) t0 = r;
      } else {
        if (r < t0) return false;
        if (r < t1) t1 = r;
      }
    }
  }
  const double nx0 = x0 + t0 * dx;
  const double ny0 = y0 + t0 * dy;
  const double nx1 = x0 + t1 * dx;
  const double ny1 = y0 + t1 * dy;
  x0 = nx0;
  y0 = ny0;
  x1 = nx1;
  y1 = ny1;
  return true;
}

// WGS84 -> world pixel (mapmath projection, cached world-Y per zoom) ->
// screen (current center/zoom). The caller passes the full point list while
// the track is under the drawing safety valve; only when it exceeds the valve
// does TrackManager hand over an RDP-simplified index list (shape preserving,
// display only). Segments never cross <trkseg> boundaries and are clipped to
// the map viewport before drawing.
void drawTrackView(LGFX_Sprite& g, const trackmgr::DisplayView& v, const ViewTransform& vt, double ws,
                   uint16_t core, uint16_t halo) {
  if (!v.pts || !v.wy || v.count < 2 || !vt.valid) return;
  const double degToWx = ws / 360.0;
  const double xmin = 0.0;
  const double xmax = static_cast<double>(kScreenW - 1);
  const double ymin = static_cast<double>(kMapViewTop);
  const double ymax = static_cast<double>(kMapViewBottom - 1);
  const double cr = vt.cosR;
  const double sr = vt.sinR;
  const double ax = vt.anchorX;
  const double ay = vt.anchorY;
  double anchorSx = 0.0, anchorSy = 0.0;
  bool haveAnchor = false;
  for (size_t k = 0; k < v.count; ++k) {
    const size_t idx = v.kept ? static_cast<size_t>(v.kept[k]) : k;
    const track::TrackPoint& p = v.pts[idx];
    // V0.8: same ViewTransform as tiles / waypoints / marker: world -> screen
    // with the map rotation applied after the center translation.
    const double wx = (p.lon + 180.0) * degToWx;
    const double ddx = wx - vt.cwx;
    const double ddy = v.wy[idx] - vt.cwy;
    const double sx = ax + ddx * cr - ddy * sr;
    const double sy = ay + ddx * sr + ddy * cr;
    if (p.segStart || !haveAnchor) {
      anchorSx = sx;
      anchorSy = sy;
      haveAnchor = true;
      continue;
    }
    double ax = anchorSx, ay = anchorSy, bx = sx, by = sy;
    if (clipSegment(ax, ay, bx, by, xmin, ymin, xmax, ymax)) {
      const int ix0 = static_cast<int>(lround(ax));
      const int iy0 = static_cast<int>(lround(ay));
      const int ix1 = static_cast<int>(lround(bx));
      const int iy1 = static_cast<int>(lround(by));
      // thin dark halo so the track stays readable over bright map tiles
      g.drawLine(ix0 - 1, iy0, ix1 - 1, iy1, halo);
      g.drawLine(ix0 + 1, iy0, ix1 + 1, iy1, halo);
      g.drawLine(ix0, iy0 + 1, ix1, iy1 + 1, halo);
      g.drawLine(ix0, iy0 - 1, ix1, iy1 - 1, halo);
      g.drawLine(ix0, iy0, ix1, iy1, core);
    }
    anchorSx = sx;
    anchorSy = sy;
  }
}

void gpsBadgeInfo(char* out, size_t outLen, uint16_t& col) {
  // V0.5: badge reflects LocationManager (the single location source of truth).
  const locmgr::Status ls = locmgr::status();
  if (!ls.inputEnabled) {
    strlcpy(out, "定位 关闭", outLen);
    col = C_AMBER;  // 输入关闭：琥珀色提醒，点此进入 GPS 仪表盘
    return;
  }
  if (ls.fixState == locmgr::FixState::FIX) {
    strlcpy(out, locmgr::statusText(), outLen);
    col = (ls.source == locmgr::LocationSource::SIM) ? C_AMBER : C_GREEN;
    return;
  }
  if (ls.fixState == locmgr::FixState::STALE) {
    strlcpy(out, locmgr::statusText(), outLen);
    col = C_AMBER;
    return;
  }
  // NO FIX: surface transport activity when only the phone (BLE) channel is active
  const GpsStatus gs = gps::status();
  if (!gs.bleConnected && gs.source == GpsSource::BLE) {
    if (gs.bleState == BleState::SCANNING) {
      strlcpy(out, "蓝牙 扫描中", outLen);
      col = C_BLUE;
      return;
    }
    if (gs.bleState == BleState::CONNECTING) {
      strlcpy(out, "蓝牙 连接中", outLen);
      col = C_BLUE;
      return;
    }
    if (gs.bleState == BleState::FAILED) {
      strlcpy(out, "蓝牙 失败", outLen);
      col = C_RED;
      return;
    }
  }
  strlcpy(out, "NO FIX", outLen);
  col = C_MUTED;
}

}  // namespace

void MapApp::renderBootScreen() {
  canvas.fillScreen(C_BG);
  canvas.fillRect(0, 0, mapcfg::kScreenW, 6, C_ACCENT);
  textCenter(canvas, 240, 92, "Offline Map", C_TEXT, C_BG, TITLE);
  textCenter(canvas, 240, 132, "离线地图 V0.8.0", C_ACCENT, C_BG, TITLE);
  textCenter(canvas, 240, 178, "正在挂载 TF 卡并加载地图包…", C_MUTED, C_BG, BODY);
  textCenter(canvas, 240, 214, "256×256 XYZ PNG ｜ Web 墨卡托 ｜ PSRAM 缓存", C_DIM, C_BG, SMALL);
  textCenter(canvas, 240, 292, "LCDWIKI ES3C40P ｜ ST7796S 480×320 ｜ FT6336U", C_DIM, C_BG, SMALL);
  canvas.pushSprite(&lcd, 0, 0);
  lcd.waitDMA();
}

void MapApp::renderMapPage() {
  canvas.fillScreen(C_MAP_BG);
  pendingTiles_ = false;
  renderMapTiles();
  renderTrackOverlay();    // V0.6: GPX tracks between tiles and the position marker
  renderNavLineOverlay();  // V0.7: current position -> nav target straight line (direction reference)
  renderWaypointOverlay(); // V0.7: waypoint pins (separate layer from tracks)
  renderGpsMarkerIfEnabled();
  renderAttributionStrip();
  renderZoomButtons();
  renderOrientControl();   // V0.8: North Up / Course Up toggle + heading status chip
  renderMapModals();       // V0.7: long-press menu / waypoint info card (modal, above map controls)
}

// V0.6: draw the recorded track (orange) and the selected history track (violet)
// over the map. Uses the same WGS84 -> world pixel -> screen projection as the
// tile layer; the GPS marker is drawn afterwards so it always stays on top.
// Under the drawing safety valve every point is drawn; above it TrackManager
// returns an RDP-simplified index list (display only - GPX and stats unchanged).
void MapApp::renderTrackOverlay() {
  if (!pack.loaded) return;
  const mapmath::ViewTransform vt = currentView();
  if (!vt.valid) return;
  const double ws = mapmath::worldSize(zoom_);
  const size_t maxPts = dragging_ ? kTrackDrawMaxDrag : kTrackDrawMaxIdle;
  const int sel = trackmgr::selectedHistory();
  if (sel >= 0 && trackmgr::historyVisible()) {
    trackmgr::DisplayView v;
    if (trackmgr::displayHistory(zoom_, maxPts, v)) {
      drawTrackView(canvas, v, vt, ws, C_TRACK_HIST, C_TRACK_HIST_HALO);
    }
  }
  const trackmgr::Status ts = trackmgr::status();
  if (ts.currentVisible) {
    trackmgr::DisplayView v;
    if (trackmgr::displayCurrent(zoom_, maxPts, v)) {
      drawTrackView(canvas, v, vt, ws, C_TRACK_CUR, C_TRACK_CUR_HALO);
    }
  }
}

void MapApp::renderMapTiles() {
  pendingTiles_ = false;
  if (!tf::mounted() || !pack.loaded) {
    textCenter(canvas, 240, 108, "地图包未加载", C_AMBER, C_MAP_BG, TITLE);
    char line[128];
    snprintf(line, sizeof(line), "TF 卡：%s", tf::mounted() ? "已挂载" : "未检测到");
    textCenter(canvas, 240, 142, line, tf::mounted() ? C_TEXT : C_RED, C_MAP_BG, SMALL);
    textCenter(canvas, 240, 162, pack.lastError[0] ? pack.lastError : "map.json 不可用", C_MUTED, C_MAP_BG, SMALL);
    textCenter(canvas, 240, 190, "预期路径：/maps/shijiazhuang/map.json", C_DIM, C_MAP_BG, SMALL);
    textCenter(canvas, 240, 210, "点顶栏 TF 状态，或 设置 → 重试读卡", C_DIM, C_MAP_BG, SMALL);
    return;
  }
  const mapmath::ViewTransform vt = currentView();
  if (!vt.valid) return;
  const int maxLoads = dragging_ ? mapcfg::kMaxLoadsDragging : mapcfg::kMaxLoadsIdle;
  int loads = 0;
  bool pending = false;

  // ---- V0.8 rotated path (Course Up with mapRotDeg_ != 0) --------------------
  // The world-axis-aligned AABB of the visible (rotated) view rect is composed
  // from ordinary unrotated tiles into a PSRAM layer; the composed layer is
  // then rotated ONCE onto the canvas with the same angle as the ViewTransform.
  // Rotating the composed image (instead of each tile separately) guarantees
  // there are no seams/cracks between neighbouring tiles.
  if (fabs(mapRotDeg_) > mapcfg::kMapRotEpsDeg && ensureMapLayer()) {
    double minWx = 0.0, minWy = 0.0, maxWx = 0.0, maxWy = 0.0;
    if (mapmath::viewScreenRectToWorldAabb(vt, 0.0, mapcfg::kMapViewTop, mapcfg::kScreenW,
                                           mapcfg::kMapViewBottom, minWx, minWy, maxWx, maxWy)) {
      const int ox = static_cast<int>(floor(minWx)) - 2;
      const int oy = static_cast<int>(floor(minWy)) - 2;
      const int lw = static_cast<int>(ceil(maxWx)) - ox + 3;
      const int lh = static_cast<int>(ceil(maxWy)) - oy + 3;
      if (lw > 0 && lh > 0 && lw <= mapcfg::kMapLayerMax && lh <= mapcfg::kMapLayerMax) {
        mapLayer_.fillScreen(C_MAP_BG);
        const int worldPx = 256 * (1 << zoom_);
        int minTx = ox / 256;
        int minTy = oy / 256;
        if (minTx < 0) minTx = 0;
        if (minTy < 0) minTy = 0;
        const int maxTx = (ox + lw) / 256;
        const int maxTy = (oy + lh) / 256;
        for (int ty = minTy; ty <= maxTy; ++ty) {
          for (int tx = minTx; tx <= maxTx; ++tx) {
            if (tx < 0 || ty < 0 || tx * 256 >= worldPx || ty * 256 >= worldPx) continue;  // world bounds guard
            const int lx = tx * 256 - ox;
            const int ly = ty * 256 - oy;
            if (!pack.tileInPack(zoom_, tx, ty)) {
              drawPlaceholderTile(mapLayer_, TileState::OUT_OF_PACK, lx, ly, zoom_, tx, ty);
              continue;
            }
            if (!cacheOk_) {
              drawPlaceholderTile(mapLayer_, TileState::IO_ERROR, lx, ly, zoom_, tx, ty);
              continue;
            }
            const bool allowLoad = loads < maxLoads;
            TileResult tr = cache.get(zoom_, tx, ty, allowLoad);
            if (tr.performedLoad) ++loads;
            if (tr.state == TileState::READY && tr.sprite != nullptr) {
              mapLayer_.pushImage(lx, ly, mapcfg::kTileSize, mapcfg::kTileSize,
                                  reinterpret_cast<const uint16_t*>(tr.sprite->getBuffer()));
            } else {
              if (tr.state == TileState::PENDING) pending = true;
              drawPlaceholderTile(mapLayer_, tr.state, lx, ly, zoom_, tx, ty);
            }
          }
        }
        // single rotated blit: layer continuous center -> screen via the ViewTransform
        double scx = 0.0, scy = 0.0;
        mapmath::viewWorldToScreen(vt, ox + lw * 0.5, oy + lh * 0.5, scx, scy);
        canvas.pushImageRotateZoom(static_cast<float>(scx - 0.5), static_cast<float>(scy - 0.5),
                                   static_cast<float>(lw * 0.5 - 0.5), static_cast<float>(lh * 0.5 - 0.5),
                                   static_cast<float>(mapRotDeg_), 1.0f, 1.0f, lw, lh,
                                   reinterpret_cast<const uint16_t*>(mapLayer_.getBuffer()));
        pendingTiles_ = pending;
        return;
      }
    }
    // layer bound exceeded (cannot happen for kMapLayerMax=552): fall through to north-up path
  }

  // ---- unrotated fast path (North Up): unchanged V0.4..V0.7 behavior --------
  int minX = 0, maxX = 0, minY = 0, maxY = 0;
  mapmath::visibleTileRange(centerLon_, centerLat_, zoom_, 0, mapcfg::kMapViewTop, mapcfg::kScreenW,
                            mapcfg::kMapViewBottom - mapcfg::kMapViewTop, mapcfg::kMapCenterX, mapcfg::kMapCenterY,
                            minX, maxX, minY, maxY);
  const double tileWorld = 256.0;
  for (int ty = minY; ty <= maxY; ++ty) {
    for (int tx = minX; tx <= maxX; ++tx) {
      const int sx = static_cast<int>(lround(static_cast<double>(mapcfg::kMapCenterX) + tx * tileWorld - vt.cwx));
      const int sy = static_cast<int>(lround(static_cast<double>(mapcfg::kMapCenterY) + ty * tileWorld - vt.cwy));
      if (sx >= mapcfg::kScreenW || sy >= mapcfg::kMapViewBottom ||
          sx + mapcfg::kTileSize <= 0 || sy + mapcfg::kTileSize <= mapcfg::kMapViewTop) {
        continue;
      }
      if (!pack.tileInPack(zoom_, tx, ty)) {
        drawPlaceholderTile(canvas, TileState::OUT_OF_PACK, sx, sy, zoom_, tx, ty);
        continue;
      }
      if (!cacheOk_) {
        drawPlaceholderTile(canvas, TileState::IO_ERROR, sx, sy, zoom_, tx, ty);
        continue;
      }
      const bool allowLoad = loads < maxLoads;
      TileResult tr = cache.get(zoom_, tx, ty, allowLoad);
      if (tr.performedLoad) ++loads;
      if (tr.state == TileState::READY && tr.sprite != nullptr) {
        canvas.pushImage(sx, sy, mapcfg::kTileSize, mapcfg::kTileSize,
                         reinterpret_cast<const uint16_t*>(tr.sprite->getBuffer()));
      } else {
        if (tr.state == TileState::PENDING) pending = true;
        drawPlaceholderTile(canvas, tr.state, sx, sy, zoom_, tx, ty);
      }
    }
  }
  pendingTiles_ = pending;
}

void MapApp::renderAttributionStrip() {
  const int y0 = mapcfg::kMapViewBottom - mapcfg::kAttrH;
  canvas.fillRect(0, y0, mapcfg::kScreenW, mapcfg::kAttrH, C_TOP);
  canvas.drawFastHLine(0, y0, mapcfg::kScreenW, C_BORDER);
  const char* text = pack.attributionShort[0] ? pack.attributionShort : pack.attribution;
  textClipped(canvas, 6, y0 + 2, mapcfg::kScreenW - 12, text, pack.demo ? C_AMBER : C_MUTED, C_TOP, SMALL);
}

void MapApp::renderZoomButtons() {
  const bool canIn = zoom_ < pack.zoomMax;
  const bool canOut = zoom_ > pack.zoomMin;

  auto drawZoom = [&](int y, const char* label, bool enabled, uint8_t size) {
    const uint16_t fill = enabled ? C_PANEL : C_PANEL_ALT;
    const uint16_t border = enabled ? C_ACCENT : C_BORDER;
    const uint16_t fg = enabled ? C_TEXT : C_DIM;
    drawButton(canvas, mapcfg::kZoomBtnX, y, mapcfg::kZoomBtnW, mapcfg::kZoomBtnH, label, fill, border, fg, size);
  };

  drawZoom(mapcfg::kZoomPlusY, "+", canIn, TITLE);
  drawZoom(mapcfg::kZoomMinusY, "-", canOut, TITLE);
  drawZoom(mapcfg::kZoomResetY, "复位", true, SMALL);

  const locmgr::Status ls = locmgr::status();
  const bool hasFix = ls.inputEnabled && ls.fixState == locmgr::FixState::FIX;
  const bool gpsActive = ls.inputEnabled;
  drawButton(canvas, mapcfg::kGpsLocBtnX, mapcfg::kGpsLocBtnY, mapcfg::kGpsLocBtnW, mapcfg::kGpsLocBtnH, "定位",
             hasFix ? rgb565(20, 72, 68) : C_PANEL,
             hasFix ? C_ACCENT : (gpsActive ? C_AMBER : C_BORDER),
             hasFix ? C_TEXT : C_MUTED, SMALL);

  // Quick MAP -> GPS dashboard entry (under the locate button)
  drawButton(canvas, mapcfg::kGpsDashBtnX, mapcfg::kGpsDashBtnY, mapcfg::kGpsDashBtnW, mapcfg::kGpsDashBtnH, "仪表",
             C_PANEL, C_BLUE, C_TEXT, SMALL);
}

// V0.8: map orientation toggle button (top-left of the map view) + heading status chip
void MapApp::renderOrientControl() {
  const bool course = (orientMode_ == OrientMode::COURSE_UP);
  const heading::Output& ho = headingFilter_.out();
  uint16_t border = C_BLUE;
  if (course) {
    border = (!ho.hasHeading || ho.fallingBackNorth || ho.frozen) ? C_AMBER : C_ACCENT;
  }
  drawButton(canvas, mapcfg::kOrientBtnX, mapcfg::kOrientBtnY, mapcfg::kOrientBtnW, mapcfg::kOrientBtnH,
             course ? "航向上" : "北朝上", course ? rgb565(20, 58, 66) : C_PANEL, border, C_TEXT, BODY);
  if (!course) return;
  const char* msg = nullptr;
  if (!ho.hasHeading) {
    msg = "航向不可用→北朝上";
  } else if (ho.fallingBackNorth) {
    msg = "航向不可用→回北朝上";
  } else if (ho.frozen) {
    msg = "低速→保持上次航向";
  }
  if (!msg) return;
  const int tw = uifont::width(msg, SMALL);
  int w = tw + 12;
  if (mapcfg::kOrientChipX + w > kScreenW - 4) w = kScreenW - 4 - mapcfg::kOrientChipX;
  if (w < 24) return;
  canvas.fillRoundRect(mapcfg::kOrientChipX, mapcfg::kOrientChipY, w, mapcfg::kOrientChipH, 6, C_TOP);
  canvas.drawRoundRect(mapcfg::kOrientChipX, mapcfg::kOrientChipY, w, mapcfg::kOrientChipH, 6, C_AMBER);
  textClipped(canvas, mapcfg::kOrientChipX + 6, mapcfg::kOrientChipY + 4, w - 10, msg, C_AMBER, C_TOP, SMALL);
}

void MapApp::renderGpsMarkerIfEnabled() {
  if (!mapcfg::kShowGpsMarker) return;
  // V0.5: position comes from LocationManager (may be a switch-blended point).
  const locmgr::Status ls = locmgr::status();
  if (!ls.inputEnabled || ls.fixState == locmgr::FixState::NO_FIX || ls.source == locmgr::LocationSource::NONE) {
    return;
  }
  const locmgr::LocationData& fix = ls.current;
  double sx = 0.0, sy = 0.0;
  const mapmath::ViewTransform vt = currentView();
  if (!mapmath::viewLonLatToScreen(vt, fix.longitude, fix.latitude, sx, sy)) {
    return;
  }
  const int px = static_cast<int>(lround(sx));
  const int py = static_cast<int>(lround(sy));
  const int topY = mapcfg::kMapViewTop + 10;
  const int botY = mapcfg::kMapViewBottom - mapcfg::kAttrH - 10;
  if (px < 10 || px > mapcfg::kScreenW - 10 || py < topY || py > botY) return;
  const bool fresh = ls.fixState == locmgr::FixState::FIX;
  const uint16_t col = fresh ? C_BLUE : C_AMBER;
  // Accuracy circle only when the source reports HDOP (phone: no HDOP -> no circle)
  if (fresh && fix.hasHdop && fix.hdop > 0.2f) {
    const float accuracyM = fix.hdop * 5.0f;
    if (accuracyM > 1.0f) {
      const double mpp = 156543.03392 * cos(fix.latitude * 3.141592653589793 / 180.0) / pow(2.0, zoom_);
      if (mpp > 0.0) {
        const double r = static_cast<double>(accuracyM) / mpp;
        if (r > 12.0 && r < 70.0) canvas.drawCircle(px, py, static_cast<int>(lround(r)), C_BLUE);
      }
    }
  }
  canvas.fillCircle(px, py, 9, C_TEXT);
  canvas.fillCircle(px, py, 6, col);
  canvas.drawCircle(px, py, 12, col);
}

void MapApp::renderLayersPage() {
  canvas.fillScreen(C_BG);
  textTop(canvas, 16, 30, "图层", C_TEXT, C_BG, TITLE);
  canvas.drawFastHLine(16, 60, 448, C_BORDER);

  char line[160];
  drawPanel(canvas, 12, 68, 456, 94);
  snprintf(line, sizeof(line), "当前图层：%s", pack.loaded ? pack.layerName : "无");
  textClipped(canvas, 24, 74, 432, line, C_ACCENT, C_PANEL, BODY);
  if (pack.loaded) {
    snprintf(line, sizeof(line), "ID：%s   路径：%s", pack.layerId, pack.layerPath);
    textClipped(canvas, 24, 101, 432, line, C_TEXT, C_PANEL, SMALL);
    textClipped(canvas, 24, 119, 432, "256×256 PNG · XYZ · Web 墨卡托投影", C_TEXT, C_PANEL, SMALL);
    const char* partial = scan.partial ? "（部分）" : "";
    snprintf(line, sizeof(line), "缩放 Z%d–Z%d ｜ 扫描 %lu 张瓦片，%d 级%s", pack.zoomMin, pack.zoomMax,
             static_cast<unsigned long>(scan.tileCount), scan.zoomCount, partial);
    textClipped(canvas, 24, 137, 432, line, C_MUTED, C_PANEL, SMALL);
  } else {
    textClipped(canvas, 24, 102, 432, pack.lastError[0] ? pack.lastError : "未加载地图包", C_AMBER, C_PANEL, SMALL);
    textClipped(canvas, 24, 122, 432, "请把地图包复制到 TF 卡 maps/shijiazhuang/", C_MUTED, C_PANEL, SMALL);
  }

  const CacheStats& st = cache.stats();
  drawPanel(canvas, 12, 168, 456, 64);
  snprintf(line, sizeof(line), "地图包：%s ［%s］", pack.nameShort, pack.loaded ? pack.dataKind : "未加载");
  textClipped(canvas, 24, 174, 432, line, pack.demo ? C_AMBER : C_TEXT, C_PANEL, SMALL);
  snprintf(line, sizeof(line), "缓存：%d×128KB PSRAM + %uKB 临时区", mapcfg::kCacheSlots,
           static_cast<unsigned>(mapcfg::kPngScratchBytes / 1024));
  textClipped(canvas, 24, 192, 432, line, C_TEXT, C_PANEL, SMALL);
  snprintf(line, sizeof(line), "已用 %lu ｜ 命中 %lu ｜ 未命中 %lu ｜ 加载 %lu ｜ 淘汰 %lu",
           static_cast<unsigned long>(cache.usedSlots()), static_cast<unsigned long>(st.hits),
           static_cast<unsigned long>(st.misses), static_cast<unsigned long>(st.loads),
           static_cast<unsigned long>(st.evictions));
  textClipped(canvas, 24, 210, 432, line, C_MUTED, C_PANEL, SMALL);

  textTop(canvas, 16, 236, "版权说明", pack.demo ? C_AMBER : C_ACCENT, C_BG, SMALL);
  drawWrapped(canvas, 16, 252, 448, 17, pack.attribution, C_MUTED, C_BG, 1, SMALL);
}

void MapApp::renderBookmarkPage() {
  canvas.fillScreen(C_BG);
  textTop(canvas, 16, 30, "收藏", C_TEXT, C_BG, TITLE);
  canvas.drawFastHLine(16, 60, 448, C_BORDER);
  textTop(canvas, 16, 66, "视图中心与缩放保存在 NVS（offline_map）", C_MUTED, C_BG, SMALL);

  char line[160];
  drawPanel(canvas, 12, 90, 456, 50);
  textTop(canvas, 24, 96, "当前位置视图", C_ACCENT, C_PANEL, SMALL);
  snprintf(line, sizeof(line), "%.5f, %.5f ｜ 缩放 %d", centerLon_, centerLat_, zoom_);
  textClipped(canvas, 24, 114, 432, line, C_TEXT, C_PANEL, BODY);

  drawPanel(canvas, 12, 148, 456, 50);
  textTop(canvas, 24, 154, "上次保存视图", C_BLUE, C_PANEL, SMALL);
  if (savedValid_) {
    snprintf(line, sizeof(line), "%.5f, %.5f ｜ 缩放 %d", savedLon_, savedLat_, savedZoom_);
  } else {
    strlcpy(line, "尚未保存", sizeof(line));
  }
  textClipped(canvas, 24, 172, 432, line, C_TEXT, C_PANEL, BODY);

  drawButton(canvas, kBookmarkSaveX, kBookmarkBtnY, kBookmarkBtnW, kBookmarkBtnH, "保存到 NVS",
             rgb565(20, 72, 68), C_ACCENT, C_TEXT, BODY);
  drawButton(canvas, kBookmarkRestoreX, kBookmarkBtnY, kBookmarkBtnW, kBookmarkBtnH, "恢复视图",
             C_PANEL, C_BLUE, C_TEXT, BODY);

  textTop(canvas, 16, 257, "定位输入设置：点顶栏定位徽章，或 设置 → 定位输入（GPS）", C_DIM, C_BG, SMALL);
}

void MapApp::renderSettingsPage() {
  canvas.fillScreen(C_BG);
  textTop(canvas, 16, 30, "设置", C_TEXT, C_BG, TITLE);
  char line[200];
  snprintf(line, sizeof(line), "V%s", mapcfg::kAppVersion);
  textRight(canvas, 468, 38, line, C_DIM, C_BG, SMALL);
  canvas.drawFastHLine(16, 60, 448, C_BORDER);

  if (tf::mounted()) {
    snprintf(line, sizeof(line), "TF 卡：正常（%s）  PSRAM 余 %uKB", tf::modeName(),
             static_cast<unsigned>(ESP.getFreePsram() / 1024));
  } else {
    snprintf(line, sizeof(line), "TF 卡：异常  PSRAM 余 %uKB", static_cast<unsigned>(ESP.getFreePsram() / 1024));
  }
  textClipped(canvas, 16, 64, 448, line, tf::mounted() ? C_GREEN : C_RED, C_BG, SMALL);
  char bline[48];
  battery::detailLabel(bline, sizeof(bline));
  snprintf(line, sizeof(line), "内存余 %uKB ｜ 电池 %s", static_cast<unsigned>(ESP.getFreeHeap() / 1024), bline);
  textClipped(canvas, 16, 79, 288, line, C_TEXT, C_BG, SMALL);

  // V0.6: battery mode toggle (auto / no battery = pure USB-C) on the right of the info line
  {
    const bool noBat = (battery::mode() == battery::Mode::NO_BATTERY);
    drawButton(canvas, kSettingsBatModeX, kSettingsBatModeY, kSettingsBatModeW, kSettingsBatModeH,
               noBat ? "电池:无电池" : "电池:自动", noBat ? rgb565(20, 72, 68) : C_PANEL,
               noBat ? C_ACCENT : C_BORDER, noBat ? C_TEXT : C_MUTED, SMALL);
  }

  drawButton(canvas, kSettingsRetryX, kSettingsBtnY, kSettingsRetryW, kSettingsBtnH, "重试读卡",
             rgb565(20, 72, 68), C_ACCENT, C_TEXT, BODY);
  drawButton(canvas, kSettingsResetX, kSettingsBtnY, kSettingsResetW, kSettingsBtnH, "复位视图",
             C_PANEL, C_BLUE, C_TEXT, BODY);
  drawButton(canvas, kSettingsClearX, kSettingsBtnY, kSettingsClearW, kSettingsBtnH, "清空缓存",
             C_PANEL, C_AMBER, C_TEXT, BODY);

  // 蓝牙设备连接行（NMEA 桥配置）
  const GpsStatus bs = gps::status();
  drawButton(canvas, kSettingsBleX, kSettingsBleY, kSettingsBleW, kSettingsBleH, "",
             bs.bleState == BleState::CONNECTED ? rgb565(20, 72, 68) : C_PANEL,
             bs.bleState == BleState::FAILED ? C_AMBER : C_ACCENT, C_TEXT, BODY);
  textLeftVCenter(canvas, 24, kSettingsBleY + kSettingsBleH / 2, "蓝牙设备连接", C_TEXT, C_PANEL, BODY);
  char bstat[80];
  uint16_t bcol = C_MUTED;
  switch (bs.bleState) {
    case BleState::CONNECTED:
      snprintf(bstat, sizeof(bstat), "已连接：%s", bs.bleName);
      bcol = C_GREEN;
      break;
    case BleState::CONNECTING:
      strlcpy(bstat, "正在连接…", sizeof(bstat));
      bcol = C_BLUE;
      break;
    case BleState::SCANNING:
      strlcpy(bstat, "正在扫描…", sizeof(bstat));
      bcol = C_BLUE;
      break;
    case BleState::FAILED:
      strlcpy(bstat, bs.bleMsg[0] ? bs.bleMsg : "连接失败", sizeof(bstat));
      bcol = C_AMBER;
      break;
    default:
      if (bs.peerConnected) {
        const char* pn = bs.peerName[0] ? bs.peerName : (bs.peerAddr[0] ? bs.peerAddr : "设备");
        snprintf(bstat, sizeof(bstat), "外设已连接：%s", pn);
        bcol = C_GREEN;
      } else if (bleRecentBytes(bs, millis())) {
        strlcpy(bstat, "正在接收外设 NMEA", sizeof(bstat));
        bcol = C_GREEN;
      } else if (bs.bleHasSaved) {
        snprintf(bstat, sizeof(bstat), "已保存：%s", bs.bleSavedName[0] ? bs.bleSavedName : bs.bleSavedAddr);
        bcol = C_MUTED;
      } else {
        strlcpy(bstat, "未配置", sizeof(bstat));
        bcol = C_DIM;
      }
      break;
  }
  textClipped(canvas, 214, kSettingsBleY + 6, 244, bstat, bcol, C_PANEL, SMALL);

  // 定位输入（GPS）行：与蓝牙行同样式，点击进入 GPS 仪表盘
  const locmgr::Status ls = locmgr::status();
  drawButton(canvas, kSettingsGpsX, kSettingsGpsY, kSettingsGpsW, kSettingsGpsH, "",
             !ls.inputEnabled ? C_PANEL_ALT : C_PANEL, !ls.inputEnabled ? C_AMBER : C_ACCENT, C_TEXT, BODY);
  textLeftVCenter(canvas, 24, kSettingsGpsY + kSettingsGpsH / 2, "定位输入（GPS）", C_TEXT, C_PANEL, BODY);
  char gstat[64];
  uint16_t gcol = C_MUTED;
  if (!ls.inputEnabled) {
    strlcpy(gstat, "未启用 · 点击设置", sizeof(gstat));
    gcol = C_AMBER;
  } else {
    const char* modeCn = (ls.mode == locmgr::LocationMode::PHONE)  ? "手机"
                         : (ls.mode == locmgr::LocationMode::GNSS) ? "GNSS"
                                                                   : "自动";
    snprintf(gstat, sizeof(gstat), "%s · %s", modeCn, locmgr::statusText());
    gcol = (ls.fixState == locmgr::FixState::FIX)     ? C_GREEN
           : (ls.fixState == locmgr::FixState::STALE) ? C_AMBER
                                                      : C_MUTED;
  }
  textClipped(canvas, kSettingsGpsStatX, kSettingsGpsY + kSettingsGpsStatY1, kSettingsGpsStatW, gstat, gcol,
              C_PANEL, SMALL);

  // PPS 秒脉冲 / 对时状态（第二行）
  const pps::Status ps = pps::status();
  char pstat[72];
  uint16_t pcol = C_DIM;
  switch (ps.state) {
    case pps::State::PPS_LOCKED:
      snprintf(pstat, sizeof(pstat), "PPS 已锁定 %.3fs 偏差%+ldus 脉冲%lu",
               static_cast<double>(ps.medianIntervalUs) / 1000000.0, static_cast<long>(ps.deviationUs),
               static_cast<unsigned long>(ps.pulseCount));
      pcol = C_GREEN;
      break;
    case pps::State::PPS_UNLOCKED:
      snprintf(pstat, sizeof(pstat), "PPS 未锁定 脉冲%lu 间隔%ldus", static_cast<unsigned long>(ps.pulseCount),
               static_cast<long>(ps.lastIntervalUs));
      pcol = C_AMBER;
      break;
    case pps::State::PPS_NOT_DETECTED:
      snprintf(pstat, sizeof(pstat), "PPS 未检测到 脉冲%lu 空闲%s", static_cast<unsigned long>(ps.pulseCount),
               ps.idleHigh ? "高" : "低");
      pcol = C_MUTED;
      break;
    default:
      strlcpy(pstat, "PPS 已关闭（编译期）", sizeof(pstat));
      pcol = C_DIM;
      break;
  }
  textClipped(canvas, kSettingsGpsStatX, kSettingsGpsY + kSettingsGpsStatY2, kSettingsGpsStatW, pstat, pcol, C_PANEL,
              SMALL);

  // 重启到多固件引导菜单（app1 / ota_1）：需 3 秒内二次点击确认
  drawButton(canvas, kSettingsBootX, kSettingsBootY, kSettingsBootW, kSettingsBootH, "",
             bootConfirm_ ? rgb565(80, 36, 36) : C_PANEL,
             bootConfirm_ ? C_RED : C_BLUE, C_TEXT, BODY);
  textLeftVCenter(canvas, 24, kSettingsBootY + kSettingsBootH / 2, "重启到引导菜单", C_TEXT, C_PANEL, BODY);
  textClipped(canvas, 214, kSettingsBootY + 6, 244, bootConfirm_ ? "再点一次确认（3 秒）" : "多固件引导",
              bootConfirm_ ? C_RED : C_MUTED, C_PANEL, SMALL);

  const CacheStats& st = cache.stats();
  drawPanel(canvas, kSettingsCacheX, kSettingsCacheY, kSettingsCacheW, kSettingsCacheH);
  snprintf(line, sizeof(line), "缓存 命中 %lu ｜ 未命中 %lu ｜ 加载 %lu ｜ 淘汰 %lu ｜ 占用 %lu/%d",
           static_cast<unsigned long>(st.hits), static_cast<unsigned long>(st.misses),
           static_cast<unsigned long>(st.loads), static_cast<unsigned long>(st.evictions),
           static_cast<unsigned long>(cache.usedSlots()), mapcfg::kCacheSlots);
  textClipped(canvas, 22, kSettingsCacheY + 2, 436, line, C_TEXT, C_PANEL, SMALL);
  snprintf(line, sizeof(line), "错误 缺片 %lu ｜ 解码 %lu ｜ 读卡 %lu ｜ 扫描 %lu 张 %d 级 %lums%s",
           static_cast<unsigned long>(st.missingTiles), static_cast<unsigned long>(st.decodeFailures),
           static_cast<unsigned long>(st.ioErrors), static_cast<unsigned long>(scan.tileCount),
           scan.zoomCount, static_cast<unsigned long>(scan.elapsedMs), scan.partial ? "（部分）" : "");
  textClipped(canvas, 22, kSettingsCacheY + 16, 436, line, C_MUTED, C_PANEL, SMALL);
}

void MapApp::renderBtPage() {
  canvas.fillScreen(C_BG);
  const GpsStatus st = gps::status();
  const bool btRecent = bleRecentBytes(st, millis());
  char line[200];

  textTop(canvas, 16, 30, "蓝牙设备", C_TEXT, C_BG, TITLE);
  // 板子作为 BLE 外设被手机/中心设备连接时的状态（与下方 NMEA 桥状态区分）
  if (st.peerConnected) {
    char pline[80];
    if (st.peerName[0]) {
      snprintf(pline, sizeof(pline), "外设已连接：%s", st.peerName);
    } else {
      snprintf(pline, sizeof(pline), "外设已连接：%s", st.peerAddr[0] ? st.peerAddr : "未知设备");
    }
    textClipped(canvas, 118, 38, 350, pline, C_GREEN, C_BG, SMALL);
  } else {
    textRight(canvas, 468, 38, "外设未连接", C_DIM, C_BG, SMALL);
  }
  canvas.drawFastHLine(16, 60, 448, C_BORDER);

  uint16_t scol = C_MUTED;
  switch (st.bleState) {
    case BleState::CONNECTED:
      snprintf(line, sizeof(line), "NMEA 桥已连接：%s", st.bleName);
      scol = C_GREEN;
      break;
    case BleState::CONNECTING:
      snprintf(line, sizeof(line), "NMEA 桥：正在连接 %s…", st.bleTargetName[0] ? st.bleTargetName : st.bleTargetAddr);
      scol = C_BLUE;
      break;
    case BleState::SCANNING:
      snprintf(line, sizeof(line), "NMEA 桥扫描中：已发现 %d 个（6 秒）", gps::bleDeviceCount());
      scol = C_BLUE;
      break;
    case BleState::FAILED:
      snprintf(line, sizeof(line), "NMEA 桥：%s", st.bleMsg[0] ? st.bleMsg : "连接失败");
      scol = C_RED;
      break;
    default:
      if (st.bleHasSaved) {
        snprintf(line, sizeof(line), "NMEA 桥未连接（已保存：%s）", st.bleSavedName[0] ? st.bleSavedName : st.bleSavedAddr);
        scol = C_MUTED;
      } else if (st.peerConnected) {
        strlcpy(line, "NMEA 桥未配置（外设已连接，可直接写入 NMEA）", sizeof(line));
        scol = C_GREEN;
      } else if (btRecent) {
        strlcpy(line, "NMEA 桥未配置（正通过外设接收 NMEA）", sizeof(line));
        scol = C_GREEN;
      } else {
        strlcpy(line, "NMEA 桥未配置（点“扫描设备”查找）", sizeof(line));
        scol = C_MUTED;
      }
      break;
  }
  textClipped(canvas, 16, kBtStatusY, 448, line, scol, C_BG, SMALL);

  drawButton(canvas, kBtScanX, kBtBtnY, kBtScanW, kBtBtnH, st.bleState == BleState::SCANNING ? "停止扫描" : "扫描设备",
             st.bleState == BleState::SCANNING ? rgb565(20, 72, 68) : C_PANEL,
             st.bleState == BleState::SCANNING ? C_ACCENT : C_BLUE, C_TEXT, BODY);
  drawButton(canvas, kBtDiscX, kBtBtnY, kBtDiscW, kBtBtnH, "断开连接",
             st.bleState == BleState::CONNECTED ? rgb565(80, 36, 36) : C_PANEL,
             st.bleState == BleState::CONNECTED ? C_RED : C_BORDER, C_TEXT, BODY);
  drawButton(canvas, kBtReconnX, kBtBtnY, kBtReconnW, kBtBtnH, "重连已保存", C_PANEL,
             st.bleHasSaved ? C_ACCENT : C_BORDER, st.bleHasSaved ? C_TEXT : C_DIM, BODY);
  drawButton(canvas, kBtForgetX, kBtBtnY, kBtForgetW, kBtBtnH, "清除", C_PANEL,
             st.bleHasSaved ? C_AMBER : C_BORDER, st.bleHasSaved ? C_TEXT : C_DIM, SMALL);

  const int devCount = gps::bleDeviceCount();
  for (int r = 0; r < kBtListRows; ++r) {
    const int ry = kBtListY + r * kBtListRowH;
    const uint16_t rowBg = ((r & 1) != 0) ? C_PANEL_ALT : C_PANEL;
    canvas.fillRoundRect(12, ry, 456, kBtListRowH - 2, 5, rowBg);
    if (r < devCount) {
      const GpsBleDevice d = gps::bleDevice(r);
      const bool linked = st.bleState == BleState::CONNECTED && strcmp(d.addr, st.bleAddr) == 0;
      const bool saved = st.bleHasSaved && strcmp(d.addr, st.bleSavedAddr) == 0;
      snprintf(line, sizeof(line), "%d  %.18s  %ddBm  %s%s%s", r + 1, d.name, static_cast<int>(d.rssi), d.addr,
               saved ? "  已保存" : "", linked ? "  已连接" : "");
      textClipped(canvas, 22, ry + 5, 440, line, linked ? C_GREEN : (saved ? C_ACCENT : C_TEXT), rowBg, SMALL);
    } else if (r == 0) {
      strlcpy(line, st.bleState == BleState::SCANNING ? "正在搜索附近蓝牙设备…" : "未发现设备，点“扫描设备”开始（6 秒）",
              sizeof(line));
      textClipped(canvas, 22, ry + 5, 440, line, C_DIM, rowBg, SMALL);
    }
  }

  textTop(canvas, 16, 258, "点设备行连接；选中设备保存到 NVS，重启自动重连", C_DIM, C_BG, SMALL);
}

void MapApp::renderTopBar() {
  canvas.fillRect(0, 0, mapcfg::kScreenW, mapcfg::kTopBarH, C_TOP);
  canvas.drawFastHLine(0, mapcfg::kTopBarH - 1, mapcfg::kScreenW, C_BORDER);

  // 地图名（map.json 数据保持原文）
  textClipped(canvas, 6, 3, 124, pack.loaded ? pack.nameShort : "离线地图", C_TEXT, C_TOP, BODY);

  // 缩放徽章
  canvas.fillRoundRect(134, 3, 58, 22, 6, C_PANEL_ALT);
  canvas.drawRoundRect(134, 3, 58, 22, 6, C_BORDER);
  char ztext[24];
  snprintf(ztext, sizeof(ztext), "缩放 %d", zoom_);
  textCenter(canvas, 163, 14, ztext, C_ACCENT, C_PANEL_ALT, SMALL);

  // 定位徽章（点击进入 GPS/蓝牙页面）
  char glabel[24];
  uint16_t gcol = C_DIM;
  gpsBadgeInfo(glabel, sizeof(glabel), gcol);
  canvas.fillRoundRect(196, 3, 110, 22, 6, C_PANEL_ALT);
  canvas.drawRoundRect(196, 3, 110, 22, 6, gcol == C_DIM ? C_BORDER : gcol);
  canvas.fillCircle(208, 14, 4, gcol);
  textCenter(canvas, 258, 14, glabel, gcol, C_PANEL_ALT, SMALL);

  // TF 状态（点击重试挂载）
  const bool ok = tf::mounted();
  const uint16_t col = ok ? C_GREEN : C_RED;
  canvas.fillCircle(318, 14, 4, col);
  textCenter(canvas, 352, 14, ok ? "TF 正常" : "TF 异常", col, C_TOP, SMALL);

  // 电量：图标 + 中文标签（85% / 充电85% / 已充满 / 外接电源 / 外接85% / 无电池）
  char blabel[24];
  battery::topLabel(blabel, sizeof(blabel));
  uint16_t bcol = C_TEXT;
  const BatState bs = battery::state();
  if (bs == BatState::CHARGING || bs == BatState::FULL) {
    bcol = C_GREEN;
  } else if (bs == BatState::EXT_POWER || bs == BatState::EXT_BATTERY) {
    bcol = C_AMBER;
  } else if (bs == BatState::NO_BATTERY || bs == BatState::INIT) {
    bcol = C_DIM;
  } else {
    const int pct = battery::percent();
    if (pct >= 0 && pct <= 15) bcol = C_RED;
    else if (pct >= 0 && pct <= 30) bcol = C_AMBER;
  }
  drawBatteryIcon(canvas, 384, 8, 20, 12, battery::percent(), bcol, bs == BatState::CHARGING);
  textClipped(canvas, 410, 4, 66, blabel, bcol, C_TOP, SMALL);
}

void MapApp::renderBottomNav() {
  canvas.fillRect(0, mapcfg::kNavY, mapcfg::kScreenW, mapcfg::kBottomNavH, C_NAV);
  canvas.drawFastHLine(0, mapcfg::kNavY, mapcfg::kScreenW, C_BORDER);
  // V0.7: 6 tabs -> 地图 / 图层 / 轨迹 / 航点 / 收藏 / 设置
  static const char* kLabels[6] = {"地图", "图层", "轨迹", "航点", "收藏", "设置"};
  int activeIdx = -1;
  if (page_ == Page::MAP) activeIdx = 0;
  else if (page_ == Page::LAYERS) activeIdx = 1;
  else if (page_ == Page::TRACKS) activeIdx = 2;
  else if (page_ == Page::WAYPOINTS) activeIdx = 3;
  else if (page_ == Page::BOOKMARK) activeIdx = 4;
  else if (page_ == Page::SETTINGS || page_ == Page::BT) activeIdx = 5;

  for (int i = 0; i < 6; ++i) {
    const int x = i * mapcfg::kNavTabW;
    const bool active = i == activeIdx;
    if (active) {
      canvas.fillRect(x + 1, mapcfg::kNavY + 1, mapcfg::kNavTabW - 2, mapcfg::kBottomNavH - 1, C_NAV_ACTIVE);
      canvas.fillRect(x + 18, mapcfg::kNavY, mapcfg::kNavTabW - 36, 3, C_ACCENT);
    }
    textCenter(canvas, x + mapcfg::kNavTabW / 2, mapcfg::kNavY + mapcfg::kBottomNavH / 2 + 1,
               kLabels[i], active ? C_TEXT : C_MUTED, active ? C_NAV_ACTIVE : C_NAV, BODY);
    if (i > 0) canvas.drawFastVLine(x, mapcfg::kNavY + 6, mapcfg::kBottomNavH - 12, C_BORDER);
  }
}

void MapApp::renderToast() {
  char tmp[128];
  strlcpy(tmp, toast_, sizeof(tmp));
  const int maxTW = 340;
  uifont::clipUtf8(tmp, sizeof(tmp), maxTW, BODY);
  const int tw = uifont::width(tmp, BODY);
  int w = tw + 24;
  if (w < 96) w = 96;
  if (w > 364) w = 364;
  const int x = (mapcfg::kScreenW - w) / 2;
  const int y = mapcfg::kMapViewBottom - mapcfg::kAttrH - 38;
  canvas.fillRoundRect(x, y, w, 28, 8, C_TOP);
  canvas.drawRoundRect(x, y, w, 28, 8, C_ACCENT);
  textCenter(canvas, x + w / 2, y + 14, tmp, C_TEXT, C_TOP, BODY);
}
