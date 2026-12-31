#include "map_app.h"

#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "app_log.h"
#include "navigation_manager.h"
#include "tf_storage.h"
#include "ui_draw.h"
#include "ui_font.h"
#include "waypoint_manager.h"

namespace {

using namespace mapcfg;
using namespace uidraw;
using uifont::BODY;
using uifont::SMALL;
using uifont::TITLE;

bool inRect(int x, int y, int rx, int ry, int rw, int rh) {
  return x >= rx && x < rx + rw && y >= ry && y < ry + rh;
}

bool inNearFuture(uint32_t now, uint32_t until) {
  return until != 0 && static_cast<int32_t>(until - now) > 0;
}

void fmtDistance(double m, char* out, size_t n) {
  if (m >= 1000.0) {
    snprintf(out, n, "%.2f km", m / 1000.0);
  } else {
    snprintf(out, n, "%.0f m", m);
  }
}

void fmtUtcDateTime(uint32_t epoch, char* out, size_t n) {
  if (epoch == 0) {
    strlcpy(out, "—", n);
    return;
  }
  const time_t t = static_cast<time_t>(epoch);
  struct tm tmv;
  gmtime_r(&t, &tmv);
  char tmp[56];
  snprintf(tmp, sizeof(tmp), "%04d-%02d-%02d %02d:%02d", tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday, tmv.tm_hour,
           tmv.tm_min);
  strlcpy(out, tmp, n);
}

// Liang-Barsky clip for the navigation dashed line (screen space)
bool clipSegLocal(double& x0, double& y0, double& x1, double& y1, double xmin, double ymin, double xmax,
                  double ymax) {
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
  const double nx0 = x0 + t0 * dx, ny0 = y0 + t0 * dy;
  const double nx1 = x0 + t1 * dx, ny1 = y0 + t1 * dy;
  x0 = nx0;
  y0 = ny0;
  x1 = nx1;
  y1 = ny1;
  return true;
}

void drawDashedLine(LGFX_Sprite& g, int x0, int y0, int x1, int y1, uint16_t col, uint16_t halo, double dash,
                    double gap) {
  const double dx = x1 - x0;
  const double dy = y1 - y0;
  const double len = sqrt(dx * dx + dy * dy);
  if (len < 1.0) return;
  const double ux = dx / len;
  const double uy = dy / len;
  double pos = 0.0;
  while (pos < len) {
    const double e = (pos + dash < len) ? (pos + dash) : len;
    const int ax = static_cast<int>(lround(x0 + ux * pos));
    const int ay = static_cast<int>(lround(y0 + uy * pos));
    const int bx = static_cast<int>(lround(x0 + ux * e));
    const int by = static_cast<int>(lround(y0 + uy * e));
    g.drawLine(ax - 1, ay, bx - 1, by, halo);
    g.drawLine(ax + 1, ay, bx + 1, by, halo);
    g.drawLine(ax, ay + 1, bx, by + 1, halo);
    g.drawLine(ax, ay - 1, bx, by - 1, halo);
    g.drawLine(ax, ay, bx, by, col);
    pos += dash + gap;
  }
}

// keyboard geometry shared by render and touch (44 keys)
struct KbKey {
  int x = 0, y = 0, w = 0, h = 0;
  char label[8] = "";
  char ch = 0;
  uint8_t action = 0;  // 0 char, 1 backspace, 2 clear, 3 cancel, 4 ok
};

int buildKbKeys(KbKey* k, int maxKeys) {
  if (!k || maxKeys < 44) return 0;
  int n = 0;
  static const char* rows[3] = {"ABCDEFGHIJKL", "MNOPQRSTUVWX", "YZ0123456789"};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 12; ++c) {
      k[n].x = 13 + c * 38;
      k[n].y = 112 + r * 34;
      k[n].w = 36;
      k[n].h = 30;
      k[n].label[0] = rows[r][c];
      k[n].label[1] = '\0';
      k[n].ch = rows[r][c];
      k[n].action = 0;
      ++n;
    }
  }
  struct D {
    const char* label;
    int w;
    char ch;
    uint8_t action;
  };
  static const D d[8] = {{"-", 36, '-', 0},  {"_", 36, '_', 0},   {".", 36, '.', 0},  {" ", 36, ' ', 0},
                         {"←", 36, 0, 1},   {"清空", 52, 0, 2}, {"取消", 52, 0, 3}, {"保存", 52, 0, 4}};
  int x = 58;
  const int y = 214;
  for (int i = 0; i < 8; ++i) {
    k[n].x = x;
    k[n].y = y;
    k[n].w = d[i].w;
    k[n].h = 30;
    if (i == 3) {
      strlcpy(k[n].label, "空格", sizeof(k[n].label));
    } else {
      strlcpy(k[n].label, d[i].label, sizeof(k[n].label));
    }
    k[n].ch = d[i].ch;
    k[n].action = d[i].action;
    x += d[i].w + 4;
    ++n;
  }
  return n;
}

}  // namespace

// ===========================================================================
// MAP overlays: current position -> target navigation line + waypoint pins
// (drawn after the track overlay, before the GPS marker and map buttons)
// ===========================================================================
void MapApp::renderNavLineOverlay() {
  if (!navMgr_.active() || !pack.loaded) return;
  const nav::NavData& d = navMgr_.data();
  const locmgr::Status ls = locmgr::status();
  if (!ls.inputEnabled || ls.fixState == locmgr::FixState::NO_FIX || !ls.current.fixValid) return;
  // V0.8: same rotation-aware ViewTransform as tiles / tracks / waypoints / marker
  const mapmath::ViewTransform vt = currentView();
  double sx0 = 0.0, sy0 = 0.0, sx1 = 0.0, sy1 = 0.0;
  if (!mapmath::viewLonLatToScreen(vt, ls.current.longitude, ls.current.latitude, sx0, sy0)) return;
  if (!mapmath::viewLonLatToScreen(vt, d.targetLon, d.targetLat, sx1, sy1)) return;
  double ax = sx0, ay = sy0, bx = sx1, by = sy1;
  if (!clipSegLocal(ax, ay, bx, by, 0.0, kMapViewTop, kScreenW - 1.0, kMapViewBottom - 1.0)) return;
  drawDashedLine(canvas, static_cast<int>(lround(ax)), static_cast<int>(lround(ay)), static_cast<int>(lround(bx)),
                 static_cast<int>(lround(by)), C_NAV_LINE, C_NAV_LINE_HALO, 9.0, 5.0);
}

void MapApp::renderWaypointOverlay() {
  if (!pack.loaded) return;
  const size_t n = wpman::count();
  if (n == 0) return;
  const uint32_t selId = wpman::selectedId();
  const uint32_t tgtId = navMgr_.active() ? navMgr_.data().targetId : 0;
  const double margin = 18.0;
  int selSx = -1000, selSy = -1000;
  const wp::Waypoint* selW = nullptr;
  const mapmath::ViewTransform vt = currentView();
  for (size_t i = 0; i < n; ++i) {
    const wp::Waypoint* w = wpman::at(i);
    if (!w) continue;
    double sx = 0.0, sy = 0.0;
    if (!mapmath::viewLonLatToScreen(vt, w->lon, w->lat, sx, sy)) continue;
    if (sx < -margin || sx > kScreenW + margin || sy < kMapViewTop - margin || sy > kMapViewBottom + margin) {
      continue;  // viewport culling: only pins inside the map view are drawn, each exactly once
    }
    const int ix = static_cast<int>(lround(sx));
    const int iy = static_cast<int>(lround(sy));
    drawWaypointPin(canvas, ix, iy, w->category, w->id == selId, w->id == tgtId);
    if (w->id == selId) {
      selSx = ix;
      selSy = iy;
      selW = w;
    }
  }
  // small name label for the selected waypoint
  if (selW && selW->name[0]) {
    const int tw = uifont::width(selW->name, SMALL);
    int lx = selSx + 16;
    int ly = selSy - 24;
    if (lx + tw + 10 > kScreenW - 4) lx = selSx - 16 - (tw + 10);
    if (lx < 4) lx = 4;
    if (ly < kMapViewTop + 4) ly = selSy + 14;
    canvas.fillRoundRect(lx, ly, tw + 10, 18, 5, C_TOP);
    canvas.drawRoundRect(lx, ly, tw + 10, 18, 5, C_ACCENT);
    uifont::draw(canvas, lx + 5, ly + 2, selW->name, C_TEXT, C_TOP, SMALL);
  }
}

// ===========================================================================
// MAP modals: long-press menu + waypoint info card
// ===========================================================================
void MapApp::closeMapModals() {
  wpMenuOpen_ = false;
  wpInfoOpen_ = false;
}

void MapApp::openLongPressMenu(int sx, int sy, uint32_t now) {
  (void)now;
  double lon = 0.0, lat = 0.0;
  const mapmath::ViewTransform vt = currentView();
  if (!mapmath::viewScreenToLonLat(vt, sx, sy, lon, lat)) return;  // V0.8: rotation-aware inverse
  wpMenuLon_ = lon;
  wpMenuLat_ = lat;
  int x = sx - kWpMenuW / 2;
  int y = sy - 10;
  if (x < 6) x = 6;
  if (x + kWpMenuW > kScreenW - 6) x = kScreenW - 6 - kWpMenuW;
  if (y < kMapViewTop + 4) y = kMapViewTop + 4;
  if (y + kWpMenuH > kMapViewBottom - 4) y = kMapViewBottom - 4 - kWpMenuH;
  wpMenuX_ = x;
  wpMenuY_ = y;
  wpMenuOpen_ = true;
  wpInfoOpen_ = false;
  dirty_ = true;
  APPLOG("[WP] long-press at screen=%d,%d -> lon=%.6f lat=%.6f\n", sx, sy, wpMenuLon_, wpMenuLat_);
}

void MapApp::createWaypointAtPoint(double lon, double lat, bool navigate, uint32_t now) {
  (void)now;
  const uint32_t id = wpman::add(lon, lat, false, 0.0f, wp::CAT_OTHER);
  if (id == 0) {
    showToast(wpman::lastError()[0] ? wpman::lastError() : "创建航点失败", 2000);
    return;
  }
  wpman::select(id);
  const wp::Waypoint* w = wpman::findById(id);
  char nm[24];
  strlcpy(nm, w ? w->name : "WPT", sizeof(nm));
  if (navigate) {
    startNavigationTo(id);
    char msg[72];
    snprintf(msg, sizeof(msg), "已创建 %s 并开始导航", nm);
    showToast(msg, 1800);
  } else if (wpman::isDirty()) {
    char msg[72];
    snprintf(msg, sizeof(msg), "已创建 %s（TF 保存失败，仅内存）", nm);
    showToast(msg, 2200);
  } else {
    char msg[72];
    snprintf(msg, sizeof(msg), "已保存航点 %s", nm);
    showToast(msg, 1600);
  }
  dirty_ = true;
}

void MapApp::createWaypointAtCurrent(uint32_t now) {
  const locmgr::Status ls = locmgr::status();
  if (!ls.inputEnabled || ls.fixState == locmgr::FixState::NO_FIX || !ls.current.fixValid) {
    showToast("无有效定位，无法新建（可长按地图创建）", 2200);
    return;
  }
  (void)now;
  const uint32_t id = wpman::add(ls.current.latitude, ls.current.longitude, ls.current.hasAltitude,
                                 ls.current.altitudeM, wp::CAT_OTHER);
  if (id == 0) {
    showToast(wpman::lastError()[0] ? wpman::lastError() : "创建航点失败", 2000);
    return;
  }
  wpman::select(id);
  scrollToSelectedWaypoint();
  const wp::Waypoint* w = wpman::findById(id);
  char nm[24];
  strlcpy(nm, w ? w->name : "WPT", sizeof(nm));
  if (wpman::isDirty()) {
    char msg[72];
    snprintf(msg, sizeof(msg), "已新建 %s（TF 保存失败，仅内存）", nm);
    showToast(msg, 2200);
  } else {
    char msg[72];
    snprintf(msg, sizeof(msg), "已新建航点 %s", nm);
    showToast(msg, 1600);
  }
  wpDeleteArmUntil_ = 0;
  dirty_ = true;
}

void MapApp::handleWaypointDeleted(uint32_t id) {
  if (navMgr_.active() && navMgr_.data().targetId == id) {
    stopNavigation(true);
    showToast("目标航点已删除，导航已停止", 2200);
  }
  clampWpOffset();
  dirty_ = true;
}

void MapApp::scrollToSelectedWaypoint() {
  const int idx = wpman::indexOfId(wpman::selectedId());
  if (idx < 0) return;
  if (idx < wpOffset_) wpOffset_ = idx;
  if (idx >= wpOffset_ + kWpListRows) wpOffset_ = idx - kWpListRows + 1;
  clampWpOffset();
}

void MapApp::clampWpOffset() {
  const int cnt = static_cast<int>(wpman::count());
  const int maxOff = cnt > kWpListRows ? cnt - kWpListRows : 0;
  if (wpOffset_ < 0) wpOffset_ = 0;
  if (wpOffset_ > maxOff) wpOffset_ = maxOff;
}

int MapApp::hitTestWaypoint(int x, int y) {
  if (!pack.loaded) return -1;
  const size_t n = wpman::count();
  int best = -1;
  double bestD = 15.0 * 15.0;
  const mapmath::ViewTransform vt = currentView();
  for (size_t i = 0; i < n; ++i) {
    const wp::Waypoint* w = wpman::at(i);
    if (!w) continue;
    double sx = 0.0, sy = 0.0;
    if (!mapmath::viewLonLatToScreen(vt, w->lon, w->lat, sx, sy)) continue;
    if (sy < kMapViewTop || sy > kMapViewBottom) continue;
    const double dx = sx - static_cast<double>(x);
    const double dy = sy - static_cast<double>(y);
    const double d2 = dx * dx + dy * dy;
    if (d2 <= bestD) {
      bestD = d2;
      best = static_cast<int>(i);
    }
  }
  return best;
}

void MapApp::renderMapModals() {
  if (wpMenuOpen_) {
    const int x = wpMenuX_, y = wpMenuY_;
    canvas.fillRoundRect(x, y, kWpMenuW, kWpMenuH, 8, D_CARD);
    canvas.drawRoundRect(x, y, kWpMenuW, kWpMenuH, 8, C_ACCENT);
    char line[64];
    snprintf(line, sizeof(line), "%.5f, %.5f", wpMenuLat_, wpMenuLon_);
    textClipped(canvas, x + 10, y + 5, kWpMenuW - 20, line, D_MUTED, D_CARD, SMALL);
    const int bx = x + 8;
    const int bw = kWpMenuW - 16;
    const int bh = 28;
    drawButton(canvas, bx, y + 24, bw, bh, "保存为航点", rgb565(20, 72, 68), C_ACCENT, C_TEXT, BODY);
    drawButton(canvas, bx, y + 24 + 32, bw, bh, "开始导航到此处", D_CARD_ALT, C_NAV_LINE, C_TEXT, BODY);
    drawButton(canvas, bx, y + 24 + 64, bw, bh, "取消", D_CARD_ALT, D_BORDER, C_MUTED, BODY);
  }
  if (wpInfoOpen_) {
    const wp::Waypoint* w = wpman::findById(wpInfoId_);
    if (!w) {
      wpInfoOpen_ = false;
      return;
    }
    const int x = wpInfoX_, y = wpInfoY_;
    canvas.fillRoundRect(x, y, kWpInfoW, kWpInfoH, 8, D_CARD);
    canvas.drawRoundRect(x, y, kWpInfoW, kWpInfoH, 8, wpCategoryColor(w->category));
    char line[160], val[48];
    textClipped(canvas, x + 10, y + 5, kWpInfoW - 20, w->name, D_TEXT, D_CARD, TITLE);
    if (w->hasAltitude) {
      snprintf(val, sizeof(val), "%.1f m", static_cast<double>(w->altitudeM));
    } else {
      strlcpy(val, "—（无数据）", sizeof(val));
    }
    snprintf(line, sizeof(line), "类别 %s ｜ 海拔 %s", wp::categoryNameCn(w->category), val);
    textClipped(canvas, x + 10, y + 34, kWpInfoW - 20, line, D_TEXT, D_CARD, SMALL);
    char ts[24];
    fmtUtcDateTime(w->createdAt, ts, sizeof(ts));
    snprintf(line, sizeof(line), "创建 %s UTC", ts);
    textClipped(canvas, x + 10, y + 50, kWpInfoW - 20, line, D_MUTED, D_CARD, SMALL);
    snprintf(line, sizeof(line), "备注 %s", w->note[0] ? w->note : "—");
    textClipped(canvas, x + 10, y + 66, kWpInfoW - 20, line, D_MUTED, D_CARD, SMALL);
    const locmgr::Status ls = locmgr::status();
    if (ls.inputEnabled && ls.fixState == locmgr::FixState::FIX && ls.current.fixValid) {
      const double dist = nav::distanceM(ls.current.latitude, ls.current.longitude, w->lat, w->lon);
      const double brg = nav::initialBearingDeg(ls.current.latitude, ls.current.longitude, w->lat, w->lon);
      char ds[24];
      fmtDistance(dist, ds, sizeof(ds));
      snprintf(line, sizeof(line), "距离 %s ｜ 方位 %03.0f° %s", ds, brg, nav::compass8Cn(static_cast<float>(brg)));
    } else {
      strlcpy(line, "距离 —（NO FIX）", sizeof(line));
    }
    textClipped(canvas, x + 10, y + 82, kWpInfoW - 20, line, C_NAV_LINE, D_CARD, SMALL);
    drawButton(canvas, x + 10, y + 112, 140, 30, "导航至此", rgb565(20, 72, 68), C_NAV_LINE, C_TEXT, BODY);
    drawButton(canvas, x + 158, y + 112, 120, 30, "关闭", D_CARD_ALT, D_BORDER, C_MUTED, BODY);
  }
}

void MapApp::handleMapModalPress(int x, int y, uint32_t now) {
  if (wpMenuOpen_) {
    const int bx = wpMenuX_ + 8;
    const int bw = kWpMenuW - 16;
    const int bh = 28;
    if (inRect(x, y, bx, wpMenuY_ + 24, bw, bh)) {
      closeMapModals();
      const double lon = wpMenuLon_, lat = wpMenuLat_;
      createWaypointAtPoint(lon, lat, false, now);
    } else if (inRect(x, y, bx, wpMenuY_ + 24 + 32, bw, bh)) {
      closeMapModals();
      const double lon = wpMenuLon_, lat = wpMenuLat_;
      createWaypointAtPoint(lon, lat, true, now);
    } else {
      closeMapModals();  // Cancel button or tap outside
      dirty_ = true;
    }
    pointerControl_ = true;
    return;
  }
  if (wpInfoOpen_) {
    if (inRect(x, y, wpInfoX_ + 10, wpInfoY_ + 112, 140, 30)) {
      const uint32_t id = wpInfoId_;
      closeMapModals();
      startNavigationTo(id);
    } else {
      closeMapModals();  // Close button or tap outside
      dirty_ = true;
    }
    pointerControl_ = true;
    return;
  }
}

// ===========================================================================
// WAYPOINTS page (Page::WAYPOINTS, bottom nav "航点")
// ===========================================================================
void MapApp::renderWaypointsPage() {
  canvas.fillScreen(C_BG);
  const size_t cnt = wpman::count();
  const uint32_t selId = wpman::selectedId();
  const wp::Waypoint* sel = wpman::findById(selId);
  const uint32_t now = millis();
  char line[200];

  textTop(canvas, 14, 30, "航点", C_TEXT, C_BG, TITLE);
  const bool tfOk = tf::mounted();
  if (tfOk) {
    snprintf(line, sizeof(line), "共 %u 个 ｜ /waypoints", static_cast<unsigned>(cnt));
  } else {
    snprintf(line, sizeof(line), "共 %u 个 ｜ TF 不可用(仅内存)", static_cast<unsigned>(cnt));
  }
  textRight(canvas, 468, 38, line, tfOk ? C_MUTED : C_AMBER, C_BG, SMALL);

  const bool hasSel = sel != nullptr;
  const bool navActive = navMgr_.active();
  const bool navIsSel = navActive && hasSel && navMgr_.data().targetId == sel->id;

  // row 1
  drawButton(canvas, kWpNewX, kWpBtn1Y, kWpNewW, kWpBtnH, "新建当前位置", C_PANEL, C_ACCENT, C_TEXT, BODY);
  drawButton(canvas, kWpNavX, kWpBtn1Y, kWpNavW, kWpBtnH, navIsSel ? "查看导航" : "开始导航",
             navIsSel ? rgb565(20, 72, 68) : (hasSel ? C_PANEL : C_PANEL_ALT),
             navIsSel ? C_ACCENT : (hasSel ? C_NAV_LINE : C_BORDER), hasSel ? C_TEXT : C_DIM, BODY);
  drawButton(canvas, kWpRenameX, kWpBtn1Y, kWpRenameW, kWpBtnH, "改名", hasSel ? C_PANEL : C_PANEL_ALT,
             hasSel ? C_BLUE : C_BORDER, hasSel ? C_TEXT : C_DIM, BODY);
  drawButton(canvas, kWpNoteX, kWpBtn1Y, kWpNoteW, kWpBtnH, "备注", hasSel ? C_PANEL : C_PANEL_ALT,
             hasSel ? C_BLUE : C_BORDER, hasSel ? C_TEXT : C_DIM, BODY);

  // row 2
  char catLabel[40];
  if (hasSel) {
    snprintf(catLabel, sizeof(catLabel), "类别:%s", wp::categoryNameCn(sel->category));
  } else {
    strlcpy(catLabel, "类别", sizeof(catLabel));
  }
  drawButton(canvas, kWpCatX, kWpBtn2Y, kWpCatW, kWpBtnH, catLabel, hasSel ? C_PANEL : C_PANEL_ALT,
             hasSel ? wpCategoryColor(sel->category) : C_BORDER, hasSel ? C_TEXT : C_DIM, BODY);
  const bool delArmed = inNearFuture(now, wpDeleteArmUntil_);
  drawButton(canvas, kWpDelX, kWpBtn2Y, kWpDelW, kWpBtnH, delArmed ? "确认删" : "删除",
             delArmed ? rgb565(80, 36, 36) : (hasSel ? C_PANEL : C_PANEL_ALT),
             delArmed ? C_RED : (hasSel ? C_AMBER : C_BORDER), hasSel ? C_TEXT : C_DIM, BODY);
  drawButton(canvas, kWpMapX, kWpBtn2Y, kWpMapW, kWpBtnH, "地图", C_PANEL, C_BLUE, C_TEXT, BODY);

  // list (6 visible rows, scrollable via up/down buttons when count > 6)
  const uint32_t tgtId = navActive ? navMgr_.data().targetId : 0;
  for (int r = 0; r < kWpListRows; ++r) {
    const int idx = wpOffset_ + r;
    const int ry = kWpListY + r * kWpRowH;
    const uint16_t rowBg = (r & 1) ? C_PANEL_ALT : C_PANEL;
    const wp::Waypoint* w = wpman::at(static_cast<size_t>(idx));
    const bool selected = (w && w->id == selId);
    const uint16_t bg = selected ? rgb565(28, 56, 66) : rowBg;
    canvas.fillRect(kWpListX, ry, kWpListW, kWpRowH - 1, bg);
    if (selected) canvas.drawRect(kWpListX, ry, kWpListW, kWpRowH - 1, C_ACCENT);
    if (!w || !w->id) {
      if (r == 0 && cnt == 0) {
        textClipped(canvas, kWpListX + 6, ry + 2, kWpListW - 12,
                    tfOk ? "暂无航点：点「新建当前位置」或在地图上长按创建" : "TF 卡未挂载：航点仅保存在内存",
                    D_DIM, bg, SMALL);
      }
      continue;
    }
    canvas.fillCircle(kWpListX + 12, ry + kWpRowH / 2, 5, wpCategoryColor(w->category));
    canvas.drawCircle(kWpListX + 12, ry + kWpRowH / 2, 6, C_TEXT);
    textClipped(canvas, kWpListX + 22, ry + 2, 128, w->name, selected ? C_TEXT : D_TEXT, bg, SMALL);
    textClipped(canvas, kWpListX + 154, ry + 2, 34, wp::categoryNameCn(w->category), wpCategoryColor(w->category), bg,
                SMALL);
    snprintf(line, sizeof(line), "%.5f,%.5f", w->lat, w->lon);
    textClipped(canvas, kWpListX + 192, ry + 2, 164, line, C_MUTED, bg, SMALL);
    if (w->id == tgtId) textClipped(canvas, kWpListX + 358, ry + 2, 64, "导航中", C_NAV_LINE, bg, SMALL);
  }
  if (cnt > static_cast<size_t>(kWpListRows)) {
    const bool upOn = wpOffset_ > 0;
    const bool dnOn = wpOffset_ + kWpListRows < static_cast<int>(cnt);
    drawButton(canvas, kWpScrollX, kWpScrollUpY, kWpScrollW, kWpScrollH, "↑", upOn ? C_PANEL : C_PANEL_ALT,
               upOn ? C_BLUE : C_BORDER, upOn ? C_TEXT : C_DIM, BODY);
    drawButton(canvas, kWpScrollX, kWpScrollDnY, kWpScrollW, kWpScrollH, "↓", dnOn ? C_PANEL : C_PANEL_ALT,
               dnOn ? C_BLUE : C_BORDER, dnOn ? C_TEXT : C_DIM, BODY);
  }

  // detail line for the selected waypoint
  if (hasSel) {
    char alt[24];
    if (sel->hasAltitude) {
      snprintf(alt, sizeof(alt), "%.1f m", static_cast<double>(sel->altitudeM));
    } else {
      strlcpy(alt, "—", sizeof(alt));
    }
    char ts[24];
    fmtUtcDateTime(sel->createdAt, ts, sizeof(ts));
    snprintf(line, sizeof(line), "备注:%s ｜ 海拔 %s ｜ 创建 %s UTC", sel->note[0] ? sel->note : "—", alt, ts);
    textClipped(canvas, 12, kWpDetailY, 456, line, D_MUTED, C_BG, SMALL);
  } else {
    strlcpy(line, "点列表行选中航点；改名/备注用下方键盘输入", sizeof(line));
    textClipped(canvas, 12, kWpDetailY, 456, line, D_MUTED, C_BG, SMALL);
  }

  if (kbOpen_) renderKeyboardModal();
}

void MapApp::handleWaypointsPress(int x, int y, uint32_t now) {
  if (kbOpen_) {
    handleKeyboardPress(x, y, now);
    return;
  }
  const size_t cnt = wpman::count();
  const uint32_t selId = wpman::selectedId();
  const wp::Waypoint* sel = wpman::findById(selId);

  if (inRect(x, y, kWpNewX, kWpBtn1Y, kWpNewW, kWpBtnH)) {
    wpDeleteArmUntil_ = 0;
    createWaypointAtCurrent(now);
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  if (inRect(x, y, kWpNavX, kWpBtn1Y, kWpNavW, kWpBtnH)) {
    wpDeleteArmUntil_ = 0;
    if (!sel) {
      showToast("请先选择一个航点", 1400);
    } else if (navMgr_.active() && navMgr_.data().targetId == sel->id) {
      setPage(Page::NAV);
    } else {
      startNavigationTo(sel->id);
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  if (inRect(x, y, kWpRenameX, kWpBtn1Y, kWpRenameW, kWpBtnH)) {
    wpDeleteArmUntil_ = 0;
    if (!sel) {
      showToast("请先选择一个航点", 1400);
    } else {
      openKeyboard(false, sel->id);
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  if (inRect(x, y, kWpNoteX, kWpBtn1Y, kWpNoteW, kWpBtnH)) {
    wpDeleteArmUntil_ = 0;
    if (!sel) {
      showToast("请先选择一个航点", 1400);
    } else {
      openKeyboard(true, sel->id);
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  if (inRect(x, y, kWpCatX, kWpBtn2Y, kWpCatW, kWpBtnH)) {
    wpDeleteArmUntil_ = 0;
    if (!sel) {
      showToast("请先选择一个航点", 1400);
    } else {
      const uint8_t nxt = static_cast<uint8_t>((sel->category + 1u) % wp::CAT_COUNT);
      wpman::setCategory(sel->id, nxt);
      char msg[48];
      snprintf(msg, sizeof(msg), "类别：%s", wp::categoryNameCn(nxt));
      showToast(msg, 1200);
      if (wpman::isDirty()) showToast("类别已改，但 TF 保存失败（仅内存）", 2000);
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  if (inRect(x, y, kWpDelX, kWpBtn2Y, kWpDelW, kWpBtnH)) {
    if (!sel) {
      showToast("请先选择一个航点", 1400);
    } else if (inNearFuture(now, wpDeleteArmUntil_)) {
      const uint32_t id = sel->id;
      char nm[24];
      strlcpy(nm, sel->name, sizeof(nm));
      wpDeleteArmUntil_ = 0;
      wpman::remove(id);
      handleWaypointDeleted(id);
      char msg[72];
      snprintf(msg, sizeof(msg), "已删除航点 %s", nm);
      showToast(msg, 1600);
    } else {
      wpDeleteArmUntil_ = now + kTrackDeleteArmMs;
      showToast("再点一次确认删除航点", 1800);
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  if (inRect(x, y, kWpMapX, kWpBtn2Y, kWpMapW, kWpBtnH)) {
    wpDeleteArmUntil_ = 0;
    setPage(Page::MAP);
    pointerControl_ = true;
    return;
  }
  // list rows
  if (inRect(x, y, kWpListX, kWpListY, kWpListW, kWpListRows * kWpRowH)) {
    const int r = (y - kWpListY) / kWpRowH;
    const int idx = wpOffset_ + r;
    const wp::Waypoint* w = wpman::at(static_cast<size_t>(idx));
    if (w && w->id) {
      wpman::select(w->id);
      wpDeleteArmUntil_ = 0;
      dirty_ = true;
    }
    pointerControl_ = true;
    return;
  }
  // scroll buttons
  if (cnt > static_cast<size_t>(kWpListRows)) {
    if (inRect(x, y, kWpScrollX, kWpScrollUpY, kWpScrollW, kWpScrollH)) {
      if (wpOffset_ > 0) wpOffset_--;
      dirty_ = true;
      pointerControl_ = true;
      return;
    }
    if (inRect(x, y, kWpScrollX, kWpScrollDnY, kWpScrollW, kWpScrollH)) {
      if (wpOffset_ + kWpListRows < static_cast<int>(cnt)) wpOffset_++;
      dirty_ = true;
      pointerControl_ = true;
      return;
    }
  }
}

// ---- on-screen ASCII keyboard modal (rename / note) ----
void MapApp::openKeyboard(bool noteMode, uint32_t wpId) {
  const wp::Waypoint* w = wpman::findById(wpId);
  if (!w) return;
  kbNoteMode_ = noteMode;
  kbWpId_ = wpId;
  strlcpy(kbBuf_, noteMode ? w->note : w->name, sizeof(kbBuf_));
  kbOpen_ = true;
  dirty_ = true;
}

void MapApp::renderKeyboardModal() {
  // panel over the WAYPOINTS page
  canvas.fillRoundRect(4, 46, 472, 208, 10, D_CARD);
  canvas.drawRoundRect(4, 46, 472, 208, 10, C_ACCENT);
  const wp::Waypoint* w = wpman::findById(kbWpId_);
  char line[96];
  snprintf(line, sizeof(line), "%s ｜ %s", kbNoteMode_ ? "修改备注" : "修改名称", w ? w->name : "");
  textClipped(canvas, 14, 52, 450, line, D_TEXT, D_CARD, SMALL);

  // input field
  canvas.fillRoundRect(12, 72, 456, 28, 6, C_TOP);
  canvas.drawRoundRect(12, 72, 456, 28, 6, C_BLUE);
  char disp[80];
  snprintf(disp, sizeof(disp), "%s_", kbBuf_);
  const char* tp = disp;
  while (uifont::width(tp, BODY) > 430 && *tp) {
    ++tp;
    while ((*tp & 0xC0) == 0x80) ++tp;
  }
  uifont::draw(canvas, 20, 77, tp, D_TEXT, C_TOP, BODY);

  KbKey keys[44];
  const int kn = buildKbKeys(keys, 44);
  for (int i = 0; i < kn; ++i) {
    const KbKey& k = keys[i];
    const bool single = (k.action == 0) && (k.ch != 0) && (k.ch != ' ');
    uint16_t fill = C_PANEL;
    uint16_t border = C_BORDER;
    uint16_t fg = C_TEXT;
    if (k.action == 4) {
      fill = rgb565(20, 72, 68);
      border = C_ACCENT;
    } else if (k.action == 3) {
      border = C_AMBER;
    } else if (k.action == 1 || k.action == 2) {
      border = C_BLUE;
    } else if (k.label[0] && static_cast<unsigned char>(k.label[0]) >= 0x80) {
      // multi-byte label (空格) is a character key
    }
    const char* label = k.label;
    if (k.action == 0 && k.ch == ' ' && k.label[0] == ' ') label = "空格";
    drawButton(canvas, k.x, k.y, k.w, k.h, label, fill, border, fg, single ? BODY : SMALL);
  }
}

void MapApp::handleKeyboardPress(int x, int y, uint32_t now) {
  (void)now;
  KbKey keys[44];
  const int kn = buildKbKeys(keys, 44);
  for (int i = 0; i < kn; ++i) {
    const KbKey& k = keys[i];
    if (!inRect(x, y, k.x, k.y, k.w, k.h)) continue;
    if (k.action == 0) {
      const size_t cap = kbNoteMode_ ? sizeof(wp::Waypoint::note) : sizeof(wp::Waypoint::name);
      const size_t len = strlen(kbBuf_);
      if (len + 1 < cap) {
        kbBuf_[len] = k.ch;
        kbBuf_[len + 1] = '\0';
      } else {
        showToast("已达长度上限", 1000);
      }
    } else if (k.action == 1) {  // backspace (UTF-8 safe)
      size_t len = strlen(kbBuf_);
      if (len > 0) {
        --len;
        while (len > 0 && (static_cast<unsigned char>(kbBuf_[len]) & 0xC0) == 0x80) --len;
        kbBuf_[len] = '\0';
      }
    } else if (k.action == 2) {
      kbBuf_[0] = '\0';
    } else if (k.action == 3) {
      kbOpen_ = false;
    } else if (k.action == 4) {
      if (kbNoteMode_) {
        const bool ok = wpman::setNote(kbWpId_, kbBuf_);
        showToast(ok ? "备注已保存" : "备注已改，但 TF 保存失败（仅内存）", ok ? 1200 : 2000);
        kbOpen_ = false;
      } else {
        if (kbBuf_[0] == '\0') {
          showToast("名称不能为空", 1400);
        } else {
          const bool ok = wpman::rename(kbWpId_, kbBuf_);
          showToast(ok ? "名称已保存" : "名称已改，但 TF 保存失败（仅内存）", ok ? 1200 : 2000);
          kbOpen_ = false;
        }
      }
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  // tap outside keys: keep the keyboard open and ignore
  pointerControl_ = true;
}

// ===========================================================================
// Navigation control helpers
// ===========================================================================
void MapApp::startNavigationTo(uint32_t id) {
  const wp::Waypoint* w = wpman::findById(id);
  if (!w) {
    showToast("目标航点不存在", 1600);
    return;
  }
  navMgr_.setTarget(w->id, w->name, w->lat, w->lon);
  navMgr_.update(millis(), locmgr::status());
  navstore::saveTargetId(w->id);
  wpman::select(w->id);
  lastNavState_ = navMgr_.data().state;
  setPage(Page::NAV);
  dirty_ = true;
  APPLOG("[NAV] start target id=%lu name=%s lat=%.6f lon=%.6f radius=%.0fm\n", static_cast<unsigned long>(w->id),
         w->name, w->lat, w->lon, static_cast<double>(navMgr_.config().arriveRadiusM));
}

void MapApp::stopNavigation(bool clearPersisted) {
  if (clearPersisted) navstore::saveTargetId(0);
  navMgr_.clearTarget();
  lastNavState_ = navMgr_.data().state;
  APPLOG("[NAV] stop (target kept as waypoint)\n");
  dirty_ = true;
}

// ===========================================================================
// NAV page (Page::NAV): Garmin handheld style straight-line navigation
// ===========================================================================
void MapApp::renderNavPage() {
  canvas.fillScreen(D_BG);
  const nav::NavData& d = navMgr_.data();
  const bool active = navMgr_.active();
  char line[160];

  if (!active) {
    textTop(canvas, 16, 60, "直线导航", D_MUTED, D_BG, TITLE);
    textTop(canvas, 16, 98, "未在导航", D_TEXT, D_BG, BODY);
    textTop(canvas, 16, 124, "请到「航点」页选择航点并点「开始导航」", D_MUTED, D_BG, SMALL);
    drawButton(canvas, 12, kNavBtnY, 130, kNavBtnH, "航点列表", D_CARD, C_BLUE, C_TEXT, BODY);
    drawButton(canvas, 152, kNavBtnY, 110, kNavBtnH, "地图", D_CARD, C_BLUE, C_TEXT, BODY);
    return;
  }

  // ---- top: target name / FIX state / source ----
  textClipped(canvas, 14, 31, 312, d.targetName[0] ? d.targetName : "目标", D_TEXT, D_BG, TITLE);
  const char* stTxt = nav::stateName(d.state);
  uint16_t stCol = C_NAV_LINE;
  uint16_t stFill = rgb565(16, 52, 68);
  if (d.state == nav::NavState::ARRIVED) {
    stCol = C_GREEN;
    stFill = rgb565(20, 62, 56);
  } else if (d.state == nav::NavState::NO_FIX) {
    stCol = C_RED;
    stFill = rgb565(58, 30, 34);
  }
  canvas.fillRoundRect(336, 32, 134, 26, 6, stFill);
  canvas.drawRoundRect(336, 32, 134, 26, 6, stCol);
  textCenter(canvas, 336 + 67, 32 + 13, stTxt, stCol, stFill, SMALL);

  canvas.fillCircle(20, 68, 4, d.hasPosition ? C_GREEN : C_RED);
  textTop(canvas, 30, 60, d.hasPosition ? "FIX" : "NO FIX", d.hasPosition ? C_GREEN : C_RED, D_BG, SMALL);
  snprintf(line, sizeof(line), "来源 %s", locmgr::sourceName(d.source));
  textTop(canvas, 120, 60, line, D_MUTED, D_BG, SMALL);
  snprintf(line, sizeof(line), "到达半径 %u m", static_cast<unsigned>(navMgr_.config().arriveRadiusM));
  textRight(canvas, 468, 60, line, D_MUTED, D_BG, SMALL);

  // ---- middle: large direction arrow + BEARING / COURSE + basis labels ----
  const int cx = kNavArrowCx, cy = kNavArrowCy, R = kNavArrowR;
  const bool arrived = (d.state == nav::NavState::ARRIVED);
  canvas.fillCircle(cx, cy, R + 8, D_CARD);
  canvas.drawCircle(cx, cy, R + 8, D_BORDER);
  // reference tick at the top: travel direction when a course is available, otherwise north
  canvas.fillTriangle(cx - 6, cy - R - 6, cx + 6, cy - R - 6, cx, cy - R + 4, d.hasCourse ? C_NAV_LINE : C_MUTED);
  // arrow rotation: hasCourse -> bearing - course (up = travel direction); otherwise bearing (up = north)
  float arrowDeg = nav::normalizeDeg180(d.arrowRelDeg);
  uint16_t acol = C_NAV_LINE;
  const char* basisLine = "";
  uint16_t basisCol = D_MUTED;
  if (!d.hasPosition) {
    arrowDeg = 0.0f;  // greyed out, pointing up ("direction unavailable")
    acol = C_DIM;
    basisLine = "无有效定位 · 箭头置灰 (NO FIX)";
    basisCol = C_RED;
  } else if (arrived) {
    acol = C_GREEN;
    basisLine = "已到达 · ARRIVED（航点保留）";
    basisCol = C_GREEN;
  } else if (d.hasCourse) {
    acol = C_NAV_LINE;
    basisLine = "↑=运动方向 (COURSE 基准)";
    basisCol = C_MUTED;
  } else {
    acol = C_NAV_LINE;
    basisLine = "↑=北向基准（航向不可用）";
    basisCol = C_AMBER;
  }
  {
    const float a = arrowDeg * 3.14159265f / 180.0f;
    const float s = sinf(a);
    const float c = cosf(a);
    auto px = [&](float lx, float ly) { return cx + static_cast<int>(lroundf(lx * c - ly * s)); };
    auto py = [&](float lx, float ly) { return cy + static_cast<int>(lroundf(lx * s + ly * c)); };
    const float tipX = 0, tipY = -40;
    const float lX = -15, lY = 10;
    const float nX = 0, nY = -3;
    const float rX = 15, rY = 10;
    canvas.fillTriangle(px(tipX, tipY), py(tipX, tipY), px(lX, lY), py(lX, lY), px(nX, nY), py(nX, nY), acol);
    canvas.fillTriangle(px(tipX, tipY), py(tipX, tipY), px(rX, rY), py(rX, rY), px(nX, nY), py(nX, nY), acol);
    if (arrived) {
      canvas.fillCircle(cx, cy, 5, C_GREEN);
    } else if (d.hasPosition) {
      canvas.fillCircle(cx, cy, 4, C_TEXT);
    }
  }
  if (!d.hasPosition) {
    // explicit "NO FIX" marker under the greyed arrow
    canvas.fillRoundRect(cx - 30, cy + 16, 60, 16, 4, D_CARD);
    textCenter(canvas, cx, cy + 24, "NO FIX", C_RED, D_CARD, SMALL);
  }
  textCenter(canvas, cx, cy + R + 16, basisLine, basisCol, D_BG, SMALL);

  // BEARING (current -> target), independent from COURSE
  textTop(canvas, kNavBearingX, 74, "目标方位 BEARING", D_MUTED, D_BG, SMALL);
  if (d.hasPosition) {
    snprintf(line, sizeof(line), "%03.0f°", static_cast<double>(d.bearingDeg));
    textTop(canvas, kNavBearingX, 90, line, D_TEXT, D_BG, TITLE);
    textTop(canvas, kNavBearingX + 82, 95, d.bearingDir, C_NAV_LINE, D_BG, BODY);
  } else {
    textTop(canvas, kNavBearingX, 90, "—°", D_MUTED, D_BG, TITLE);
  }
  textTop(canvas, kNavBearingX, 126, "当前航向 COURSE", D_MUTED, D_BG, SMALL);
  if (d.hasCourse && d.hasPosition) {
    snprintf(line, sizeof(line), "%03.0f° %s", static_cast<double>(d.courseDeg), nav::compass8Cn(d.courseDeg));
    textTop(canvas, kNavBearingX, 143, line, D_TEXT, D_BG, BODY);
  } else {
    textTop(canvas, kNavBearingX, 143, "— 无航向", D_MUTED, D_BG, BODY);
  }
  // turn hint / basis note (y=170..186, above the data cards at 198)
  if (!d.hasPosition) {
    strlcpy(line, "航向不可用 · 不显示转向", sizeof(line));
    textClipped(canvas, kNavBearingX, 170, 226, line, D_MUTED, D_BG, SMALL);
  } else if (arrived) {
    strlcpy(line, "已到达目标 · 不显示转向", sizeof(line));
    textClipped(canvas, kNavBearingX, 170, 226, line, C_GREEN, D_BG, SMALL);
  } else if (d.hasCourse) {
    char turn[24];
    nav::turnHintCn(d.arrowRelDeg, turn, sizeof(turn));
    snprintf(line, sizeof(line), "相对航向：%s", turn);
    textClipped(canvas, kNavBearingX, 170, 226, line, C_NAV_LINE, D_BG, SMALL);
  } else {
    strlcpy(line, "北向基准 · 不显示转向", sizeof(line));
    textClipped(canvas, kNavBearingX, 170, 226, line, C_AMBER, D_BG, SMALL);
  }

  // ---- bottom cards: distance / speed / course / satellites ----
  const int cy0 = kNavCardsY, ch = kNavCardsH, cw = kNavCardW;
  auto card = [&](int x, const char* label, const char* value, uint16_t vcol) {
    drawPanel(canvas, x, cy0, cw, ch, D_CARD, D_BORDER);
    textClipped(canvas, x + 7, cy0 + 4, cw - 12, label, D_MUTED, D_CARD, SMALL);
    textClipped(canvas, x + 7, cy0 + 22, cw - 10, value, vcol, D_CARD, TITLE);
  };
  int x = kNavCardX0;
  char val[32];
  char lbl[24];
  if (d.hasPosition && d.distanceM >= 1000.0) {
    strlcpy(lbl, "距离 km", sizeof(lbl));
    snprintf(val, sizeof(val), "%.2f", d.distanceM / 1000.0);
  } else if (d.hasPosition) {
    strlcpy(lbl, "距离 m", sizeof(lbl));
    snprintf(val, sizeof(val), "%.0f", d.distanceM);
  } else {
    strlcpy(lbl, "距离", sizeof(lbl));
    strlcpy(val, "—", sizeof(val));
  }
  card(x, lbl, val, d.hasPosition ? D_TEXT : D_MUTED);
  x += cw + kNavCardGap;

  if (d.hasPosition && d.hasSpeed) {
    snprintf(val, sizeof(val), "%.1f", static_cast<double>(d.speedKmh));
  } else {
    strlcpy(val, "—", sizeof(val));
  }
  card(x, "速度 km/h", val, (d.hasPosition && d.hasSpeed) ? D_TEXT : D_MUTED);
  x += cw + kNavCardGap;

  if (d.hasPosition && d.hasCourse) {
    snprintf(lbl, sizeof(lbl), "航向 %s", nav::compass8Cn(d.courseDeg));
    snprintf(val, sizeof(val), "%.0f°", static_cast<double>(d.courseDeg));
  } else {
    strlcpy(lbl, "当前航向", sizeof(lbl));
    strlcpy(val, "—", sizeof(val));
  }
  card(x, lbl, val, (d.hasPosition && d.hasCourse) ? D_TEXT : D_MUTED);
  x += cw + kNavCardGap;

  if (d.hasPosition && d.hasSatellites) {
    snprintf(val, sizeof(val), "%u", static_cast<unsigned>(d.satellites));
  } else {
    strlcpy(val, "—", sizeof(val));
  }
  card(x, "卫星数", val, (d.hasPosition && d.hasSatellites) ? D_TEXT : D_MUTED);

  // ---- buttons ----
  drawButton(canvas, 12, kNavBtnY, 110, kNavBtnH, "地图", D_CARD, C_BLUE, C_TEXT, BODY);
  drawButton(canvas, 132, kNavBtnY, 128, kNavBtnH, "退出导航", D_CARD, C_AMBER, C_TEXT, BODY);
  snprintf(line, sizeof(line), "到达半径 %u m", static_cast<unsigned>(navMgr_.config().arriveRadiusM));
  drawButton(canvas, 272, kNavBtnY, 190, kNavBtnH, line, D_CARD, C_ACCENT, C_TEXT, BODY);
}

void MapApp::handleNavPress(int x, int y, uint32_t now) {
  (void)now;
  if (inRect(x, y, 12, kNavBtnY, 110, kNavBtnH)) {
    setPage(Page::MAP);
    pointerControl_ = true;
    return;
  }
  if (inRect(x, y, 132, kNavBtnY, 128, kNavBtnH)) {
    if (navMgr_.active()) {
      stopNavigation(true);
      showToast("已退出导航（航点保留）", 1600);
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  if (inRect(x, y, 272, kNavBtnY, 190, kNavBtnH)) {
    // cycle arrival radius 30 -> 50 -> 100 -> 30 m (persisted in NVS nav_rad)
    const uint8_t cur = navstore::loadRadiusSel();
    const uint8_t nxt = navstore::nextRadiusSel(cur);
    navstore::saveRadiusSel(nxt);
    navMgr_.setArriveRadiusM(navstore::radiusFromSel(nxt));
    char msg[48];
    snprintf(msg, sizeof(msg), "到达半径 %u m", static_cast<unsigned>(navstore::radiusFromSel(nxt)));
    showToast(msg, 1200);
    APPLOG("[NAV] arrival radius -> %u m\n", static_cast<unsigned>(navstore::radiusFromSel(nxt)));
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
}
