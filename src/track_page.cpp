#include "map_app.h"

#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app_log.h"
#include "track_manager.h"
#include "ui_draw.h"
#include "ui_font.h"

namespace {

using namespace mapcfg;
using namespace uidraw;
using uifont::BODY;
using uifont::SMALL;
using uifont::TITLE;

bool inRect(int x, int y, int rx, int ry, int rw, int rh) {
  return x >= rx && x < rx + rw && y >= ry && y < ry + rh;
}

void fmtDur(uint32_t sec, char* out, size_t n) {
  snprintf(out, n, "%02lu:%02lu:%02lu", static_cast<unsigned long>(sec / 3600u),
           static_cast<unsigned long>((sec / 60u) % 60u), static_cast<unsigned long>(sec % 60u));
}

void fmtKm(double meters, char* out, size_t n) {
  const double km = meters / 1000.0;
  if (km >= 100.0) {
    snprintf(out, n, "%.1f", km);
  } else if (km >= 1.0) {
    snprintf(out, n, "%.2f", km);
  } else {
    snprintf(out, n, "%.3f", km);
  }
}

bool inNearFuture(uint32_t now, uint32_t until) {
  return until != 0 && static_cast<int32_t>(until - now) > 0;
}

}  // namespace

// ===========================================================================
// TRACKS page (Page::TRACKS): GPX recorder controls + history list
// ===========================================================================
void MapApp::renderTracksPage() {
  canvas.fillScreen(C_BG);
  const trackmgr::Status ts = trackmgr::status();
  const uint32_t now = millis();
  char line[220];

  // -------- recorder card --------
  drawPanel(canvas, kTrkCardX, kTrkCardY, kTrkCardW, kTrkCardH, D_CARD, D_BORDER);
  uint16_t stCol = C_MUTED;
  uint16_t stFill = D_CARD_ALT;
  const char* stCn = "空闲";
  switch (ts.state) {
    case trackmgr::State::RECORDING:
      stCol = C_GREEN;
      stFill = rgb565(20, 62, 56);
      stCn = "记录中";
      break;
    case trackmgr::State::PAUSED:
      stCol = C_AMBER;
      stFill = rgb565(66, 52, 24);
      stCn = "已暂停";
      break;
    case trackmgr::State::SAVING:
      stCol = C_BLUE;
      stFill = rgb565(24, 44, 70);
      stCn = "保存中";
      break;
    case trackmgr::State::SAVED:
      stCol = C_ACCENT;
      stFill = rgb565(20, 58, 64);
      stCn = "已保存";
      break;
    case trackmgr::State::ERROR:
      stCol = C_RED;
      stFill = rgb565(70, 30, 34);
      stCn = "错误";
      break;
    default:
      break;
  }
  canvas.fillRoundRect(kTrkBadgeX, kTrkBadgeY, kTrkBadgeW, kTrkBadgeH, 6, stFill);
  canvas.drawRoundRect(kTrkBadgeX, kTrkBadgeY, kTrkBadgeW, kTrkBadgeH, 6, stCol);
  textCenter(canvas, kTrkBadgeX + kTrkBadgeW / 2, kTrkBadgeY + kTrkBadgeH / 2, trackmgr::stateName(ts.state),
             stCol, stFill, SMALL);

  if (ts.file[0]) {
    snprintf(line, sizeof(line), "%s  %s", ts.file, stCn);
  } else {
    strlcpy(line, stCn, sizeof(line));
  }
  textClipped(canvas, kTrkFileX, kTrkFileY, 330, line, ts.file[0] ? D_TEXT : D_MUTED, D_CARD, SMALL);

  if (ts.state == trackmgr::State::ERROR) {
    textClipped(canvas, kTrkBadgeX, kTrkStatY, kTrkCardW - 24, ts.error[0] ? ts.error : "错误", C_RED, D_CARD, SMALL);
  } else {
    char dur[16];
    char km[16];
    fmtDur(ts.elapsedMs / 1000u, dur, sizeof(dur));
    fmtKm(ts.distanceM, km, sizeof(km));
    snprintf(line, sizeof(line), "时长 %s ｜ 距离 %s km ｜ 点 %u", dur, km, static_cast<unsigned>(ts.points));
    textClipped(canvas, kTrkBadgeX, kTrkStatY, kTrkCardW - 24, line, D_TEXT, D_CARD, SMALL);
  }

  // -------- control buttons: start/resume, pause, stop, discard --------
  const bool canStart = (ts.state == trackmgr::State::IDLE || ts.state == trackmgr::State::SAVED ||
                         ts.state == trackmgr::State::ERROR);
  const bool paused = (ts.state == trackmgr::State::PAUSED);
  const bool btnStartOn = canStart || paused;
  drawButton(canvas, kTrkBtnStartX, kTrkBtnY, kTrkBtnStartW, kTrkBtnH,
             paused ? "继续" : (ts.state == trackmgr::State::RECORDING ? "记录中" : "开始"),
             btnStartOn ? rgb565(20, 72, 68) : C_PANEL_ALT, btnStartOn ? C_ACCENT : C_BORDER,
             btnStartOn ? C_TEXT : C_DIM, BODY);

  const bool btnPauseOn = (ts.state == trackmgr::State::RECORDING);
  drawButton(canvas, kTrkBtnPauseX, kTrkBtnY, kTrkBtnPauseW, kTrkBtnH, "暂停", btnPauseOn ? C_PANEL : C_PANEL_ALT,
             btnPauseOn ? C_AMBER : C_BORDER, btnPauseOn ? C_TEXT : C_DIM, BODY);

  const bool btnStopOn = (ts.state == trackmgr::State::RECORDING || ts.state == trackmgr::State::PAUSED);
  drawButton(canvas, kTrkBtnStopX, kTrkBtnY, kTrkBtnStopW, kTrkBtnH, "停止", btnStopOn ? C_PANEL : C_PANEL_ALT,
             btnStopOn ? C_BLUE : C_BORDER, btnStopOn ? C_TEXT : C_DIM, BODY);

  const bool discardArmed = inNearFuture(now, trackDiscardArmUntil_);
  const bool btnDiscardOn = (ts.state != trackmgr::State::SAVING);
  const char* discardLabel = (ts.state == trackmgr::State::SAVED) ? "清除"
                             : discardArmed                      ? "确认丢弃"
                                                                 : "丢弃";
  drawButton(canvas, kTrkBtnDiscardX, kTrkBtnY, kTrkBtnDiscardW, kTrkBtnH, discardLabel,
             discardArmed ? rgb565(80, 36, 36) : (btnDiscardOn ? C_PANEL : C_PANEL_ALT),
             discardArmed ? C_RED : (btnDiscardOn ? C_AMBER : C_BORDER), btnDiscardOn ? C_TEXT : C_DIM, BODY);

  // -------- history header --------
  const int total = trackmgr::historyTotal();
  const int shown = trackmgr::historyCount();
  const int partial = trackmgr::partialCount();
  if (!tf::mounted()) {
    strlcpy(line, "TF 卡未挂载：历史轨迹不可用，正式记录已禁用", sizeof(line));
  } else if (partial > 0) {
    snprintf(line, sizeof(line), "历史轨迹 /tracks ｜ 共 %d 个 ｜ 未完成 %d 个(.part)", total, partial);
  } else {
    snprintf(line, sizeof(line), "历史轨迹 /tracks ｜ 共 %d 个（点击行选择）", total);
  }
  textClipped(canvas, 14, kTrkHistHeadY, 454, line, (partial > 0 || !tf::mounted()) ? C_AMBER : D_MUTED, C_BG, SMALL);

  const int sel = trackmgr::selectedHistory();
  const bool histArmed = inNearFuture(now, trackDeleteArmUntil_);

  // -------- history list or detail panel --------
  if (trackDetailOpen_ && sel >= 0 && sel < shown) {
    const trackmgr::HistEntry* he = trackmgr::historyEntry(sel);
    if (!he || !he->statsOk) {
      textClipped(canvas, 16, kTrkListY + 4, 448, "读取该 GPX 失败", C_RED, C_BG, SMALL);
    } else {
      const track::TrackStats& s = he->stats;
      int yy = 0, mm = 0, dd = 0;
      bool hasDate = false;
      if (strlen(he->name) >= 8) {
        char db[9] = "";
        memcpy(db, he->name, 8);
        db[8] = '\0';
        yy = atoi(db);
        mm = atoi(db + 4);
        dd = atoi(db + 6);
        hasDate = true;
      } else {
        (void)yy;
      }
      char dur[16], mov[16], km[16];
      fmtDur(s.durationSec, dur, sizeof(dur));
      fmtDur(s.movingSec, mov, sizeof(mov));
      fmtKm(s.distanceM, km, sizeof(km));
      char dateStr[16] = "----------";
      if (hasDate) snprintf(dateStr, sizeof(dateStr), "%04d-%02d-%02d", yy, mm, dd);
      int y = kTrkListY + 2;
      snprintf(line, sizeof(line), "文件 %s   日期 %s", he->name, dateStr);
      textClipped(canvas, 16, y, 448, line, D_TEXT, C_BG, SMALL);
      y += 19;
      snprintf(line, sizeof(line), "时长 %s   移动 %s   点数 %lu", dur, mov, static_cast<unsigned long>(s.points));
      textClipped(canvas, 16, y, 448, line, D_TEXT, C_BG, SMALL);
      y += 19;
      snprintf(line, sizeof(line), "距离 %s km   均速 %.1f km/h   最大 %.1f km/h", km, static_cast<double>(s.avgKmh),
               static_cast<double>(s.maxKmh));
      textClipped(canvas, 16, y, 448, line, D_TEXT, C_BG, SMALL);
      y += 19;
      if (s.hasEle) {
        snprintf(line, sizeof(line), "海拔 %.1f ~ %.1f m   分段 %lu   过滤异常 %lu", static_cast<double>(s.minEle),
                 static_cast<double>(s.maxEle), static_cast<unsigned long>(s.segments),
                 static_cast<unsigned long>(s.outliers));
      } else {
        snprintf(line, sizeof(line), "海拔 无数据（GPX 未含 ele）   分段 %lu   过滤异常 %lu",
                 static_cast<unsigned long>(s.segments), static_cast<unsigned long>(s.outliers));
      }
      textClipped(canvas, 16, y, 448, line, D_MUTED, C_BG, SMALL);
    }
  } else {
    for (int r = 0; r < kTrkListRows; ++r) {
      const int ry = kTrkListY + r * kTrkListRowH;
      const uint16_t rowBg = (r & 1) != 0 ? C_PANEL_ALT : C_PANEL;
      const bool selected = (sel == r);
      canvas.fillRect(10, ry, 460, kTrkListRowH - 1, selected ? rgb565(28, 56, 66) : rowBg);
      if (selected) canvas.drawRect(10, ry, 460, kTrkListRowH - 1, C_ACCENT);
      if (r < shown) {
        const trackmgr::HistEntry* he = trackmgr::historyEntry(r);
        if (!he) continue;
        char dateFull[12] = "----------";
        char dateShort[8] = "-----";
        if (strlen(he->name) >= 8) {
          snprintf(dateFull, sizeof(dateFull), "%.4s-%.2s-%.2s", he->name, he->name + 4, he->name + 6);
          snprintf(dateShort, sizeof(dateShort), "%.2s-%.2s", he->name + 4, he->name + 6);
        }
        char dur[16] = "--:--:--";
        char km[16] = "—";
        unsigned long pts = 0;
        if (he->statsOk) {
          fmtDur(he->stats.durationSec, dur, sizeof(dur));
          fmtKm(he->stats.distanceM, km, sizeof(km));
          pts = static_cast<unsigned long>(he->stats.points);
        }
        const uint16_t rowTextBg = selected ? rgb565(28, 56, 66) : rowBg;
        snprintf(line, sizeof(line), "%s %s %s %s km %lu点", he->name, dateFull, dur, km, pts);
        if (uifont::width(line, SMALL) > 446) {
          snprintf(line, sizeof(line), "%s %s %s %s km %lu点", he->name, dateShort, dur, km, pts);
        }
        textClipped(canvas, 16, ry + 2, 446, line, selected ? C_TEXT : D_TEXT, rowTextBg, SMALL);
      } else if (r == 0) {
        strlcpy(line, tf::mounted() ? "暂无历史轨迹（/tracks 为空）" : "TF 卡未挂载", sizeof(line));
        textClipped(canvas, 16, ry + 2, 446, line, D_DIM, rowBg, SMALL);
      }
    }
  }

  // -------- detail / hint line --------
  if (sel >= 0 && sel < shown) {
    const trackmgr::HistEntry* he = trackmgr::historyEntry(sel);
    snprintf(line, sizeof(line), "已选 %s ｜ 紫色=历史轨迹 橙色=当前记录", he ? he->name : "");
    textClipped(canvas, 14, kTrkLineY, 452, line, C_TRACK_HIST, C_BG, SMALL);
  } else {
    strlcpy(line, "点列表行选择历史轨迹；橙色=当前轨迹（MAP 页实时绘制）", sizeof(line));
    textClipped(canvas, 14, kTrkLineY, 452, line, D_MUTED, C_BG, SMALL);
  }

  // -------- history action buttons: show/hide, fit, detail, delete, map --------
  const bool actOn = (sel >= 0 && sel < shown);
  const char* labels[5] = {trackmgr::historyVisible() ? "隐藏" : "显示", "适配", trackDetailOpen_ ? "列表" : "详情",
                           histArmed ? "确认删" : "删除", "地图"};
  for (int i = 0; i < 5; ++i) {
    const int bx = kTrkActX0 + i * (kTrkActW + kTrkActGap);
    const bool enabled = (i == 4) || actOn || (i == 2 && trackDetailOpen_);
    uint16_t fill = enabled ? C_PANEL : C_PANEL_ALT;
    uint16_t border = enabled ? C_BLUE : C_BORDER;
    uint16_t fg = enabled ? C_TEXT : C_DIM;
    if (i == 0) {
      border = enabled ? C_TRACK_HIST : C_BORDER;
    } else if (i == 2) {
      border = enabled ? C_ACCENT : C_BORDER;
      if (trackDetailOpen_) fill = rgb565(20, 72, 68);
    } else if (i == 3) {
      border = histArmed ? C_RED : (enabled ? C_AMBER : C_BORDER);
      if (histArmed) fill = rgb565(80, 36, 36);
    }
    drawButton(canvas, bx, kTrkActY, kTrkActW, kTrkActH, labels[i], fill, border, fg, SMALL);
  }
}

void MapApp::handleTracksPress(int x, int y, uint32_t now) {
  const trackmgr::Status ts = trackmgr::status();

  // start / resume
  if (inRect(x, y, kTrkBtnStartX, kTrkBtnY, kTrkBtnStartW, kTrkBtnH)) {
    trackDiscardArmUntil_ = 0;
    trackDeleteArmUntil_ = 0;
    if (ts.state == trackmgr::State::PAUSED) {
      trackmgr::resume(now);
      showToast("已继续记录（新分段）", 1400);
    } else if (ts.state == trackmgr::State::IDLE || ts.state == trackmgr::State::SAVED ||
               ts.state == trackmgr::State::ERROR) {
      trackmgr::start(now);
      const trackmgr::Status ns = trackmgr::status();
      if (ns.state == trackmgr::State::ERROR) {
        showToast(ns.error[0] ? ns.error : "无法开始记录", 2200);
      } else {
        showToast("开始记录轨迹", 1400);
      }
    } else if (ts.state == trackmgr::State::RECORDING) {
      showToast("正在记录中", 1000);
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  // pause
  if (inRect(x, y, kTrkBtnPauseX, kTrkBtnY, kTrkBtnPauseW, kTrkBtnH)) {
    trackDiscardArmUntil_ = 0;
    if (ts.state == trackmgr::State::RECORDING) {
      trackmgr::pause(now);
      showToast("已暂停（暂停期间不写点）", 1400);
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  // stop -> save
  if (inRect(x, y, kTrkBtnStopX, kTrkBtnY, kTrkBtnStopW, kTrkBtnH)) {
    trackDiscardArmUntil_ = 0;
    if (ts.state == trackmgr::State::RECORDING || ts.state == trackmgr::State::PAUSED) {
      trackmgr::stop(now);
      showToast("正在保存 GPX…", 1200);
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  // discard / clear (second tap confirms)
  if (inRect(x, y, kTrkBtnDiscardX, kTrkBtnY, kTrkBtnDiscardW, kTrkBtnH)) {
    if (ts.state == trackmgr::State::IDLE) {
      showToast("当前没有轨迹", 1200);
    } else if (inNearFuture(now, trackDiscardArmUntil_)) {
      const bool wasSaved = (ts.state == trackmgr::State::SAVED);
      trackmgr::discard();
      trackDiscardArmUntil_ = 0;
      showToast(wasSaved ? "已清除当前轨迹显示（已保存文件保留）" : "已丢弃未保存的轨迹", 1800);
    } else if (ts.state == trackmgr::State::SAVING) {
      showToast("正在保存，请稍候", 1000);
    } else {
      trackDiscardArmUntil_ = now + kTrackDiscardArmMs;
      showToast(ts.state == trackmgr::State::SAVED ? "再点一次清除当前轨迹显示（文件保留）"
                                                   : "再点一次确认丢弃（临时文件将删除）",
                2400);
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }

  // history rows
  if (inRect(x, y, 10, kTrkListY, 460, kTrkListRows * kTrkListRowH)) {
    trackDeleteArmUntil_ = 0;
    if (trackDetailOpen_) {
      trackDetailOpen_ = false;
      dirty_ = true;
      pointerControl_ = true;
      return;
    }
    const int r = (y - kTrkListY) / kTrkListRowH;
    if (r >= 0 && r < trackmgr::historyCount()) {
      if (!tf::mounted()) {
        showToast("TF 卡未挂载", 1500);
      } else if (trackmgr::selectHistory(r)) {
        showToast("已加载轨迹，回地图查看或点「适配」", 1800);
      } else {
        showToast("轨迹文件读取失败", 1800);
      }
    } else if (r == 0) {
      showToast("暂无历史轨迹", 1200);
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }

  // history action buttons
  for (int i = 0; i < 5; ++i) {
    const int bx = kTrkActX0 + i * (kTrkActW + kTrkActGap);
    if (!inRect(x, y, bx, kTrkActY, kTrkActW, kTrkActH)) continue;
    const int sel = trackmgr::selectedHistory();
    const int shown = trackmgr::historyCount();
    const bool actOn = (sel >= 0 && sel < shown);
    if (i == 0) {
      trackDeleteArmUntil_ = 0;
      if (!actOn) {
        showToast("请先选择历史轨迹", 1400);
      } else {
        trackmgr::toggleHistoryVisible();
        showToast(trackmgr::historyVisible() ? "显示历史轨迹（紫色）" : "隐藏历史轨迹", 1200);
        dirty_ = true;
      }
    } else if (i == 1) {
      trackDeleteArmUntil_ = 0;
      if (actOn) {
        fitToTrack(true, now);
      } else if (trackmgr::currentPointCount() > 0) {
        fitToTrack(false, now);
      } else {
        showToast("请先选择历史轨迹", 1400);
      }
    } else if (i == 2) {
      trackDeleteArmUntil_ = 0;
      if (!actOn) {
        showToast("请先选择历史轨迹", 1400);
      } else {
        trackDetailOpen_ = !trackDetailOpen_;
        dirty_ = true;
      }
    } else if (i == 3) {
      if (!actOn) {
        showToast("请先选择历史轨迹", 1400);
      } else if (inNearFuture(now, trackDeleteArmUntil_)) {
        const trackmgr::HistEntry* he = trackmgr::historyEntry(sel);
        char nm[28];
        strlcpy(nm, he ? he->name : "", sizeof(nm));
        if (trackmgr::deleteHistory(sel)) {
          char msg[64];
          snprintf(msg, sizeof(msg), "已删除 %s", nm);
          showToast(msg, 1800);
        } else {
          showToast("删除失败（文件只读或卡异常）", 1800);
        }
        trackDeleteArmUntil_ = 0;
        trackDetailOpen_ = false;
      } else {
        trackDeleteArmUntil_ = now + kTrackDeleteArmMs;
        showToast("再点一次确认删除历史轨迹", 2000);
      }
      dirty_ = true;
    } else {
      trackDeleteArmUntil_ = 0;
      setPage(Page::MAP);
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
}

// ===========================================================================
// FIT TO TRACK: compute bounds -> pick the largest zoom where the track fits
// the visible map viewport -> center on the world-pixel midpoint -> MAP page.
// The GPX file itself is never modified.
// ===========================================================================
bool MapApp::trackBounds(bool useHistory, double& west, double& south, double& east, double& north) {
  if (useHistory) return trackmgr::selectedBounds(west, south, east, north);
  return trackmgr::currentBounds(west, south, east, north);
}

bool MapApp::fitToTrack(bool useHistory, uint32_t now) {
  double west = 0.0, south = 0.0, east = 0.0, north = 0.0;
  if (!trackBounds(useHistory, west, south, east, north)) {
    showToast(useHistory ? "请先选择历史轨迹" : "当前没有轨迹", 1500);
    return false;
  }
  const double margin = 24.0;
  const double viewW = static_cast<double>(kScreenW) - 2.0 * margin;
  const double viewH = static_cast<double>(kMapViewBottom - kMapViewTop) - 2.0 * margin;
  const int zMin = pack.loaded ? pack.zoomMin : 8;
  const int zMax = pack.loaded ? pack.zoomMax : 16;
  int bestZ = zMin;
  for (int z = zMax; z >= zMin; --z) {
    const double w = fabs(mapmath::lonToWorldX(east, z) - mapmath::lonToWorldX(west, z));
    const double h = fabs(mapmath::latToWorldY(south, z) - mapmath::latToWorldY(north, z));
    if (w <= viewW && h <= viewH) {
      bestZ = z;
      break;
    }
  }
  double wx0 = 0.0, wx1 = 0.0, wy0 = 0.0, wy1 = 0.0;
  if (!mapmath::lonLatToWorldPixel(west, south, bestZ, wx0, wy0) ||
      !mapmath::lonLatToWorldPixel(east, north, bestZ, wx1, wy1)) {
    return false;
  }
  double lon = 0.0, lat = 0.0;
  if (!mapmath::worldPixelToLonLat((wx0 + wx1) * 0.5, (wy0 + wy1) * 0.5, bestZ, lon, lat)) return false;
  centerLon_ = lon;
  centerLat_ = lat;
  zoom_ = bestZ;
  clampView();
  page_ = Page::MAP;
  dirty_ = true;
  viewDirty_ = true;
  lastViewChangeMs_ = now;
  showToast("已适配轨迹视图", 1400);
  APPLOG("[TRK] fit %s bounds=%.6f,%.6f..%.6f,%.6f zoom=%d center=%.6f,%.6f\n",
         useHistory ? "history" : "current", west, south, east, north, bestZ, centerLon_, centerLat_);
  return true;
}
