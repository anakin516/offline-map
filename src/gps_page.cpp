#include "map_app.h"

#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "gps_input.h"
#include "gps_pps.h"
#include "location_manager.h"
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

const char* courseDir(float deg) {
  static const char* kDirs[8] = {"北", "东北", "东", "东南", "南", "西南", "西", "西北"};
  int idx = static_cast<int>((deg + 22.5f) / 45.0f);
  idx &= 7;
  return kDirs[idx];
}

void formatUtcTime(uint32_t epoch, char* out, size_t n) {
  const time_t t = static_cast<time_t>(epoch);
  struct tm tmv;
  gmtime_r(&t, &tmv);
  snprintf(out, n, "%02d:%02d:%02d", tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
}

void formatUtcDate(uint32_t epoch, char* out, size_t n) {
  const time_t t = static_cast<time_t>(epoch);
  struct tm tmv;
  gmtime_r(&t, &tmv);
  snprintf(out, n, "%04d-%02d-%02d", tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday);
}

}  // namespace

// ===========================================================================
// GPS dashboard (Page::GPS)
// ===========================================================================
void MapApp::renderGpsPage() {
  canvas.fillScreen(D_BG);
  const locmgr::Status ls = locmgr::status();
  const locmgr::LocationData& cur = ls.current;
  const bool fixOk = ls.inputEnabled && ls.fixState == locmgr::FixState::FIX;
  const bool havePos = ls.inputEnabled && ls.fixState != locmgr::FixState::NO_FIX;
  const uint16_t vcol = fixOk ? D_TEXT : D_MUTED;
  char line[192];
  char val[64];

  // -------- Row 1: status badge / source badge / mode / map --------
  const char* stText = locmgr::statusText();
  uint16_t stCol = C_MUTED;
  uint16_t stFill = D_CARD_ALT;
  if (!ls.inputEnabled) {
    stText = "定位关闭";
    stCol = C_AMBER;
  } else if (ls.fixState == locmgr::FixState::FIX) {
    stCol = (ls.source == locmgr::LocationSource::SIM) ? C_AMBER : C_GREEN;
    stFill = rgb565(20, 62, 56);
  } else if (ls.fixState == locmgr::FixState::STALE) {
    stCol = C_AMBER;
    stFill = rgb565(66, 52, 24);
  } else {
    stCol = C_RED;
    stFill = rgb565(58, 30, 34);
  }
  canvas.fillRoundRect(kDashStatX, kDashRow1Y, kDashStatW, kDashRow1H, 7, stFill);
  canvas.drawRoundRect(kDashStatX, kDashRow1Y, kDashStatW, kDashRow1H, 7, stCol);
  textCenter(canvas, kDashStatX + kDashStatW / 2, kDashRow1Y + kDashRow1H / 2, stText, stCol, stFill, SMALL);

  uint16_t srcCol = C_DIM;
  if (ls.source == locmgr::LocationSource::PHONE) {
    srcCol = C_ACCENT;
  } else if (ls.source == locmgr::LocationSource::GNSS) {
    srcCol = C_BLUE;
  } else if (ls.source == locmgr::LocationSource::SIM) {
    srcCol = C_AMBER;
  }
  canvas.fillRoundRect(kDashSrcX, kDashRow1Y, kDashSrcW, kDashRow1H, 7, D_CARD);
  canvas.drawRoundRect(kDashSrcX, kDashRow1Y, kDashSrcW, kDashRow1H, 7, D_BORDER);
  if (ls.source == locmgr::LocationSource::NONE) {
    strlcpy(line, "来源 —", sizeof(line));
  } else {
    snprintf(line, sizeof(line), "来源 %s", locmgr::sourceName(ls.source));
  }
  textCenter(canvas, kDashSrcX + kDashSrcW / 2, kDashRow1Y + kDashRow1H / 2, line, srcCol, D_CARD, SMALL);

  static const char* kModeLabels[3] = {"手机", "GNSS", "自动"};
  for (int i = 0; i < 3; ++i) {
    const int bx = kDashModeX + i * (kDashModeW + kDashModeGap);
    const bool active = ls.inputEnabled && static_cast<int>(ls.mode) == i;
    drawButton(canvas, bx, kDashRow1Y, kDashModeW, kDashRow1H, kModeLabels[i],
               active ? rgb565(20, 72, 68) : D_CARD, active ? C_ACCENT : D_BORDER,
               active ? C_TEXT : D_MUTED, SMALL);
  }
  drawButton(canvas, kDashMapX, kDashRow1Y, kDashMapW, kDashRow1H, "地图", D_CARD, C_BLUE, C_TEXT, SMALL);

  // -------- Row 2: coordinates card + GPS UTC card --------
  drawPanel(canvas, kDashCoordX, kDashCoordY, kDashCoordW, kDashCoordH, D_CARD, D_BORDER);
  textTop(canvas, kDashCoordX + 10, kDashCoordY + 9, "纬度", D_MUTED, D_CARD, SMALL);
  textTop(canvas, kDashCoordX + 10, kDashCoordY + 42, "经度", D_MUTED, D_CARD, SMALL);
  if (havePos) {
    snprintf(val, sizeof(val), "%.6f°%c", fabs(cur.latitude), cur.latitude >= 0 ? 'N' : 'S');
  } else {
    strlcpy(val, "—", sizeof(val));
  }
  textClipped(canvas, kDashCoordX + 54, kDashCoordY + 4, kDashCoordW - 62, val, vcol, D_CARD, TITLE);
  if (havePos) {
    snprintf(val, sizeof(val), "%.6f°%c", fabs(cur.longitude), cur.longitude >= 0 ? 'E' : 'W');
  } else {
    strlcpy(val, "—", sizeof(val));
  }
  textClipped(canvas, kDashCoordX + 54, kDashCoordY + 36, kDashCoordW - 62, val, vcol, D_CARD, TITLE);

  drawPanel(canvas, kDashUtcX, kDashUtcY, kDashUtcW, kDashUtcH, D_CARD, D_BORDER);
  textTop(canvas, kDashUtcX + 10, kDashUtcY + 3, "GPS UTC", D_MUTED, D_CARD, SMALL);
  const bool haveUtc = havePos && cur.hasUtc && cur.utcEpoch > 0;
  if (haveUtc) {
    formatUtcTime(cur.utcEpoch, val, sizeof(val));
  } else {
    strlcpy(val, "--:--:--", sizeof(val));
  }
  textClipped(canvas, kDashUtcX + 10, kDashUtcY + 19, kDashUtcW - 16, val, haveUtc ? vcol : D_MUTED, D_CARD, TITLE);
  if (haveUtc) {
    formatUtcDate(cur.utcEpoch, val, sizeof(val));
  } else {
    strlcpy(val, "----/--/--", sizeof(val));
  }
  textClipped(canvas, kDashUtcX + 10, kDashUtcY + 47, kDashUtcW - 16, val, D_MUTED, D_CARD, SMALL);

  // -------- Row 3: five data cards --------
  const int cy = kDashRow3Y;
  const int cw = kDashCardW;
  const int ch = kDashRow3H;
  auto card = [&](int x, const char* label, const char* value, uint16_t valueCol) {
    drawPanel(canvas, x, cy, cw, ch, D_CARD, D_BORDER);
    textClipped(canvas, x + 7, cy + 4, cw - 12, label, D_MUTED, D_CARD, SMALL);
    textClipped(canvas, x + 7, cy + 22, cw - 10, value, valueCol, D_CARD, TITLE);
  };
  int cx = kDashCardX0;

  // speed
  if (havePos && cur.hasSpeed) {
    snprintf(val, sizeof(val), "%.1f", static_cast<double>(cur.speedKmh));
  } else {
    strlcpy(val, "—", sizeof(val));
  }
  card(cx, "速度 km/h", val, vcol);
  cx += cw + kDashCardGap;

  // course (degrees + 8-point direction)
  char clabel[32] = "航向";
  if (havePos && cur.hasCourse) {
    snprintf(clabel, sizeof(clabel), "航向 %s", courseDir(cur.courseDeg));
    snprintf(val, sizeof(val), "%.0f°", static_cast<double>(cur.courseDeg));
  } else {
    strlcpy(val, "—", sizeof(val));
  }
  card(cx, clabel, val, vcol);
  cx += cw + kDashCardGap;

  // altitude
  if (havePos && cur.hasAltitude) {
    snprintf(val, sizeof(val), "%.0f", static_cast<double>(cur.altitudeM));
  } else {
    strlcpy(val, "—", sizeof(val));
  }
  card(cx, "海拔 m", val, vcol);
  cx += cw + kDashCardGap;

  // satellites (PHONE: unavailable -> "—", never 0)
  if (havePos && cur.hasSatellites) {
    snprintf(val, sizeof(val), "%u", static_cast<unsigned>(cur.satellites));
  } else {
    strlcpy(val, "—", sizeof(val));
  }
  card(cx, "卫星数", val, vcol);
  cx += cw + kDashCardGap;

  // HDOP (PHONE: unavailable -> "—", never 0)
  if (havePos && cur.hasHdop) {
    snprintf(val, sizeof(val), "%.1f", static_cast<double>(cur.hdop));
  } else {
    strlcpy(val, "—", sizeof(val));
  }
  card(cx, "HDOP", val, vcol);

  // -------- Row 4: external GNSS / PPS card (independent of fix state) --------
  const pps::Status ps = pps::status();
  drawPanel(canvas, kDashPpsX, kDashPpsY, kDashPpsW, kDashPpsH, D_CARD, D_BORDER);
  char p1[128];
  char p2[192];
  uint16_t pcol = D_MUTED;
  switch (ps.state) {
    case pps::State::PPS_LOCKED:
      snprintf(p1, sizeof(p1), "外置 GNSS PPS：已锁定 · 脉冲 %lu · 同步 %lu 次",
               static_cast<unsigned long>(ps.pulseCount), static_cast<unsigned long>(ps.syncCount));
      pcol = C_GREEN;
      break;
    case pps::State::PPS_UNLOCKED:
      snprintf(p1, sizeof(p1), "外置 GNSS PPS：未锁定 · 脉冲 %lu", static_cast<unsigned long>(ps.pulseCount));
      pcol = C_AMBER;
      break;
    case pps::State::PPS_NOT_DETECTED:
      snprintf(p1, sizeof(p1), "外置 GNSS PPS：未检测到 · 脉冲 %lu · 空闲 %s",
               static_cast<unsigned long>(ps.pulseCount), ps.idleHigh ? "高" : "低");
      pcol = D_MUTED;
      break;
    default:
      strlcpy(p1, "外置 GNSS PPS：已关闭（编译期）", sizeof(p1));
      pcol = D_MUTED;
      break;
  }
  textClipped(canvas, kDashPpsX + 10, kDashPpsY + 4, kDashPpsW - 20, p1, pcol, D_CARD, SMALL);

  const bool phoneSel = ls.inputEnabled && ls.source == locmgr::LocationSource::PHONE;
  const bool simSel = ls.inputEnabled && ls.source == locmgr::LocationSource::SIM;
  if (ps.state == pps::State::PPS_OFF) {
    strlcpy(p2, "PPS 编译开关 PPS_ENABLE=0；不影响定位", sizeof(p2));
  } else if (phoneSel) {
    // Phone (BLE) location never inherits PPS state or sync status.
    strlcpy(p2, "手机定位不继承 PPS；PPS 仅用于外置 GNSS 模块对时", sizeof(p2));
  } else if (simSel) {
    strlcpy(p2, "模拟定位不使用 PPS；上行为外置 GNSS 模块独立状态", sizeof(p2));
  } else if (ps.state == pps::State::PPS_LOCKED) {
    if (ls.fixState == locmgr::FixState::NO_FIX) {
      // PPS valid != fix valid: they are judged separately.
      strlcpy(p2, "PPS 已锁定 但当前无有效定位（PPS 与定位独立判定）", sizeof(p2));
    } else if (ps.timeSynced && ps.lastSyncUtc[0]) {
      const char* tpart = (strlen(ps.lastSyncUtc) >= 19) ? (ps.lastSyncUtc + 11) : ps.lastSyncUtc;
      snprintf(p2, sizeof(p2), "对时 %s · 间隔 %.6f s · 偏差 %+ld ppm · 相位 %+ld us", tpart,
               static_cast<double>(ps.medianIntervalUs) / 1000000.0, static_cast<long>(ps.deviationPpm),
               static_cast<long>(ps.lastPhaseUs));
    } else {
      snprintf(p2, sizeof(p2), "间隔 %.6f s · 偏差 %+ld us；等待 GNSS RMC 完成对时",
               static_cast<double>(ps.medianIntervalUs) / 1000000.0, static_cast<long>(ps.deviationUs));
    }
  } else if (ps.state == pps::State::PPS_UNLOCKED) {
    snprintf(p2, sizeof(p2), "最近间隔 %ld us；连续 3 个约 1 s 间隔后锁定", static_cast<long>(ps.lastIntervalUs));
  } else {
    strlcpy(p2, "未检测到 1 Hz 脉冲；PPS 不影响 GNSS 定位", sizeof(p2));
  }
  textClipped(canvas, kDashPpsX + 10, kDashPpsY + 23, kDashPpsW - 20, p2, D_MUTED, D_CARD, SMALL);

  // -------- Bottom buttons --------
  drawButton(canvas, kDashFollowX, kDashBtnY, kDashFollowW, kDashBtnH, followGps_ ? "跟随：开" : "跟随：关",
             followGps_ ? rgb565(20, 72, 68) : D_CARD, followGps_ ? C_ACCENT : D_BORDER, C_TEXT, BODY);
  drawButton(canvas, kDashCenterX, kDashBtnY, kDashCenterW, kDashBtnH, "居中定位", D_CARD, C_BLUE, C_TEXT, BODY);
  drawButton(canvas, kDashCfgX, kDashBtnY, kDashCfgW, kDashBtnH, "配置", D_CARD, C_AMBER, C_TEXT, BODY);
}

void MapApp::handleGpsPress(int x, int y, uint32_t now) {
  for (int i = 0; i < 3; ++i) {
    const int bx = kDashModeX + i * (kDashModeW + kDashModeGap);
    if (inRect(x, y, bx, kDashRow1Y, kDashModeW, kDashRow1H)) {
      setLocationModeFromUi(i == 0   ? locmgr::LocationMode::PHONE
                            : i == 1 ? locmgr::LocationMode::GNSS
                                     : locmgr::LocationMode::AUTO);
      pointerControl_ = true;
      return;
    }
  }
  if (inRect(x, y, kDashMapX, kDashRow1Y, kDashMapW, kDashRow1H)) {
    setPage(Page::MAP);
    pointerControl_ = true;
    return;
  }
  if (inRect(x, y, kDashFollowX, kDashBtnY, kDashFollowW, kDashBtnH)) {
    if (followGps_) {
      followGps_ = false;
      showToast("已关闭定位跟随");
      dirty_ = true;
    } else {
      centerOnGps(now, true);
    }
    pointerControl_ = true;
    return;
  }
  if (inRect(x, y, kDashCenterX, kDashBtnY, kDashCenterW, kDashBtnH)) {
    centerOnGps(now, false);
    pointerControl_ = true;
    return;
  }
  if (inRect(x, y, kDashCfgX, kDashBtnY, kDashCfgW, kDashBtnH)) {
    setPage(Page::GPS_CFG);
    pointerControl_ = true;
    return;
  }
}

// ===========================================================================
// NMEA input configuration page (Page::GPS_CFG) - former Page::GPS content,
// BLE scan/connect and baud interactions unchanged. "关闭/串口/蓝牙/模拟"
// now map onto LocationManager input/mode/SIM.
// ===========================================================================
void MapApp::renderGpsCfgPage() {
  canvas.fillScreen(C_BG);
  const GpsStatus st = gps::status();
  const locmgr::Status ls = locmgr::status();
  const uint32_t now = millis();
  const bool simOn = gps::channelEnabled(GpsSource::SIM);
  const bool uartOn = gps::channelEnabled(GpsSource::UART);
  const bool bleOn = gps::channelEnabled(GpsSource::BLE);
  char line[200];

  textTop(canvas, 16, 30, "定位配置", C_TEXT, C_BG, TITLE);
  drawButton(canvas, kGpsCfgBackX, kGpsCfgBackY, kGpsCfgBackW, kGpsCfgBackH, "返回", C_PANEL, C_BLUE, C_TEXT, SMALL);
  const GpsSource activeSrc = gps::source();
  snprintf(line, sizeof(line), "%s 收 %luB 有效 %lu 错 %lu", gps::sourceNameCn(activeSrc),
           static_cast<unsigned long>(st.charsRx), static_cast<unsigned long>(st.sentencesOk),
           static_cast<unsigned long>(st.sentencesBad));
  textClipped(canvas, 122, 38, 262, line, C_MUTED, C_BG, SMALL);

  static const char* kSrcNames[4] = {"关闭", "串口", "蓝牙", "模拟"};
  for (int i = 0; i < 4; ++i) {
    const int bx = kGpsSrcX0 + i * (kGpsSrcW + kGpsSrcGap);
    bool active = false;
    if (i == 0) {
      active = !ls.inputEnabled && !simOn;
    } else if (i == 1) {
      active = ls.inputEnabled && ls.mode == locmgr::LocationMode::GNSS && !simOn;
    } else if (i == 2) {
      active = ls.inputEnabled && ls.mode == locmgr::LocationMode::PHONE && !simOn;
    } else {
      active = simOn;
    }
    drawButton(canvas, bx, kGpsSrcY, kGpsSrcW, kGpsSrcH, kSrcNames[i], active ? rgb565(20, 72, 68) : C_PANEL,
               active ? C_ACCENT : C_BORDER, active ? C_TEXT : C_MUTED, BODY);
  }

  // UART row
  snprintf(line, sizeof(line), "串口 NMEA  RX=GPIO%d  3.3V TTL", kGpsUartRxPin);
  textClipped(canvas, 16, 93, 316, line, uartOn ? C_TEXT : C_MUTED, C_BG, SMALL);
  char baudLabel[32];
  snprintf(baudLabel, sizeof(baudLabel), "波特率 %lu", static_cast<unsigned long>(st.uartBaud));
  drawButton(canvas, kGpsBaudX, kGpsBaudY, kGpsBaudW, kGpsBaudH, baudLabel, uartOn ? rgb565(20, 72, 68) : C_PANEL,
             uartOn ? C_ACCENT : C_BLUE, C_TEXT, SMALL);

  // BLE row（NMEA 桥连接 或 外设/手机直连写入）
  const bool gpsRecent = (st.lastByteMs != 0) && static_cast<uint32_t>(now - st.lastByteMs) <= 5000UL;
  const bool peerActive = st.peerConnected || gpsRecent;
  textTop(canvas, 16, 125, "蓝牙桥接", bleOn ? C_TEXT : C_MUTED, C_BG, SMALL);
  if (st.bleState == BleState::CONNECTED) {
    snprintf(line, sizeof(line), "NMEA 桥已连接：%s", st.bleName);
  } else if (st.bleState == BleState::CONNECTING && !peerActive) {
    strlcpy(line, st.bleMsg[0] ? st.bleMsg : "正在连接…", sizeof(line));
  } else if (st.bleState == BleState::SCANNING && !peerActive) {
    snprintf(line, sizeof(line), "扫描中… 已发现 %d 个", gps::bleDeviceCount());
  } else if (st.bleState == BleState::FAILED && !peerActive) {
    strlcpy(line, st.bleMsg[0] ? st.bleMsg : "连接失败", sizeof(line));
  } else if (peerActive) {
    if (st.peerConnected) {
      const char* pn = st.peerName[0] ? st.peerName : (st.peerAddr[0] ? st.peerAddr : "外设");
      snprintf(line, sizeof(line), "外设已连接：%s", pn);
    } else {
      strlcpy(line, "正在接收外设 NMEA 数据", sizeof(line));
    }
  } else if (bleOn) {
    strlcpy(line, st.bleHasSaved ? "已保存设备，点扫描或重连" : "点扫描查找蓝牙设备", sizeof(line));
  } else {
    strlcpy(line, "NMEA 数据 / GATT 通知", sizeof(line));
  }
  const uint16_t bcol = st.bleState == BleState::CONNECTED ? C_GREEN
                        : (st.bleState == BleState::FAILED && !peerActive) ? C_AMBER
                        : ((st.bleState == BleState::SCANNING || st.bleState == BleState::CONNECTING) && !peerActive)
                              ? C_BLUE
                          : peerActive ? (gpsRecent ? C_GREEN : C_BLUE)
                                       : C_MUTED;
  textClipped(canvas, 112, 125, 250, line, bcol, C_BG, SMALL);
  const char* scanLabel = st.bleState == BleState::CONNECTED    ? "断开"
                          : st.bleState == BleState::SCANNING   ? "停止"
                          : st.bleState == BleState::CONNECTING ? "连接中"
                                                                 : "扫描";
  drawButton(canvas, kGpsScanX, kGpsScanY, kGpsScanW, kGpsScanH, scanLabel,
             st.bleState == BleState::CONNECTED ? rgb565(80, 36, 36) : C_PANEL,
             st.bleState == BleState::CONNECTED ? C_RED : (st.bleState == BleState::SCANNING ? C_BLUE : C_ACCENT),
             C_TEXT, SMALL);

  // BLE device list (top 4 named devices)
  const int devCount = gps::bleDeviceCount();
  for (int r = 0; r < kGpsListRows; ++r) {
    const int ry = kGpsListY + r * kGpsListRowH;
    const uint16_t rowBg = ((r & 1) != 0) ? C_PANEL_ALT : C_PANEL;
    canvas.fillRect(12, ry, 456, kGpsListRowH - 1, rowBg);
    if (!bleOn) {
      if (r == 0) {
        textClipped(canvas, 18, ry + 2, 444, "请选择“蓝牙”输入源后扫描", C_DIM, rowBg, SMALL);
      }
      continue;
    }
    if (r < devCount) {
      const GpsBleDevice d = gps::bleDevice(r);
      snprintf(line, sizeof(line), "%d  %.18s  %ddBm  %s", r + 1, d.name, static_cast<int>(d.rssi), d.addr);
      const bool linked = st.bleState == BleState::CONNECTED && strcmp(d.addr, st.bleAddr) == 0;
      textClipped(canvas, 18, ry + 2, 444, line, linked ? C_ACCENT : C_TEXT, rowBg, SMALL);
    } else if (r == 0) {
      strlcpy(line, st.bleState == BleState::SCANNING ? "扫描中… 点“停止”可提前结束" : "未发现设备，点“扫描”重试（6 秒）",
              sizeof(line));
      textClipped(canvas, 18, ry + 2, 444, line, C_DIM, rowBg, SMALL);
    }
  }

  // Fix summary (LocationManager)
  if (!ls.inputEnabled) {
    strlcpy(line, "定位输入已关闭，请选择输入源", sizeof(line));
  } else if (ls.fixState == locmgr::FixState::NO_FIX) {
    strlcpy(line, "等待 NMEA GGA/RMC 数据…", sizeof(line));
  } else {
    const locmgr::LocationData& f = ls.current;
    char extra[64] = "";
    int off = 0;
    if (f.hasSatellites) {
      off += snprintf(extra + off, sizeof(extra) - off, " ｜ %u 星", static_cast<unsigned>(f.satellites));
    }
    if (f.hasHdop && off < static_cast<int>(sizeof(extra))) {
      snprintf(extra + off, sizeof(extra) - off, " ｜ HDOP %.1f", static_cast<double>(f.hdop));
    }
    snprintf(line, sizeof(line), "%s %s %.5f%c %.5f%c%s ｜ %lu 秒前",
             ls.fixState == locmgr::FixState::FIX ? "有效定位" : "定位延迟", locmgr::sourceName(ls.source),
             fabs(f.latitude), f.latitude >= 0 ? 'N' : 'S', fabs(f.longitude), f.longitude >= 0 ? 'E' : 'W', extra,
             static_cast<unsigned long>(ls.ageMs / 1000));
  }
  const uint16_t fcol = ls.fixState == locmgr::FixState::FIX     ? C_GREEN
                        : ls.fixState == locmgr::FixState::STALE ? C_AMBER
                        : !ls.inputEnabled                      ? C_DIM
                                                                : C_AMBER;
  textClipped(canvas, 16, 230, 448, line, fcol, C_BG, SMALL);

  drawButton(canvas, kGpsFollowX, kGpsBtnY, kGpsFollowW, kGpsBtnH, followGps_ ? "跟随：开" : "跟随：关",
             followGps_ ? rgb565(20, 72, 68) : C_PANEL, followGps_ ? C_ACCENT : C_BORDER, C_TEXT, BODY);
  drawButton(canvas, kGpsCenterX, kGpsBtnY, kGpsCenterW, kGpsBtnH, "居中定位", C_PANEL, C_BLUE, C_TEXT, BODY);
}

void MapApp::handleGpsCfgPress(int x, int y, uint32_t now) {
  if (inRect(x, y, kGpsCfgBackX, kGpsCfgBackY, kGpsCfgBackW, kGpsCfgBackH)) {
    setPage(Page::GPS);
    pointerControl_ = true;
    return;
  }
  for (int i = 0; i < 4; ++i) {
    const int bx = kGpsSrcX0 + i * (kGpsSrcW + kGpsSrcGap);
    if (inRect(x, y, bx, kGpsSrcY, kGpsSrcW, kGpsSrcH)) {
      selectGpsSource(static_cast<GpsSource>(i));
      pointerControl_ = true;
      return;
    }
  }
  if (inRect(x, y, kGpsBaudX, kGpsBaudY, kGpsBaudW, kGpsBaudH)) {
    gps::cycleBaud(now);
    char msg[40];
    snprintf(msg, sizeof(msg), "波特率 %lu", static_cast<unsigned long>(gps::baud()));
    showToast(msg);
    dirty_ = true;
    pointerControl_ = true;
    return;
  }
  if (inRect(x, y, kGpsScanX, kGpsScanY, kGpsScanW, kGpsScanH)) {
    handleBleAction(now);
    pointerControl_ = true;
    return;
  }
  for (int r = 0; r < kGpsListRows; ++r) {
    const int ry = kGpsListY + r * kGpsListRowH;
    if (inRect(x, y, 12, ry, 456, kGpsListRowH)) {
      if (!gps::channelEnabled(GpsSource::BLE)) {
        showToast("请先选择“蓝牙”输入源");
        dirty_ = true;
        pointerControl_ = true;
        return;
      }
      if (gps::bleDeviceCount() <= r) break;
      if (gps::status().bleState == BleState::CONNECTED) {
        showToast("请先断开当前蓝牙", 1500);
        dirty_ = true;
        pointerControl_ = true;
        return;
      }
      if (gps::status().bleState == BleState::CONNECTING) {
        showToast("正在连接，请稍候");
        dirty_ = true;
        pointerControl_ = true;
        return;
      }
      ensurePhoneInput();
      if (!gps::bleRequestConnect(r)) {
        showToast("蓝牙忙，请稍候");
      }
      dirty_ = true;
      pointerControl_ = true;
      return;
    }
  }
  if (inRect(x, y, kGpsFollowX, kGpsBtnY, kGpsFollowW, kGpsBtnH)) {
    if (followGps_) {
      followGps_ = false;
      showToast("已关闭定位跟随");
      dirty_ = true;
    } else {
      centerOnGps(now, true);
    }
    pointerControl_ = true;
    return;
  }
  if (inRect(x, y, kGpsCenterX, kGpsBtnY, kGpsCenterW, kGpsBtnH)) {
    centerOnGps(now, false);
    pointerControl_ = true;
    return;
  }
}
