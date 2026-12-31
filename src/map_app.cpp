#include "map_app.h"

#include <Arduino.h>
#include <Preferences.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_system.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app_log.h"
#include "battery.h"
#include "gps_input.h"
#include "gps_pps.h"
#include "location_manager.h"
#include "navigation_manager.h"
#include "view_store.h"

namespace {

using namespace mapcfg;

bool inRect(int x, int y, int rx, int ry, int rw, int rh) {
  return x >= rx && x < rx + rw && y >= ry && y < ry + rh;
}

}  // namespace

void MapApp::showToast(const char* text, uint32_t durationMs) {
  if (!text) return;
  strlcpy(toast_, text, sizeof(toast_));
  toastUntil_ = millis() + durationMs;
  dirty_ = true;
}

void MapApp::begin() {
  Serial.begin(115200);
  delay(120);
  APPLOG("\n==============================================\n");
  APPLOG("%s\n", mapcfg::kAppBanner);
  APPLOG("Board : %s | %dx%d landscape\n", BOARD_PROFILE_NAME, mapcfg::kScreenW, mapcfg::kScreenH);
  APPLOG("==============================================\n");

  battery::begin();
  lcdOk_ = lcd.init();
  if (lcdOk_) {
    lcd.setRotation(1);
    lcd.setBrightness(220);
    APPLOG("[LCD] init ok %dx%d rot=%d\n", static_cast<int>(lcd.width()), static_cast<int>(lcd.height()),
           static_cast<int>(lcd.getRotation()));
  } else {
    APPLOG("[LCD] init FAILED\n");
  }
  APPLOG("[TOUCH] FT6336U %s\n", lcdOk_ && lcd.panel()->getTouch() != nullptr ? "attached" : "not attached");

  canvas.setColorDepth(16);
  canvas.setPsram(true);
  if (canvas.createSprite(mapcfg::kScreenW, mapcfg::kScreenH) != nullptr) {
    canvasOk_ = true;
    APPLOG("[UI] PSRAM canvas ready %dx%d (%u bytes)\n", mapcfg::kScreenW, mapcfg::kScreenH,
           static_cast<unsigned>(mapcfg::kScreenW * mapcfg::kScreenH * 2));
  } else {
    canvasOk_ = false;
    APPLOG("[UI] PSRAM canvas FAILED\n");
  }
  if (canvasOk_) renderBootScreen();

  gps::begin();
  pps::begin();
  locmgr::begin();
#if GPS_BOOT_SOURCE_UART
  locmgr::setLocationMode(locmgr::LocationMode::GNSS);
  APPLOG("[GPS] bench flag GPS_BOOT_SOURCE_UART=1 -> mode=GNSS at boot\n");
#endif
  applyLocationChannels(true);

  bool mounted = tf::mount();
  if (mounted) {
    const bool packOk = pack.loadFromSd();
    tf::scanPack(scan);
    if (!packOk) {
      APPLOG("[PACK] load failed: %s\n", pack.lastError);
    }
  } else {
    pack.setFallback();
    scan = tf::ScanResult{};
  }

  cacheOk_ = cache.begin(&pack);
  if (!cacheOk_) APPLOG("[CACHE] init failed; map tiles unavailable\n");

  // V0.6: GPX track manager (PSRAM buffers; recovers leftover .part files if TF is mounted)
  trackmgr::begin();

  // V0.7: waypoint store + straight-line navigation restore
  wpman::begin();
  {
    nav::NavConfig nc;
    nc.arriveRadiusM = mapcfg::kNavDefaultRadiusM;
    nc.arriveConfirmSamples = mapcfg::kNavArriveConfirmSamples;
    nc.maxHdopForArrival = mapcfg::kNavMaxHdopForArrival;
    nc.minSatsForArrival = mapcfg::kNavMinSatsForArrival;
    navMgr_.setConfig(nc);
    const uint8_t rsel = navstore::loadRadiusSel();
    navMgr_.setArriveRadiusM(navstore::radiusFromSel(rsel));
    const uint32_t tid = navstore::loadTargetId();
    if (tid != 0) {
      const wp::Waypoint* w = wpman::findById(tid);
      if (w) {
        navMgr_.setTarget(w->id, w->name, w->lat, w->lon);
        navMgr_.update(millis(), locmgr::status());
        APPLOG("[NAV] restored target id=%lu name=%s lat=%.6f lon=%.6f\n", static_cast<unsigned long>(w->id),
               w->name, w->lat, w->lon);
      } else {
        navstore::saveTargetId(0);
        APPLOG("[NAV] saved target id=%lu not found -> cleared\n", static_cast<unsigned long>(tid));
      }
    }
    lastNavState_ = navMgr_.data().state;
  }

  // V0.8: map orientation (North Up / Course Up) + heading filter
  loadOrientPref();
  headingFilter_.reset();
  mapRotDeg_ = 0.0;
  lastHfHas_ = false;
  lastHfFrozen_ = false;
  lastHfFallback_ = false;
  APPLOG("[MAP] orient mode=%s (rot_mode=%u) rot=0.0\n", orientMode_ == OrientMode::COURSE_UP ? "COURSE_UP" : "NORTH_UP",
         static_cast<unsigned>(orientMode_));

  clampView();
  double nLon = 0.0, nLat = 0.0;
  int nZoom = 0;
  if (viewstore::load(nLon, nLat, nZoom)) {
    savedValid_ = true;
    savedLon_ = nLon;
    savedLat_ = nLat;
    savedZoom_ = nZoom;
    if (pack.loaded && pack.bounds.containsLonLat(nLon, nLat)) {
      centerLon_ = nLon;
      centerLat_ = nLat;
      zoom_ = nZoom;
      APPLOG("[NVS] restored view lon=%.6f lat=%.6f zoom=%d\n", centerLon_, centerLat_, zoom_);
    } else {
      APPLOG("[NVS] saved view ignored (outside active pack bounds)\n");
    }
  } else {
    centerLon_ = pack.defaultLon;
    centerLat_ = pack.defaultLat;
    zoom_ = pack.defaultZoom;
    APPLOG("[NVS] no saved view; using pack default\n");
  }
  clampView();

  APPLOG("[MEM] psram total=%u free=%u | heap total=%u free=%u min=%u maxblk=%u\n",
         static_cast<unsigned>(ESP.getPsramSize()), static_cast<unsigned>(ESP.getFreePsram()),
         static_cast<unsigned>(ESP.getHeapSize()), static_cast<unsigned>(ESP.getFreeHeap()),
         static_cast<unsigned>(ESP.getMinFreeHeap()), static_cast<unsigned>(ESP.getMaxAllocHeap()));
  APPLOG("[BOOT] ready in %lums tf=%s pack=%d cache=%d center=%.5f,%.5f zoom=%d\n",
         static_cast<unsigned long>(millis()), tf::mounted() ? tf::modeName() : "NONE",
         pack.loaded ? 1 : 0, cacheOk_ ? 1 : 0, centerLon_, centerLat_, zoom_);

  bootMs_ = millis();
  lastHeartbeatMs_ = millis();
  lastSaveMs_ = millis();
  page_ = Page::MAP;
  dirty_ = true;
  renderNow();
}

void MapApp::loop() {
  const uint32_t now = millis();
  if (!lcdOk_ || !canvasOk_) {
    delay(50);
    return;
  }

  handleTouch(now);
  gps::poll(now);
  pps::poll(now);
  locmgr::update(now);
  trackmgr::loop(now);
  navMgr_.update(now, locmgr::status());
  {
    // V0.8: heading smoothing (angle domain) + low-speed anti-jitter + map rotation easing
    const locmgr::Status hls = locmgr::status();
    const bool freshFix = hls.inputEnabled && hls.fixState == locmgr::FixState::FIX && hls.current.fixValid;
    headingFilter_.update(now, freshFix, hls.current.hasCourse, hls.current.courseDeg, hls.current.hasSpeed,
                          hls.current.speedKmh);
    updateMapRotation(now);
  }
  battery::loop(now);

  char notice[72];
  if (gps::bleTakeNotice(notice, sizeof(notice))) {
    showToast(notice, 1900);
    dirty_ = true;
  }
  const GpsStatus bst = gps::status();
  if (bst.bleState != lastBleState_) {
    lastBleState_ = bst.bleState;
    if (page_ == Page::MAP || page_ == Page::GPS || page_ == Page::SETTINGS || page_ == Page::BT) dirty_ = true;
    APPLOG("[BLE] ui state=%u msg=%s saved=%d\n", static_cast<unsigned>(bst.bleState), bst.bleMsg,
           bst.bleHasSaved ? 1 : 0);
  }
  if ((page_ == Page::BT || page_ == Page::GPS) &&
      (bst.bleState == BleState::SCANNING || bst.bleState == BleState::CONNECTING) &&
      (now - lastBleRefreshMs_) >= 400) {
    lastBleRefreshMs_ = now;
    dirty_ = true;
  }
  // Peripheral (phone/PC connected to our GATT server) status + GAP name changes
  if (bst.peerConnected != lastPeerConnected_ ||
      (bst.peerConnected && strncmp(lastPeerUi_, bst.peerName, sizeof(lastPeerUi_)) != 0)) {
    lastPeerConnected_ = bst.peerConnected;
    strlcpy(lastPeerUi_, bst.peerConnected ? bst.peerName : "", sizeof(lastPeerUi_));
    if (page_ == Page::BT) dirty_ = true;
    APPLOG("[BLE] UI peer connected=%d name=%s addr=%s\n", bst.peerConnected ? 1 : 0, bst.peerName,
           bst.peerAddr);
  }

  // V0.5: all location reads come from LocationManager.
  const locmgr::Status ls = locmgr::status();
  const bool locChanged = (ls.current.seq != lastLocSeq_) || (ls.source != lastLocSource_) ||
                          (ls.fixState != lastLocState_);
  if (locChanged) {
    lastLocSeq_ = ls.current.seq;
    lastLocSource_ = ls.source;
    lastLocState_ = ls.fixState;
    if (page_ == Page::MAP || page_ == Page::GPS || page_ == Page::GPS_CFG || page_ == Page::SETTINGS) dirty_ = true;
    if (followGps_ && ls.inputEnabled && ls.fixState != locmgr::FixState::NO_FIX && !dragging_ && pack.loaded &&
        pack.bounds.containsLonLat(ls.current.longitude, ls.current.latitude)) {
      centerLon_ = ls.current.longitude;
      centerLat_ = ls.current.latitude;
      clampView();
      viewDirty_ = true;
      lastViewChangeMs_ = now;
      dirty_ = true;
    }
  }
  // GPS dashboard / config page: 1 Hz refresh (PPS card, ages, STALE/NO_FIX transitions)
  if ((page_ == Page::GPS || page_ == Page::GPS_CFG) && (now - lastGpsUiRefreshMs_) >= 1000) {
    lastGpsUiRefreshMs_ = now;
    dirty_ = true;
  }
  // V0.6 track recorder: overlay / page refresh when the track state or point count changes
  {
    const trackmgr::Status tst = trackmgr::status();
    const size_t hpts = trackmgr::historyPointCount();
    const bool trkChanged = tst.state != lastTrackState_ || tst.points != lastTrackPts_ || hpts != lastHistPts_ ||
                            trackmgr::selectedHistory() != lastHistSel_ ||
                            trackmgr::historyVisible() != lastHistVis_ || tst.currentVisible != lastCurVisible_;
    if (trkChanged) {
      lastTrackState_ = tst.state;
      lastTrackPts_ = tst.points;
      lastHistPts_ = hpts;
      lastHistSel_ = trackmgr::selectedHistory();
      lastHistVis_ = trackmgr::historyVisible();
      lastCurVisible_ = tst.currentVisible;
      if (page_ == Page::MAP || page_ == Page::TRACKS) dirty_ = true;
    }
    if (tst.state == trackmgr::State::RECORDING && (now - lastTrackUiRefreshMs_) >= 1000) {
      lastTrackUiRefreshMs_ = now;
      if (page_ == Page::TRACKS || page_ == Page::MAP) dirty_ = true;
    }
  }
  // V0.7: navigation state transitions (ARRIVED toast) + NAV page 4 Hz refresh
  {
    const nav::NavData& nd = navMgr_.data();
    if (nd.state != lastNavState_) {
      APPLOG("[NAV] state %s -> %s tgt=%lu dist=%.1fm\n", nav::stateName(lastNavState_), nav::stateName(nd.state),
             static_cast<unsigned long>(nd.targetId), nd.distanceM);
      if (nd.state == nav::NavState::ARRIVED) showToast("已到达目标附近（ARRIVED）", 2200);
      lastNavState_ = nd.state;
      if (page_ == Page::NAV || page_ == Page::MAP) dirty_ = true;
    }
    if (page_ == Page::NAV && (now - lastNavUiMs_) >= 250) {
      lastNavUiMs_ = now;
      dirty_ = true;
    }
  }
  // Settings page shows live PPS counters (1 Hz refresh, cheap: one page redraw)
  if (page_ == Page::SETTINGS && (now - lastPpsUiRefreshMs_) >= 1000) {
    lastPpsUiRefreshMs_ = now;
    dirty_ = true;
  }

  if (viewDirty_ && (now - lastViewChangeMs_) >= mapcfg::kSaveDebounceMs &&
      (now - lastSaveMs_) >= mapcfg::kSaveDebounceMs) {
    persistView(false);
  }

  if (bootConfirm_ && static_cast<int32_t>(now - bootConfirmUntil_) >= 0) {
    bootConfirm_ = false;
    dirty_ = true;
    APPLOG("[BOOT] confirm timeout, cancelled\n");
  }

  if (toast_[0] && static_cast<int32_t>(now - toastUntil_) >= 0) {
    toast_[0] = '\0';
    dirty_ = true;
  }

  if (dirty_ && (now - lastRenderMs_) >= mapcfg::kRenderIntervalMs) {
    renderNow();
    lastRenderMs_ = millis();
    dirty_ = pendingTiles_;
  }

  if ((now - lastHeartbeatMs_) >= mapcfg::kHeartbeatMs) {
    logHeartbeat(now);
    lastHeartbeatMs_ = now;
  }
  delay(1);
}

void MapApp::clampView() {
  const int zMin = pack.zoomMin;
  const int zMax = pack.zoomMax;
  if (zoom_ < zMin) zoom_ = zMin;
  if (zoom_ > zMax) zoom_ = zMax;
  if (centerLon_ < pack.bounds.west) centerLon_ = pack.bounds.west;
  if (centerLon_ > pack.bounds.east) centerLon_ = pack.bounds.east;
  if (centerLat_ < pack.bounds.south) centerLat_ = pack.bounds.south;
  if (centerLat_ > pack.bounds.north) centerLat_ = pack.bounds.north;
}

void MapApp::setPage(Page p) {
  if (page_ == p) return;
  page_ = p;
  dragging_ = false;
  pointerMap_ = false;
  pointerControl_ = false;
  dirty_ = true;
  if (p == Page::TRACKS) {
    trackDiscardArmUntil_ = 0;
    trackDeleteArmUntil_ = 0;
    if (tf::mounted()) trackmgr::refreshHistory();
  }
  // V0.7: modals belong to their page only
  if (p != Page::MAP) {
    wpMenuOpen_ = false;
    wpInfoOpen_ = false;
  }
  if (p != Page::WAYPOINTS) {
    kbOpen_ = false;
    wpDeleteArmUntil_ = 0;
  }
  if (p == Page::WAYPOINTS) {
    wpDeleteArmUntil_ = 0;
    clampWpOffset();
  }
}

void MapApp::zoomBy(int delta, uint32_t now) {
  const int nz = zoom_ + delta;
  if (nz < pack.zoomMin) {
    showToast("已到最小缩放");
    return;
  }
  if (nz > pack.zoomMax) {
    showToast("已到最大缩放");
    return;
  }
  zoom_ = nz;
  clampView();
  dirty_ = true;
  viewDirty_ = true;
  lastViewChangeMs_ = now;
  char msg[32];
  snprintf(msg, sizeof(msg), "缩放 %d", zoom_);
  showToast(msg, 900);
  APPLOG("[VIEW] zoom=%d center=%.6f,%.6f\n", zoom_, centerLon_, centerLat_);
}

void MapApp::resetView(uint32_t now) {
  centerLon_ = pack.defaultLon;
  centerLat_ = pack.defaultLat;
  zoom_ = pack.defaultZoom;
  clampView();
  page_ = Page::MAP;
  dirty_ = true;
  viewDirty_ = true;
  lastViewChangeMs_ = now;
  showToast("已恢复默认视图");
  APPLOG("[VIEW] reset to default %.6f,%.6f Z%d\n", centerLon_, centerLat_, zoom_);
}

void MapApp::persistView(bool announce) {
  if (viewstore::save(centerLon_, centerLat_, zoom_)) {
    savedValid_ = true;
    savedLon_ = centerLon_;
    savedLat_ = centerLat_;
    savedZoom_ = zoom_;
    viewDirty_ = false;
    lastSaveMs_ = millis();
    if (announce) showToast("视图已保存");
  } else {
    lastSaveMs_ = millis();
    if (announce) showToast("保存失败", 2000);
  }
}

void MapApp::restoreSavedView(uint32_t now) {
  if (!savedValid_) {
    showToast("暂无已保存视图");
    return;
  }
  centerLon_ = savedLon_;
  centerLat_ = savedLat_;
  zoom_ = savedZoom_;
  clampView();
  page_ = Page::MAP;
  viewDirty_ = false;
  dirty_ = true;
  showToast("已恢复保存的视图");
  APPLOG("[NVS] restored saved view %.6f,%.6f Z%d\n", centerLon_, centerLat_, zoom_);
}

void MapApp::retryTf(uint32_t now) {
  (void)now;
  showToast("正在重试读卡…");
  renderNow();
  cache.clear();
  tf::unmount();
  scan = tf::ScanResult{};
  const bool mounted = tf::mount();
  bool packOk = false;
  if (mounted) {
    packOk = pack.loadFromSd();
    if (packOk) {
      tf::scanPack(scan);
    }
  } else {
    pack.setFallback();
  }
  if (!packOk) {
    clampView();
    showToast(mounted ? "地图包加载失败" : "仍未检测到 TF 卡", 2000);
  } else {
    clampView();
    showToast("TF 卡正常，地图已重载", 1800);
  }
  dirty_ = true;
  APPLOG("[TF] retry -> mounted=%d pack=%d\n", tf::mounted() ? 1 : 0, pack.loaded ? 1 : 0);
}

void MapApp::clearTileCache(uint32_t now) {
  (void)now;
  cache.clear();
  dirty_ = true;
  showToast("缓存已清空");
  APPLOG("[CACHE] cleared by user\n");
}

void MapApp::panByPixels(int dx, int dy, uint32_t now) {
  if (dx == 0 && dy == 0) return;
  double wx = 0.0, wy = 0.0;
  if (!mapmath::lonLatToWorldPixel(centerLon_, centerLat_, zoom_, wx, wy)) return;
  // V0.8: drag delta is rotated with the map so content follows the finger
  double wdx = 0.0, wdy = 0.0;
  mapmath::viewPanWorldDelta(mapRotDeg_, static_cast<double>(dx), static_cast<double>(dy), wdx, wdy);
  wx -= wdx;
  wy -= wdy;
  double lon = 0.0, lat = 0.0;
  if (!mapmath::worldPixelToLonLat(wx, wy, zoom_, lon, lat)) return;
  centerLon_ = lon;
  centerLat_ = lat;
  clampView();
  dirty_ = true;
  viewDirty_ = true;
  lastViewChangeMs_ = now;
}

// Apply the LocationManager mode / input switch to the GPS receive channels.
//   AUTO  -> GNSS (UART) + PHONE (BLE) both receiving
//   GNSS  -> UART only
//   PHONE -> BLE only
//   input disabled ("关闭输入") -> neither
void MapApp::applyLocationChannels(bool autoConnectBle) {
  const bool on = locmgr::inputEnabled();
  const locmgr::LocationMode m = locmgr::locationMode();
  const bool uart = on && (m == locmgr::LocationMode::GNSS || m == locmgr::LocationMode::AUTO);
  const bool ble = on && (m == locmgr::LocationMode::PHONE || m == locmgr::LocationMode::AUTO);
  const bool wasBle = gps::channelEnabled(GpsSource::BLE);
  gps::setChannels(uart, ble);
  if (ble && autoConnectBle && !wasBle) {
    const GpsStatus bs = gps::status();
    if (bs.bleHasSaved && !bs.bleConnected && bs.bleState != BleState::CONNECTING &&
        bs.bleState != BleState::CONNECTED) {
      gps::bleRequestConnectSaved();
    }
  }
}

// Used by config-page BLE actions (scan / connect): make sure the PHONE input
// is the active one before touching the BLE link.
void MapApp::ensurePhoneInput() {
  if (!locmgr::inputEnabled() || locmgr::locationMode() != locmgr::LocationMode::PHONE) {
    gps::stopSim();
    locmgr::setInputEnabled(true);
    locmgr::setLocationMode(locmgr::LocationMode::PHONE);
    applyLocationChannels(false);
  }
}

void MapApp::setLocationModeFromUi(locmgr::LocationMode m) {
  gps::stopSim();
  if (!locmgr::inputEnabled()) locmgr::setInputEnabled(true);
  locmgr::setLocationMode(m);
  applyLocationChannels(true);
  dirty_ = true;
  showToast(m == locmgr::LocationMode::PHONE ? "定位模式：手机"
            : m == locmgr::LocationMode::GNSS ? "定位模式：GNSS"
                                              : "定位模式：自动",
            1300);
  APPLOG("[LOC] UI mode=%s\n", locmgr::modeName(m));
}

// Config page "关闭 / 串口 / 蓝牙 / 模拟" buttons (former OFF/UART/BLE/SIM).
void MapApp::selectGpsSource(GpsSource src) {
  if (src == GpsSource::SIM) {
    locmgr::setInputEnabled(true);
    gps::startSim(centerLon_, centerLat_);
    showToast("模拟定位已开启", 1800);
    dirty_ = true;
    APPLOG("[GPS] UI source=SIM\n");
    return;
  }
  gps::stopSim();
  if (src == GpsSource::UART) {
    locmgr::setInputEnabled(true);
    locmgr::setLocationMode(locmgr::LocationMode::GNSS);
    applyLocationChannels(false);
    char msg[48];
    snprintf(msg, sizeof(msg), "串口输入 %lu 波特", static_cast<unsigned long>(gps::baud()));
    showToast(msg, 1500);
  } else if (src == GpsSource::BLE) {
    locmgr::setInputEnabled(true);
    locmgr::setLocationMode(locmgr::LocationMode::PHONE);
    applyLocationChannels(false);
    const GpsStatus bs = gps::status();
    if (bs.bleConnected) {
      showToast("蓝牙已连接", 1400);
    } else if (bs.bleHasSaved) {
      showToast("正在重连已保存的蓝牙设备", 1800);
      gps::bleRequestConnectSaved();
    } else {
      showToast("蓝牙扫描中…", 1800);
      gps::bleRequestScan();
    }
  } else {
    locmgr::setInputEnabled(false);
    applyLocationChannels(false);
    followGps_ = false;
    showToast("定位输入已关闭");
  }
  dirty_ = true;
  APPLOG("[GPS] UI source=%s\n", gps::sourceName(gps::source()));
}

void MapApp::centerOnGps(uint32_t now, bool enableFollow) {
  const locmgr::Status ls = locmgr::status();
  if (!ls.inputEnabled || ls.fixState == locmgr::FixState::NO_FIX) {
    showToast("无有效定位", 1500);
    return;
  }
  const locmgr::LocationData f = ls.current;
  if (!pack.loaded || !pack.bounds.containsLonLat(f.longitude, f.latitude)) {
    showToast("定位超出地图范围", 1800);
    return;
  }
  centerLon_ = f.longitude;
  centerLat_ = f.latitude;
  clampView();
  page_ = Page::MAP;
  followGps_ = enableFollow;
  viewDirty_ = true;
  lastViewChangeMs_ = now;
  dirty_ = true;
  showToast(enableFollow ? "已开启定位跟随" : "已居中到定位", 1400);
  APPLOG("[GPS] center on fix %.6f,%.6f follow=%d src=%s\n", centerLon_, centerLat_, enableFollow ? 1 : 0,
         locmgr::sourceName(ls.source));
}

void MapApp::handleBleAction(uint32_t now) {
  (void)now;
  const GpsStatus st = gps::status();
  if (st.bleState == BleState::CONNECTED) {
    gps::bleRequestDisconnect();
  } else if (st.bleState == BleState::SCANNING) {
    gps::bleRequestScanStop();
  } else {
    ensurePhoneInput();
    if (!gps::bleRequestScan()) showToast("蓝牙忙，请稍候");
  }
  dirty_ = true;
}

void MapApp::handleBtPagePress(int x, int y, uint32_t now) {
  (void)now;
  const GpsStatus st = gps::status();
  if (inRect(x, y, kBtScanX, kBtBtnY, kBtScanW, kBtBtnH)) {
    if (st.bleState == BleState::SCANNING) {
      gps::bleRequestScanStop();
    } else {
      ensurePhoneInput();
      if (!gps::bleRequestScan()) showToast("蓝牙忙，请稍候");
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  if (inRect(x, y, kBtDiscX, kBtBtnY, kBtDiscW, kBtBtnH)) {
    if (st.bleState == BleState::CONNECTED || st.bleState == BleState::CONNECTING) {
      gps::bleRequestDisconnect();
    } else {
      showToast("当前未连接");
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  if (inRect(x, y, kBtReconnX, kBtBtnY, kBtReconnW, kBtBtnH)) {
    if (!st.bleHasSaved) {
      showToast("尚未保存蓝牙设备");
    } else {
      ensurePhoneInput();
      if (!gps::bleRequestConnectSaved()) showToast("蓝牙忙，请稍候");
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  if (inRect(x, y, kBtForgetX, kBtBtnY, kBtForgetW, kBtBtnH)) {
    if (!st.bleHasSaved) {
      showToast("尚未保存蓝牙设备");
    } else {
      gps::bleRequestForgetSaved();
    }
    pointerControl_ = true;
    dirty_ = true;
    return;
  }
  for (int r = 0; r < kBtListRows; ++r) {
    const int ry = kBtListY + r * kBtListRowH;
    if (inRect(x, y, 12, ry, 456, kBtListRowH)) {
      if (gps::bleDeviceCount() <= r) break;
      if (st.bleState == BleState::CONNECTED) {
        showToast("请先断开当前蓝牙");
      } else if (st.bleState == BleState::CONNECTING) {
        showToast("正在连接，请稍候");
      } else {
        ensurePhoneInput();
        if (!gps::bleRequestConnect(r)) showToast("蓝牙忙，请稍候");
      }
      pointerControl_ = true;
      dirty_ = true;
      return;
    }
  }
}

bool MapApp::switchToBootloader() {
  // The multi-firmware bootloader lives in app1 (ota_1, 0x650000 on default_16MB.csv).
  // Only switch the OTA boot slot via ESP-IDF API; NVS and partition table are untouched.
  const esp_partition_t* part = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1, nullptr);
  if (part == nullptr) {
    showToast("未找到引导分区 app1", 2200);
    APPLOG("[BOOT] ota_1 partition not found\n");
    return false;
  }
  uint8_t magic = 0;
  const esp_err_t rerr = esp_partition_read(part, 0, &magic, 1);
  if (rerr != ESP_OK || magic != 0xE9) {
    showToast("引导程序无效（app1 非 0xE9 镜像）", 2600);
    APPLOG("[BOOT] ota_1 invalid magic: read=%d magic=0x%02X\n", static_cast<int>(rerr), magic);
    return false;
  }
  APPLOG("[BOOT] switching boot partition to ota_1 @0x%06lx (magic=0x%02X)\n",
         static_cast<unsigned long>(part->address), magic);
  const esp_err_t err = esp_ota_set_boot_partition(part);
  if (err != ESP_OK) {
    showToast("切换启动分区失败", 2200);
    APPLOG("[BOOT] esp_ota_set_boot_partition failed: %d\n", static_cast<int>(err));
    return false;
  }
  showToast("正在重启到引导菜单…", 1500);
  renderNow();
  Serial.flush();
  delay(150);
  APPLOG("[BOOT] restarting into multi-firmware bootloader (app1)\n");
  esp_restart();
  return true;
}

void MapApp::handlePress(int x, int y, uint32_t now) {
  if (y >= mapcfg::kNavY) {
    int idx = x / mapcfg::kNavTabW;
    if (idx < 0) idx = 0;
    if (idx > 5) idx = 5;
    // V0.7: 6 bottom tabs -> 地图 / 图层 / 轨迹 / 航点 / 收藏 / 设置 (explicit mapping, Page enum order differs)
    static const Page kNavPages[6] = {Page::MAP,   Page::LAYERS,  Page::TRACKS,
                                      Page::WAYPOINTS, Page::BOOKMARK, Page::SETTINGS};
    setPage(kNavPages[idx]);
    pointerControl_ = true;
    return;
  }

  if (y < mapcfg::kTopBarH) {
    if (x >= 194 && x < 308) {
      // MAP <-> GPS dashboard quick toggle via the top-bar badge
      setPage(page_ == Page::GPS ? Page::MAP : Page::GPS);
      pointerControl_ = true;
      return;
    }
    if (x >= 310 && x < 382) {
      retryTf(now);
      pointerControl_ = true;
      return;
    }
  }

  if (page_ == Page::MAP) {
    if (wpMenuOpen_ || wpInfoOpen_) {
      handleMapModalPress(x, y, now);
      return;
    }
    if (inRect(x, y, mapcfg::kOrientBtnX, mapcfg::kOrientBtnY, mapcfg::kOrientBtnW, mapcfg::kOrientBtnH)) {
      toggleOrientMode(now);
      pointerControl_ = true;
      return;
    }
    if (x >= mapcfg::kZoomBtnX && x < mapcfg::kZoomBtnX + mapcfg::kZoomBtnW) {
      if (inRect(x, y, mapcfg::kZoomBtnX, mapcfg::kZoomPlusY, mapcfg::kZoomBtnW, mapcfg::kZoomBtnH)) {
        zoomBy(+1, now);
        pointerControl_ = true;
        return;
      }
      if (inRect(x, y, mapcfg::kZoomBtnX, mapcfg::kZoomMinusY, mapcfg::kZoomBtnW, mapcfg::kZoomBtnH)) {
        zoomBy(-1, now);
        pointerControl_ = true;
        return;
      }
      if (inRect(x, y, mapcfg::kZoomBtnX, mapcfg::kZoomResetY, mapcfg::kZoomBtnW, mapcfg::kZoomBtnH)) {
        resetView(now);
        pointerControl_ = true;
        return;
      }
    }
    if (inRect(x, y, mapcfg::kGpsLocBtnX, mapcfg::kGpsLocBtnY, mapcfg::kGpsLocBtnW, mapcfg::kGpsLocBtnH)) {
      centerOnGps(now, true);
      pointerControl_ = true;
      return;
    }
    if (inRect(x, y, mapcfg::kGpsDashBtnX, mapcfg::kGpsDashBtnY, mapcfg::kGpsDashBtnW, mapcfg::kGpsDashBtnH)) {
      setPage(Page::GPS);
      pointerControl_ = true;
      return;
    }
    // V0.7: tap on a waypoint pin -> select + info popup (before starting a pan)
    {
      const int hit = hitTestWaypoint(x, y);
      if (hit >= 0) {
        const wp::Waypoint* w = wpman::at(static_cast<size_t>(hit));
        if (w) {
          wpman::select(w->id);
          wpInfoId_ = w->id;
          wpInfoOpen_ = true;
          wpMenuOpen_ = false;
          double sx = 0.0, sy = 0.0;
          const mapmath::ViewTransform vt = currentView();
          if (mapmath::viewLonLatToScreen(vt, w->lon, w->lat, sx, sy)) {
            int px = static_cast<int>(lround(sx)) - kWpInfoW / 2;
            int py = static_cast<int>(lround(sy)) - kWpInfoH - 14;
            if (px < 6) px = 6;
            if (px + kWpInfoW > mapcfg::kScreenW - 6) px = mapcfg::kScreenW - 6 - kWpInfoW;
            if (py < mapcfg::kMapViewTop + 4) py = static_cast<int>(lround(sy)) + 16;
            if (py + kWpInfoH > mapcfg::kMapViewBottom - 4) py = mapcfg::kMapViewBottom - 4 - kWpInfoH;
            if (py < mapcfg::kMapViewTop + 4) py = mapcfg::kMapViewTop + 4;
            wpInfoX_ = px;
            wpInfoY_ = py;
          }
          pointerControl_ = true;
          dirty_ = true;
          return;
        }
      }
    }
    if (y >= mapcfg::kTopBarH && y < mapcfg::kMapViewBottom) {
      pointerMap_ = true;
    }
    return;
  }

  if (page_ == Page::BOOKMARK) {
    if (inRect(x, y, kBookmarkSaveX, kBookmarkBtnY, kBookmarkBtnW, kBookmarkBtnH)) {
      persistView(true);
      dirty_ = true;
    } else if (inRect(x, y, kBookmarkRestoreX, kBookmarkBtnY, kBookmarkBtnW, kBookmarkBtnH)) {
      restoreSavedView(now);
    }
    return;
  }

  if (page_ == Page::SETTINGS) {
    if (inRect(x, y, kSettingsBatModeX, kSettingsBatModeY, kSettingsBatModeW, kSettingsBatModeH)) {
      // V0.6: battery mode toggle (auto <-> no battery / pure USB-C supply)
      const battery::Mode cur = battery::mode();
      battery::setMode(cur == battery::Mode::NO_BATTERY ? battery::Mode::AUTO : battery::Mode::NO_BATTERY);
      showToast(battery::mode() == battery::Mode::NO_BATTERY ? "电池：无电池(纯USB) 固定外接电源" : "电池：自动检测",
                1800);
      dirty_ = true;
      pointerControl_ = true;
      return;
    }
    if (inRect(x, y, kSettingsRetryX, kSettingsBtnY, kSettingsRetryW, kSettingsBtnH)) {
      retryTf(now);
    } else if (inRect(x, y, kSettingsResetX, kSettingsBtnY, kSettingsResetW, kSettingsBtnH)) {
      resetView(now);
    } else if (inRect(x, y, kSettingsClearX, kSettingsBtnY, kSettingsClearW, kSettingsBtnH)) {
      clearTileCache(now);
    } else if (inRect(x, y, kSettingsBleX, kSettingsBleY, kSettingsBleW, kSettingsBleH)) {
      setPage(Page::BT);
      pointerControl_ = true;
    } else if (inRect(x, y, kSettingsGpsX, kSettingsGpsY, kSettingsGpsW, kSettingsGpsH)) {
      bootConfirm_ = false;
      setPage(Page::GPS);
      pointerControl_ = true;
    } else if (inRect(x, y, kSettingsBootX, kSettingsBootY, kSettingsBootW, kSettingsBootH)) {
      const uint32_t nowMs = millis();
      if (bootConfirm_ && static_cast<int32_t>(nowMs - bootConfirmUntil_) < 0) {
        bootConfirm_ = false;
        dirty_ = true;
        (void)switchToBootloader();  // restarts on success; on error shows a toast and stays here
      } else {
        bootConfirm_ = true;
        bootConfirmUntil_ = nowMs + 3000;
        showToast("再点一次确认重启到引导菜单", 2500);
        APPLOG("[BOOT] confirm requested, tap again within 3s\n");
        dirty_ = true;
      }
      pointerControl_ = true;
    } else {
      if (bootConfirm_) {
        bootConfirm_ = false;
        dirty_ = true;
      }
    }
    return;
  }

  if (page_ == Page::BT) {
    handleBtPagePress(x, y, now);
    return;
  }

  if (page_ == Page::GPS) {
    handleGpsPress(x, y, now);
    return;
  }

  if (page_ == Page::GPS_CFG) {
    handleGpsCfgPress(x, y, now);
    return;
  }

  if (page_ == Page::TRACKS) {
    handleTracksPress(x, y, now);
    return;
  }

  if (page_ == Page::WAYPOINTS) {
    handleWaypointsPress(x, y, now);
    return;
  }

  if (page_ == Page::NAV) {
    handleNavPress(x, y, now);
    return;
  }
}

void MapApp::handleTouch(uint32_t now) {
  int16_t x = 0, y = 0;
  const bool pressed = lcd.getTouch(&x, &y) > 0;
  if (pressed) {
    if (x < 0) x = 0;
    if (x >= mapcfg::kScreenW) x = mapcfg::kScreenW - 1;
    if (y < 0) y = 0;
    if (y >= mapcfg::kScreenH) y = mapcfg::kScreenH - 1;
    if (!pressedPrev_) {
      pressX_ = lastX_ = x;
      pressY_ = lastY_ = y;
      pressStartMs_ = now;
      longPressFired_ = false;
      dragging_ = false;
      pointerMap_ = false;
      pointerControl_ = false;
      handlePress(x, y, now);
    } else if (pointerMap_ && !dragging_) {
      const int totalMove = abs(static_cast<int>(x) - pressX_) + abs(static_cast<int>(y) - pressY_);
      // V0.7: long press on the map (hold >= 650 ms without moving) -> waypoint menu
      if (!longPressFired_ && totalMove < kMapLongPressMovePx &&
          static_cast<uint32_t>(now - pressStartMs_) >= kMapLongPressMs) {
        longPressFired_ = true;
        pointerMap_ = false;  // stop pan tracking; the release will not pan
        openLongPressMenu(pressX_, pressY_, now);
        dirty_ = true;
        pressedPrev_ = pressed;
        return;
      }
      if (totalMove >= 5) {
        dragging_ = true;
        if (followGps_) {
          followGps_ = false;
          showToast("已关闭定位跟随", 900);
        }
        panByPixels(static_cast<int>(x) - lastX_, static_cast<int>(y) - lastY_, now);
        lastX_ = x;
        lastY_ = y;
      }
    } else if (pointerMap_ && dragging_) {
      panByPixels(static_cast<int>(x) - lastX_, static_cast<int>(y) - lastY_, now);
      lastX_ = x;
      lastY_ = y;
    }
  } else if (pressedPrev_) {
    if (dragging_) {
      dragging_ = false;
      viewDirty_ = true;
      lastViewChangeMs_ = now;
      dirty_ = true;
    }
    pointerMap_ = false;
    pointerControl_ = false;
  }
  pressedPrev_ = pressed;
}

void MapApp::logHeartbeat(uint32_t now) {
  const CacheStats& s = cache.stats();
  const GpsStatus gs = gps::status();
  const pps::Status ps = pps::status();
  const locmgr::Status ls = locmgr::status();
  const locmgr::LocationData& cur = ls.current;
  const bool locFix = ls.inputEnabled && ls.fixState != locmgr::FixState::NO_FIX;
  const GpsChannelInfo chUart = gps::channelInfo(GpsSource::UART);
  const GpsChannelInfo chBle = gps::channelInfo(GpsSource::BLE);
  char batlog[40];
  battery::logLine(batlog, sizeof(batlog));
  APPLOG("[HB] up=%lus page=%u zoom=%d center=%.5f,%.5f tf=%s pack=%d cache=%lu/%d hit=%lu miss=%lu load=%lu evict=%lu err=%lu/%lu/%lu pend=%d heap=%u psram=%u gps=%s fix=%d sat=%u ble=%d/%d state=%u saved=%d bat=%s\n",
         static_cast<unsigned long>((now - bootMs_) / 1000), static_cast<unsigned>(page_), zoom_,
         centerLon_, centerLat_, tf::mounted() ? tf::modeName() : "NONE", pack.loaded ? 1 : 0,
         static_cast<unsigned long>(cache.usedSlots()), mapcfg::kCacheSlots,
         static_cast<unsigned long>(s.hits), static_cast<unsigned long>(s.misses),
         static_cast<unsigned long>(s.loads), static_cast<unsigned long>(s.evictions),
         static_cast<unsigned long>(s.missingTiles), static_cast<unsigned long>(s.decodeFailures),
         static_cast<unsigned long>(s.ioErrors), pendingTiles_ ? 1 : 0,
         static_cast<unsigned>(ESP.getFreeHeap()), static_cast<unsigned>(ESP.getFreePsram()),
         locmgr::sourceName(ls.source), locFix ? 1 : 0,
         static_cast<unsigned>(cur.hasSatellites ? cur.satellites : 0),
         gs.bleConnected ? 1 : 0, gs.bleScanning ? 1 : 0, static_cast<unsigned>(gs.bleState), gs.bleHasSaved ? 1 : 0,
         batlog);
  APPLOG("[HB] pps=%s pulses=%lu median=%ldus dev=%+ldus glitch=%lu lost=%lu sync=%lu idle=%s | nmea chars=%lu ok=%lu bad=%lu\n",
         pps::stateName(ps.state), static_cast<unsigned long>(ps.pulseCount),
         static_cast<long>(ps.medianIntervalUs), static_cast<long>(ps.deviationUs),
         static_cast<unsigned long>(ps.glitchCount), static_cast<unsigned long>(ps.lostCount),
         static_cast<unsigned long>(ps.syncCount), ps.idleHigh ? "HIGH" : "LOW",
         static_cast<unsigned long>(gs.charsRx), static_cast<unsigned long>(gs.sentencesOk),
         static_cast<unsigned long>(gs.sentencesBad));
  char satsBuf[12];
  char hdopBuf[12];
  if (cur.hasSatellites) snprintf(satsBuf, sizeof(satsBuf), "%u", static_cast<unsigned>(cur.satellites));
  else strlcpy(satsBuf, "-", sizeof(satsBuf));
  if (cur.hasHdop) snprintf(hdopBuf, sizeof(hdopBuf), "%.1f", static_cast<double>(cur.hdop));
  else strlcpy(hdopBuf, "-", sizeof(hdopBuf));
  APPLOG("[HB] loc mode=%s input=%d src=%s state=%s age=%lums blend=%d sw=%lu jump=%.1fm sats=%s hdop=%s | ch gnss=%d ok=%lu bad=%lu phone=%d ok=%lu bad=%lu\n",
         locmgr::modeName(ls.mode), ls.inputEnabled ? 1 : 0, locmgr::sourceName(ls.source),
         locmgr::fixStateName(ls.fixState), static_cast<unsigned long>(ls.ageMs), ls.blended ? 1 : 0,
         static_cast<unsigned long>(ls.switchCount), static_cast<double>(ls.lastJumpM), satsBuf, hdopBuf,
         chUart.enabled ? 1 : 0, static_cast<unsigned long>(chUart.sentencesOk),
         static_cast<unsigned long>(chUart.sentencesBad), chBle.enabled ? 1 : 0,
         static_cast<unsigned long>(chBle.sentencesOk), static_cast<unsigned long>(chBle.sentencesBad));
  // V0.6 GPX track recorder heartbeat
  const trackmgr::Status ts = trackmgr::status();
  APPLOG("[HB] trk state=%s file=%s pts=%u elapsed=%lums dist=%.1fm jumps=%lu tf=%d hist=%d/%d partial=%d\n",
         trackmgr::stateName(ts.state), ts.file[0] ? ts.file : "-", static_cast<unsigned>(ts.points),
         static_cast<unsigned long>(ts.elapsedMs), ts.distanceM, static_cast<unsigned long>(ts.rejectedJumps),
         tf::mounted() ? 1 : 0, trackmgr::historyCount(), trackmgr::historyTotal(), trackmgr::partialCount());
  // V0.7 waypoints + straight-line navigation heartbeat
  const nav::NavData& nd = navMgr_.data();
  APPLOG("[HB] wp count=%u sel=%lu | nav state=%s tgt=%lu dist=%.1fm brg=%.0f arrow=%.0f course=%s src=%s\n",
         static_cast<unsigned>(wpman::count()), static_cast<unsigned long>(wpman::selectedId()),
         nav::stateName(nd.state), static_cast<unsigned long>(nd.targetId), nd.distanceM,
         static_cast<double>(nd.bearingDeg), static_cast<double>(nd.arrowRelDeg),
         nd.hasCourse ? "yes" : "n/a", locmgr::sourceName(nd.source));
  // V0.8 orientation / heading heartbeat
  const heading::Output& ho = headingFilter_.out();
  APPLOG("[HB] orient mode=%s rot=%.1f heading=%.0f has=%d moving=%d frozen=%d fallback=%d layer=%d\n",
         orientMode_ == OrientMode::COURSE_UP ? "COURSE_UP" : "NORTH_UP", mapRotDeg_,
         static_cast<double>(ho.headingDeg), ho.hasHeading ? 1 : 0, ho.moving ? 1 : 0, ho.frozen ? 1 : 0,
         ho.fallingBackNorth ? 1 : 0, mapLayerOk_ ? 1 : 0);
}

// ===========================================================================
// V0.8: map orientation (North Up / Course Up), heading smoothing, rotation
// ===========================================================================
mapmath::ViewTransform MapApp::currentView() const {
  mapmath::ViewTransform v;
  mapmath::viewMake(v, centerLon_, centerLat_, zoom_, mapRotDeg_, mapcfg::kMapCenterX, mapcfg::kMapCenterY);
  return v;
}

void MapApp::loadOrientPref() {
  orientMode_ = OrientMode::NORTH_UP;
  Preferences prefs;
  if (!prefs.begin(mapcfg::kNvsNamespace, true)) return;
  const uint8_t v = prefs.getUChar("rot_mode", 0);
  prefs.end();
  orientMode_ = (v == 1) ? OrientMode::COURSE_UP : OrientMode::NORTH_UP;
}

void MapApp::saveOrientPref() {
  Preferences prefs;
  if (!prefs.begin(mapcfg::kNvsNamespace, false)) return;
  prefs.putUChar("rot_mode", orientMode_ == OrientMode::COURSE_UP ? 1 : 0);
  prefs.end();
}

bool MapApp::ensureMapLayer() {
  if (mapLayerOk_) return true;
  if (mapLayerFail_) return false;
  mapLayer_.setColorDepth(16);
  mapLayer_.setPsram(true);
  if (mapLayer_.createSprite(mapcfg::kMapLayerMax, mapcfg::kMapLayerMax) == nullptr) {
    mapLayerFail_ = true;
    APPLOG("[MAP] rotated layer alloc FAILED %dx%d -> north-up fallback\n", mapcfg::kMapLayerMax,
           mapcfg::kMapLayerMax);
    showToast("旋转视图内存不足，暂用北朝上", 2200);
    return false;
  }
  mapLayerOk_ = true;
  APPLOG("[MAP] rotated layer ready %dx%d (%u bytes PSRAM)\n", mapcfg::kMapLayerMax, mapcfg::kMapLayerMax,
         static_cast<unsigned>(mapcfg::kMapLayerMax * mapcfg::kMapLayerMax * 2));
  return true;
}

void MapApp::toggleOrientMode(uint32_t now) {
  (void)now;
  orientMode_ = (orientMode_ == OrientMode::NORTH_UP) ? OrientMode::COURSE_UP : OrientMode::NORTH_UP;
  saveOrientPref();
  dirty_ = true;
  if (orientMode_ == OrientMode::NORTH_UP) {
    showToast("地图方向：北朝上（North Up）", 1400);
  } else {
    const heading::Output& ho = headingFilter_.out();
    if (!ho.hasHeading) {
      showToast("地图方向：航向上（暂无有效航向，暂按北朝上）", 2200);
    } else if (ho.fallingBackNorth) {
      showToast("地图方向：航向上（航向不可用，回北朝上中）", 2000);
    } else if (ho.frozen) {
      showToast("地图方向：航向上（低速/停车，保持上次航向）", 2000);
    } else {
      showToast("地图方向：航向上（Course Up）", 1400);
    }
  }
  APPLOG("[MAP] orient mode=%s\n", orientMode_ == OrientMode::COURSE_UP ? "COURSE_UP" : "NORTH_UP");
}

void MapApp::updateMapRotation(uint32_t now) {
  float targetRot = 0.0f;
  if (orientMode_ == OrientMode::COURSE_UP) {
    float r = 0.0f;
    if (heading::headingForCourseUp(headingFilter_.out(), r)) targetRot = r;
  }
  const double target = static_cast<double>(heading::normalizeDeg180(targetRot));
  const double diff = static_cast<double>(heading::normalizeDeg180(static_cast<float>(target - mapRotDeg_)));
  uint32_t dt = lastRotAnimMs_ ? static_cast<uint32_t>(now - lastRotAnimMs_) : 16;
  if (dt > 200) dt = 200;
  lastRotAnimMs_ = now;
  if (fabs(diff) > 0.05) {
    const double a = 1.0 - exp(-static_cast<double>(dt) / static_cast<double>(mapcfg::kRotAnimTimeConstMs));
    mapRotDeg_ = static_cast<double>(heading::normalizeDeg180(static_cast<float>(mapRotDeg_ + diff * a)));
    if (fabs(static_cast<double>(heading::normalizeDeg180(static_cast<float>(target - mapRotDeg_)))) < 0.05) {
      mapRotDeg_ = target;
    }
    if (page_ == Page::MAP) dirty_ = true;  // keep animating until settled
  } else {
    mapRotDeg_ = target;
  }

  // heading state transitions: log + repaint the status chip on the map page
  const heading::Output& ho = headingFilter_.out();
  if (orientMode_ == OrientMode::COURSE_UP) {
    if (ho.hasHeading != lastHfHas_) {
      APPLOG("[MAP] heading %s (heading=%.0f rot=%.1f)\n", ho.hasHeading ? "acquired" : "lost -> north up",
             static_cast<double>(ho.headingDeg), mapRotDeg_);
    } else if (ho.frozen != lastHfFrozen_ || ho.fallingBackNorth != lastHfFallback_) {
      APPLOG("[MAP] heading state frozen=%d fallback=%d heading=%.0f\n", ho.frozen ? 1 : 0,
             ho.fallingBackNorth ? 1 : 0, static_cast<double>(ho.headingDeg));
    }
    if (ho.hasHeading != lastHfHas_ || ho.frozen != lastHfFrozen_ || ho.fallingBackNorth != lastHfFallback_) {
      if (page_ == Page::MAP) dirty_ = true;
    }
  }
  lastHfHas_ = ho.hasHeading;
  lastHfFrozen_ = ho.frozen;
  lastHfFallback_ = ho.fallingBackNorth;
}

void MapApp::renderNow() {
  if (!canvasOk_) return;
  switch (page_) {
    case Page::MAP: renderMapPage(); break;
    case Page::LAYERS: renderLayersPage(); break;
    case Page::BOOKMARK: renderBookmarkPage(); break;
    case Page::SETTINGS: renderSettingsPage(); break;
    case Page::GPS: renderGpsPage(); break;
    case Page::GPS_CFG: renderGpsCfgPage(); break;
    case Page::TRACKS: renderTracksPage(); break;
    case Page::WAYPOINTS: renderWaypointsPage(); break;
    case Page::NAV: renderNavPage(); break;
    case Page::BT: renderBtPage(); break;
  }
  renderTopBar();
  renderBottomNav();
  if (toast_[0] && static_cast<int32_t>(millis() - toastUntil_) < 0) renderToast();
  canvas.pushSprite(&lcd, 0, 0);
  lcd.waitDMA();
}
