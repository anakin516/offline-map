#pragma once

#include <Arduino.h>

#include <LovyanGFX.hpp>

#include "board_lgfx.hpp"
#include "gps_input.h"
#include "heading_filter.h"
#include "location_manager.h"
#include "map_config.h"
#include "map_pack.h"
#include "nav_core.h"
#include "tf_storage.h"
#include "tile_cache.h"
#include "track_manager.h"
#include "waypoint_manager.h"

// V0.8 map orientation mode (persisted in NVS offline_map/rot_mode)
enum class OrientMode : uint8_t {
  NORTH_UP = 0,
  COURSE_UP = 1,
};

enum class Page : uint8_t {
  MAP = 0,
  LAYERS = 1,
  BOOKMARK = 2,
  SETTINGS = 3,
  GPS = 4,       // GPS dashboard (opened from the top-bar badge / MAP quick button)
  BT = 5,        // opened from SETTINGS > 蓝牙设备连接
  GPS_CFG = 6,   // NMEA input configuration, opened from the GPS dashboard
  TRACKS = 7,    // GPX track recorder + history (bottom nav "轨迹")
  WAYPOINTS = 8, // waypoint manager (bottom nav "航点")
  NAV = 9,       // straight-line navigation screen (opened from waypoint menu / list)
};

class MapApp {
public:
  void begin();
  void loop();

private:
  void handleTouch(uint32_t now);
  void handlePress(int x, int y, uint32_t now);
  void panByPixels(int dx, int dy, uint32_t now);
  void setPage(Page p);
  void zoomBy(int delta, uint32_t now);
  void resetView(uint32_t now);
  void persistView(bool announce);
  void restoreSavedView(uint32_t now);
  void retryTf(uint32_t now);
  void clearTileCache(uint32_t now);
  void selectGpsSource(GpsSource src);
  void applyLocationChannels(bool autoConnectBle);
  void ensurePhoneInput();
  void setLocationModeFromUi(locmgr::LocationMode m);
  void handleGpsPress(int x, int y, uint32_t now);
  void handleGpsCfgPress(int x, int y, uint32_t now);
  void handleTracksPress(int x, int y, uint32_t now);
  // V0.8 map orientation / heading
  mapmath::ViewTransform currentView() const;
  bool ensureMapLayer();
  void toggleOrientMode(uint32_t now);
  void updateMapRotation(uint32_t now);
  void loadOrientPref();
  void saveOrientPref();
  // V0.7 waypoints / navigation
  void renderWaypointsPage();
  void handleWaypointsPress(int x, int y, uint32_t now);
  void renderNavPage();
  void handleNavPress(int x, int y, uint32_t now);
  void renderWaypointOverlay();
  void renderNavLineOverlay();
  void renderMapModals();
  void handleMapModalPress(int x, int y, uint32_t now);
  void openLongPressMenu(int sx, int sy, uint32_t now);
  void closeMapModals();
  void createWaypointAtCurrent(uint32_t now);
  void createWaypointAtPoint(double lon, double lat, bool navigate, uint32_t now);
  void startNavigationTo(uint32_t id);
  void stopNavigation(bool clearPersisted);
  void handleWaypointDeleted(uint32_t id);
  void scrollToSelectedWaypoint();
  void clampWpOffset();
  int hitTestWaypoint(int x, int y);
  void openKeyboard(bool noteMode, uint32_t wpId);
  void handleKeyboardPress(int x, int y, uint32_t now);
  void renderKeyboardModal();
  bool fitToTrack(bool useHistory, uint32_t now);
  bool trackBounds(bool useHistory, double& west, double& south, double& east, double& north);
  void centerOnGps(uint32_t now, bool enableFollow);
  void handleBleAction(uint32_t now);
  void handleBtPagePress(int x, int y, uint32_t now);
  bool switchToBootloader();
  void clampView();
  void showToast(const char* text, uint32_t durationMs = 1500);
  void logHeartbeat(uint32_t now);

  void renderNow();
  void renderBootScreen();
  void renderMapPage();
  void renderMapTiles();
  void renderAttributionStrip();
  void renderZoomButtons();
  void renderGpsMarkerIfEnabled();
  void renderLayersPage();
  void renderBookmarkPage();
  void renderSettingsPage();
  void renderGpsPage();
  void renderGpsCfgPage();
  void renderTracksPage();
  void renderTrackOverlay();
  void renderOrientControl();
  void renderBtPage();
  void renderTopBar();
  void renderBottomNav();
  void renderToast();

  LGFX lcd;
  LGFX_Sprite canvas;
  MapPack pack;
  TileCache cache;
  tf::ScanResult scan;

  Page page_ = Page::MAP;
  bool lcdOk_ = false;
  bool canvasOk_ = false;
  bool cacheOk_ = false;

  double centerLon_ = 114.5149;
  double centerLat_ = 38.0428;
  int zoom_ = 12;

  bool savedValid_ = false;
  double savedLon_ = 0.0;
  double savedLat_ = 0.0;
  int savedZoom_ = 12;

  bool dirty_ = true;
  bool pendingTiles_ = false;
  bool pressedPrev_ = false;
  bool dragging_ = false;
  bool pointerMap_ = false;
  bool pointerControl_ = false;
  bool bootConfirm_ = false;
  uint32_t bootConfirmUntil_ = 0;
  int16_t pressX_ = 0;
  int16_t pressY_ = 0;
  int16_t lastX_ = 0;
  int16_t lastY_ = 0;

  bool viewDirty_ = false;
  bool followGps_ = false;
  uint32_t lastLocSeq_ = 0;
  locmgr::LocationSource lastLocSource_ = locmgr::LocationSource::NONE;
  locmgr::FixState lastLocState_ = locmgr::FixState::NO_FIX;
  uint32_t lastGpsUiRefreshMs_ = 0;
  uint32_t lastPpsUiRefreshMs_ = 0;
  // V0.6 track page / overlay state
  uint32_t lastTrackUiRefreshMs_ = 0;
  uint32_t lastTrackStateMs_ = 0;
  trackmgr::State lastTrackState_ = trackmgr::State::IDLE;
  size_t lastTrackPts_ = 0;
  size_t lastHistPts_ = 0;
  int lastHistSel_ = -1;
  bool lastHistVis_ = true;
  bool lastCurVisible_ = true;
  uint32_t trackDiscardArmUntil_ = 0;
  uint32_t trackDeleteArmUntil_ = 0;
  bool trackDetailOpen_ = false;
  // V0.7 waypoint / navigation UI state
  uint32_t pressStartMs_ = 0;
  bool longPressFired_ = false;
  bool wpMenuOpen_ = false;
  int wpMenuX_ = 0;
  int wpMenuY_ = 0;
  double wpMenuLon_ = 0.0;
  double wpMenuLat_ = 0.0;
  bool wpInfoOpen_ = false;
  uint32_t wpInfoId_ = 0;
  int wpInfoX_ = 0;
  int wpInfoY_ = 0;
  bool kbOpen_ = false;
  bool kbNoteMode_ = false;
  uint32_t kbWpId_ = 0;
  char kbBuf_[64] = "";
  int wpOffset_ = 0;
  uint32_t wpDeleteArmUntil_ = 0;
  nav::NavigationManager navMgr_;
  uint32_t lastNavUiMs_ = 0;
  nav::NavState lastNavState_ = nav::NavState::IDLE;
  // V0.8 orientation / heading smoothing
  OrientMode orientMode_ = OrientMode::NORTH_UP;
  double mapRotDeg_ = 0.0;                // current (eased) map rotation, 0 = north up
  heading::HeadingFilter headingFilter_;
  uint32_t lastRotAnimMs_ = 0;
  uint32_t lastHeadingLogMs_ = 0;
  bool lastHfHas_ = false;
  bool lastHfFrozen_ = false;
  bool lastHfFallback_ = false;
  LGFX_Sprite mapLayer_;                  // lazily allocated PSRAM layer for rotated tiles
  bool mapLayerOk_ = false;
  bool mapLayerFail_ = false;
  BleState lastBleState_ = BleState::IDLE;
  uint32_t lastBleRefreshMs_ = 0;
  bool lastPeerConnected_ = false;
  char lastPeerUi_[40] = "";
  uint32_t lastViewChangeMs_ = 0;
  uint32_t lastSaveMs_ = 0;
  uint32_t lastRenderMs_ = 0;
  uint32_t lastHeartbeatMs_ = 0;
  uint32_t bootMs_ = 0;
  uint32_t toastUntil_ = 0;
  char toast_[96] = "";
};
