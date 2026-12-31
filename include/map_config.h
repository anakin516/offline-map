#pragma once

#include <stdint.h>

namespace mapcfg {

static constexpr const char* kAppVersion = "0.8.0";
static constexpr const char* kAppBanner = "Offline Map V0.8.0 (Course Up/North Up + GPS heading smoothing + waypoints & navigation)";

static constexpr int kScreenW = 480;
static constexpr int kScreenH = 320;

static constexpr int kTopBarH = 28;
static constexpr int kBottomNavH = 44;
static constexpr int kAttrH = 18;
static constexpr int kMapViewTop = kTopBarH;
static constexpr int kMapViewBottom = kScreenH - kBottomNavH;
static constexpr int kMapCenterX = kScreenW / 2;
static constexpr int kMapCenterY = (kMapViewTop + kMapViewBottom) / 2;

static constexpr int kNavTabW = kScreenW / 6;   // V0.7: 6 tabs (地图/图层/轨迹/航点/收藏/设置)
static constexpr int kNavY = kScreenH - kBottomNavH;

static constexpr int kZoomBtnX = 430;
static constexpr int kZoomBtnW = 40;
static constexpr int kZoomBtnH = 38;
static constexpr int kZoomPlusY = 38;
static constexpr int kZoomMinusY = 82;
static constexpr int kZoomResetY = 126;

static constexpr int kBookmarkBtnY = 212;
static constexpr int kBookmarkBtnH = 38;
static constexpr int kBookmarkSaveX = 16;
static constexpr int kBookmarkRestoreX = 254;
static constexpr int kBookmarkBtnW = 210;

static constexpr int kSettingsBtnY = 98;
static constexpr int kSettingsBtnH = 30;
static constexpr int kSettingsRetryX = 12;
static constexpr int kSettingsRetryW = 144;
static constexpr int kSettingsResetX = 168;
static constexpr int kSettingsResetW = 144;
static constexpr int kSettingsClearX = 324;
static constexpr int kSettingsClearW = 144;

// Settings page BLE device entry button
static constexpr int kSettingsBleX = 12;
static constexpr int kSettingsBleY = 132;
static constexpr int kSettingsBleW = 456;
static constexpr int kSettingsBleH = 30;

// Settings page GPS input entry button (two status lines: source + PPS)
static constexpr int kSettingsGpsX = 12;
static constexpr int kSettingsGpsY = 166;
static constexpr int kSettingsGpsW = 456;
static constexpr int kSettingsGpsH = 40;
static constexpr int kSettingsGpsStatX = 190;   // right-side status column
static constexpr int kSettingsGpsStatW = 268;
static constexpr int kSettingsGpsStatY1 = 3;    // line 1 (source)
static constexpr int kSettingsGpsStatY2 = 20;   // line 2 (PPS)

// Settings page entry to the multi-firmware bootloader (app1 / ota_1)
static constexpr int kSettingsBootX = 12;
static constexpr int kSettingsBootY = 208;
static constexpr int kSettingsBootW = 456;
static constexpr int kSettingsBootH = 30;

// Settings page cache statistics panel (bottom of the page, above the nav bar)
static constexpr int kSettingsCacheX = 12;
static constexpr int kSettingsCacheY = 240;
static constexpr int kSettingsCacheW = 456;
static constexpr int kSettingsCacheH = 34;

// V0.6 settings page battery mode toggle (right side of the info line, above the buttons)
static constexpr int kSettingsBatModeX = 312;
static constexpr int kSettingsBatModeY = 73;
static constexpr int kSettingsBatModeW = 160;
static constexpr int kSettingsBatModeH = 22;

// GPS map locate button (under + / - / R)
static constexpr int kGpsLocBtnX = 430;
static constexpr int kGpsLocBtnY = 170;
static constexpr int kGpsLocBtnW = 40;
static constexpr int kGpsLocBtnH = 38;

// GPS dashboard quick entry on the MAP page (under the locate button)
static constexpr int kGpsDashBtnX = 430;
static constexpr int kGpsDashBtnY = 214;
static constexpr int kGpsDashBtnW = 40;
static constexpr int kGpsDashBtnH = 38;

// GPS dashboard layout (Page::GPS, 480x320, content between top bar 28 and nav 276)
static constexpr int kDashRow1Y = 32;
static constexpr int kDashRow1H = 28;
static constexpr int kDashStatX = 10;
static constexpr int kDashStatW = 96;
static constexpr int kDashSrcX = 112;
static constexpr int kDashSrcW = 78;
static constexpr int kDashModeX = 196;
static constexpr int kDashModeW = 60;
static constexpr int kDashModeGap = 4;
static constexpr int kDashMapX = 392;
static constexpr int kDashMapW = 80;

static constexpr int kDashCoordX = 10;
static constexpr int kDashCoordY = 64;
static constexpr int kDashCoordW = 300;
static constexpr int kDashCoordH = 64;
static constexpr int kDashUtcX = 316;
static constexpr int kDashUtcY = 64;
static constexpr int kDashUtcW = 154;
static constexpr int kDashUtcH = 64;

static constexpr int kDashRow3Y = 132;
static constexpr int kDashRow3H = 52;
static constexpr int kDashCardX0 = 12;
static constexpr int kDashCardW = 87;
static constexpr int kDashCardGap = 6;

static constexpr int kDashPpsX = 12;
static constexpr int kDashPpsY = 188;
static constexpr int kDashPpsW = 459;
static constexpr int kDashPpsH = 46;

static constexpr int kDashBtnY = 238;
static constexpr int kDashBtnH = 30;
static constexpr int kDashFollowX = 12;
static constexpr int kDashFollowW = 170;
static constexpr int kDashCenterX = 190;
static constexpr int kDashCenterW = 130;
static constexpr int kDashCfgX = 328;
static constexpr int kDashCfgW = 143;

// NMEA input configuration page (Page::GPS_CFG): back-to-dashboard button
static constexpr int kGpsCfgBackX = 392;
static constexpr int kGpsCfgBackY = 30;
static constexpr int kGpsCfgBackW = 80;
static constexpr int kGpsCfgBackH = 24;

// ---- V0.8 map orientation (Course Up / North Up) ----
static constexpr int kOrientBtnX = 8;
static constexpr int kOrientBtnY = 32;
static constexpr int kOrientBtnW = 72;
static constexpr int kOrientBtnH = 26;
static constexpr int kOrientChipX = 84;
static constexpr int kOrientChipY = 34;
static constexpr int kOrientChipH = 22;
static constexpr double kMapRotEpsDeg = 0.01;  // |rot| below this = North Up (unrotated fast path)
static constexpr int kMapLayerMax = 552;       // PSRAM intermediate layer for rotated tiles (552x552x2B ~ 609 KB)
static constexpr uint32_t kRotAnimTimeConstMs = 350;  // map rotation easing time constant

// ---- V0.7 waypoints / straight-line navigation ----
static constexpr uint32_t kMapLongPressMs = 650;     // long-press on the map (ms)
static constexpr int kMapLongPressMovePx = 5;        // max movement while holding (px)
static constexpr float kNavDefaultRadiusM = 30.0f;   // arrival radius default
static constexpr int kNavArriveConfirmSamples = 3;   // consecutive qualified 1 s samples
static constexpr float kNavMaxHdopForArrival = 5.0f;
static constexpr uint8_t kNavMinSatsForArrival = 4;

// long-press menu / waypoint info popup (MAP page modals, size fixed, clamped on screen)
static constexpr int kWpMenuW = 224;
static constexpr int kWpMenuH = 128;
static constexpr int kWpInfoW = 288;
static constexpr int kWpInfoH = 150;

// WAYPOINTS page (Page::WAYPOINTS, 480x320)
static constexpr int kWpBtn1Y = 56;
static constexpr int kWpBtn2Y = 88;
static constexpr int kWpBtnH = 28;
static constexpr int kWpNewX = 12;
static constexpr int kWpNewW = 150;
static constexpr int kWpNavX = 168;
static constexpr int kWpNavW = 112;
static constexpr int kWpRenameX = 286;
static constexpr int kWpRenameW = 86;
static constexpr int kWpNoteX = 378;
static constexpr int kWpNoteW = 86;
static constexpr int kWpCatX = 12;
static constexpr int kWpCatW = 150;
static constexpr int kWpDelX = 168;
static constexpr int kWpDelW = 112;
static constexpr int kWpMapX = 286;
static constexpr int kWpMapW = 86;
static constexpr int kWpListX = 10;
static constexpr int kWpListY = 122;
static constexpr int kWpListW = 424;
static constexpr int kWpRowH = 19;
static constexpr int kWpListRows = 6;
static constexpr int kWpScrollX = 438;
static constexpr int kWpScrollW = 34;
static constexpr int kWpScrollH = 26;
static constexpr int kWpScrollUpY = 122;
static constexpr int kWpScrollDnY = 210;
static constexpr int kWpDetailY = 238;

// NAV page (Page::NAV, 480x320, Garmin handheld style)
static constexpr int kNavArrowCx = 132;
static constexpr int kNavArrowCy = 124;
static constexpr int kNavArrowR = 52;
static constexpr int kNavBearingX = 252;
static constexpr int kNavCardsY = 198;
static constexpr int kNavCardsH = 46;
static constexpr int kNavCardX0 = 10;
static constexpr int kNavCardW = 110;
static constexpr int kNavCardGap = 6;
static constexpr int kNavBtnY = 248;
static constexpr int kNavBtnH = 26;

// ---- GPX track recorder / TRACKS page (Page::TRACKS, 480x320) ----
static constexpr int kTrkCardX = 10;
static constexpr int kTrkCardY = 32;
static constexpr int kTrkCardW = 460;
static constexpr int kTrkCardH = 58;
static constexpr int kTrkBadgeX = 18;
static constexpr int kTrkBadgeY = 38;
static constexpr int kTrkBadgeW = 108;
static constexpr int kTrkBadgeH = 24;
static constexpr int kTrkFileX = 132;
static constexpr int kTrkFileY = 42;
static constexpr int kTrkStatY = 66;
static constexpr int kTrkBtnY = 94;
static constexpr int kTrkBtnH = 28;
static constexpr int kTrkBtnStartX = 12;
static constexpr int kTrkBtnStartW = 112;
static constexpr int kTrkBtnPauseX = 130;
static constexpr int kTrkBtnPauseW = 96;
static constexpr int kTrkBtnStopX = 232;
static constexpr int kTrkBtnStopW = 96;
static constexpr int kTrkBtnDiscardX = 334;
static constexpr int kTrkBtnDiscardW = 134;
static constexpr int kTrkHistHeadY = 126;
static constexpr int kTrkListY = 142;
static constexpr int kTrkListRowH = 19;
static constexpr int kTrkListRows = 4;
static constexpr int kTrkLineY = 218;
static constexpr int kTrkActY = 236;
static constexpr int kTrkActH = 28;
static constexpr int kTrkActX0 = 12;
static constexpr int kTrkActW = 84;
static constexpr int kTrkActGap = 6;

// Map track overlay (DISPLAY ONLY - the GPX file, statistics and point counts are never affected)
// Drawing safety valves: with <= this many points in a track every point is
// drawn; only above it is a shape-preserving RDP simplification (pixel space)
// applied to the display list. Dragging uses a lower valve to stay fluid.
static constexpr size_t kTrackDrawMaxIdle = 700;
static constexpr size_t kTrackDrawMaxDrag = 250;
static constexpr uint32_t kTrackDiscardArmMs = 3000;  // second tap confirmation window
static constexpr uint32_t kTrackDeleteArmMs = 3000;

// GPS page layout (480x320, content between top bar 28 and bottom nav 276)
static constexpr int kGpsSrcY = 56;
static constexpr int kGpsSrcH = 30;
static constexpr int kGpsSrcX0 = 12;
static constexpr int kGpsSrcW = 108;
static constexpr int kGpsSrcGap = 8;
static constexpr int kGpsBaudX = 338;
static constexpr int kGpsBaudY = 90;
static constexpr int kGpsBaudW = 130;
static constexpr int kGpsBaudH = 28;
static constexpr int kGpsScanX = 372;
static constexpr int kGpsScanY = 122;
static constexpr int kGpsScanW = 96;
static constexpr int kGpsScanH = 28;
static constexpr int kGpsListY = 150;
static constexpr int kGpsListRowH = 19;
static constexpr int kGpsListRows = 4;
static constexpr int kGpsBtnY = 246;
static constexpr int kGpsBtnH = 28;
static constexpr int kGpsFollowX = 12;
static constexpr int kGpsFollowW = 220;
static constexpr int kGpsCenterX = 248;
static constexpr int kGpsCenterW = 220;

// Bluetooth device page layout
static constexpr int kBtStatusY = 64;
static constexpr int kBtBtnY = 82;
static constexpr int kBtBtnH = 32;
static constexpr int kBtScanX = 12;
static constexpr int kBtScanW = 130;
static constexpr int kBtDiscX = 150;
static constexpr int kBtDiscW = 118;
static constexpr int kBtReconnX = 276;
static constexpr int kBtReconnW = 124;
static constexpr int kBtForgetX = 408;
static constexpr int kBtForgetW = 60;
static constexpr int kBtListY = 120;
static constexpr int kBtListRowH = 27;
static constexpr int kBtListRows = 5;

static constexpr int kTileSize = 256;
static constexpr int kCacheSlots = 18;
static constexpr int kPngScratchBytes = 512 * 1024;
static constexpr int kMaxLoadsDragging = 1;
static constexpr int kMaxLoadsIdle = 2;
static constexpr uint32_t kRenderIntervalMs = 20;
static constexpr uint32_t kSaveDebounceMs = 900;
static constexpr uint32_t kHeartbeatMs = 5000;

static constexpr const char* kPackRootFs = "/maps/shijiazhuang";
static constexpr const char* kPackRootPosix = "/sdcard/maps/shijiazhuang";
static constexpr const char* kPackJsonFs = "/maps/shijiazhuang/map.json";
static constexpr const char* kPackJsonPosix = "/sdcard/maps/shijiazhuang/map.json";
static constexpr const char* kNvsNamespace = "offline_map";

static constexpr double kMinZoom = 8.0;
static constexpr double kMaxZoom = 16.0;
static constexpr bool kShowGpsMarker = true;

// GPS input hardware / timing
static constexpr int kGpsUartRxPin = 21;   // 3.3V TTL NMEA RX (free GPIO on this board)
static constexpr int kGpsUartTxPin = -1;   // receive only
static constexpr uint32_t kGpsUartDefaultBaud = 9600;

// LocationManager freshness / AUTO selection thresholds (V0.5)
static constexpr uint32_t kLocStaleMs = 3000;            // 3 s without update -> STALE (delayed)
static constexpr uint32_t kLocInvalidMs = 10000;         // 10 s without update -> source invalid
static constexpr uint32_t kLocQualityHoldMs = 5000;      // other source must be clearly better this long
static constexpr uint32_t kLocMinDwellMs = 5000;         // min dwell after a switch before quality switch
static constexpr uint32_t kLocSwitchValidCount = 2;      // new source needs this many valid fixes
static constexpr float kLocBlendMaxM = 100.0f;           // smooth switches up to this jump distance
static constexpr uint32_t kLocBlendMs = 2000;            // linear blend duration after a switch

// GPS PPS (1 pulse per second) input: module PIN5 -> GPIO14 (free pin on this
// board, verified against board_pins.h). 3.3V only: a 5V CMOS PPS needs a
// divider / level shifter before it reaches this pin.
static constexpr int kGpsPpsPin = 14;

}  // namespace mapcfg
