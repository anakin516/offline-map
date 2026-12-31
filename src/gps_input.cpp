#include "gps_input.h"

#include <Arduino.h>
#include <Preferences.h>
#include <esp_timer.h>
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

#include <BLE.h>
#include <host/ble_gatt.h>
#include <host/ble_hs.h>
#include <host/ble_hs_mbuf.h>
#include <host/ble_uuid.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "app_log.h"
#include "gps_pps.h"
#include "location_manager.h"
#include "map_config.h"

// V0.5: two independent NMEA receive channels.
//   kChGnss  - UART (PG-131F on GPIO21)  -> LocationManager GNSS candidate
//   kChPhone - BLE  (phone NUS write / BLE NMEA bridge) -> PHONE candidate
// Both can run at the same time (LocationManager AUTO mode). Each channel has
// its own line buffer / parser state / counters / fix so one receiver can
// never corrupt the other one. The BLE stack itself is unchanged.
enum { kChGnss = 0, kChPhone = 1 };

struct ChannelState {
  char line[192];
  size_t lineLen = 0;
  GpsFix fix;
  bool hasAltitude = false;
  bool hasSpeed = false;
  bool hasCourse = false;
  float courseDeg = 0.0f;
  bool hasSats = false;
  bool hasHdop = false;
  bool hasUtc = false;
  uint32_t utcEpoch = 0;
  uint32_t sentencesOk = 0;
  uint32_t sentencesBad = 0;
  uint32_t charsRx = 0;
  uint32_t lastByteMs = 0;
  bool loggedFirstFix = false;
  bool loggedFirstLine = false;
  bool loggedFirstSentence = false;
};

namespace {

portMUX_TYPE g_bleMux = portMUX_INITIALIZER_UNLOCKED;

ChannelState g_ch[kChPhone + 1];
bool g_uartEnabled = false;
bool g_bleEnabled = false;
uint32_t g_baud = mapcfg::kGpsUartDefaultBaud;

// ---------------------------------------------------------------------------
// BLE receive ring (filled from BLE task, drained in main loop)
// ---------------------------------------------------------------------------
constexpr int kRingSize = 1024;
uint8_t g_ring[kRingSize];
volatile uint16_t g_ringHead = 0;
volatile uint16_t g_ringTail = 0;
uint32_t g_ringDrops = 0;

void ringPush(const uint8_t* data, size_t len) {
  portENTER_CRITICAL(&g_bleMux);
  for (size_t i = 0; i < len; ++i) {
    const uint16_t next = static_cast<uint16_t>((g_ringHead + 1) % kRingSize);
    if (next == g_ringTail) {
      g_ringDrops++;
      break;
    }
    g_ring[g_ringHead] = data[i];
    g_ringHead = next;
  }
  portEXIT_CRITICAL(&g_bleMux);
}

size_t ringPop(uint8_t* out, size_t maxLen) {
  size_t n = 0;
  portENTER_CRITICAL(&g_bleMux);
  while (n < maxLen && g_ringTail != g_ringHead) {
    out[n++] = g_ring[g_ringTail];
    g_ringTail = static_cast<uint16_t>((g_ringTail + 1) % kRingSize);
  }
  portEXIT_CRITICAL(&g_bleMux);
  return n;
}

// ---------------------------------------------------------------------------
// BLE state (all GATT / scanning work happens on g_bleTask)
// ---------------------------------------------------------------------------
enum BleCmdType : uint8_t {
  BLE_CMD_SCAN = 1,
  BLE_CMD_SCAN_STOP,
  BLE_CMD_CONNECT,
  BLE_CMD_DISCONNECT,
  BLE_CMD_FORGET,
  BLE_CMD_START_ADV,
};

// Board BLE peripheral name advertised for discovery from phone/PC Bluetooth lists
constexpr const char* kBleDeviceName = "OfflineMap";
// Nordic UART Service (NUS) UUIDs: lets generic BLE scanner/serial apps connect
// and send NMEA text to the board (RX char). Without any GATT service many
// phones/apps fail or immediately drop the connection during service discovery.
constexpr const char* kUartSvcUuid = "6e400001-b5a3-f393-e0a9-e50e24dcca9e";
constexpr const char* kUartRxUuid = "6e400002-b5a3-f393-e0a9-e50e24dcca9e";
constexpr const char* kUartTxUuid = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";

struct BleCmd {
  uint8_t type = 0;
  char addr[20] = "";
  char name[28] = "";
  uint8_t addrType = 0;
};

constexpr int kMaxBleDevices = 12;
GpsBleDevice g_devices[kMaxBleDevices];
int g_deviceCount = 0;

QueueHandle_t g_bleQueue = nullptr;
TaskHandle_t g_bleTask = nullptr;
volatile bool g_bleTaskAlive = false;

BLEClient g_client;
BLEScan g_scan;
BLEServer g_server;
BLECharacteristic g_rxChar;
BLECharacteristic g_txChar;
volatile bool g_peerConnected = false;
volatile bool g_advRestartPending = false;
volatile uint32_t g_advRetryMs = 0;
volatile uint16_t g_peerConnHandle = 0xFFFF;
volatile bool g_peerNamePending = false;
volatile uint32_t g_peerNameReqMs = 0;
char g_peerAddr[20] = "";
char g_peerName[32] = "";
volatile bool g_bleInitialized = false;
bool g_bleInitTried = false;  // worker task only
volatile bool g_bleScanning = false;
volatile bool g_bleConnected = false;
volatile bool g_bleScanDonePending = false;
volatile BleState g_bleState = BleState::IDLE;
volatile uint8_t g_bleEvent = 0;  // 1=disconnected, 2=connect failed
volatile uint8_t g_bleEventReason = 0;

char g_bleName[28] = "";
char g_bleAddr[20] = "";
char g_bleTargetAddr[20] = "";
char g_bleTargetName[28] = "";
char g_bleMsg[48] = "";

bool g_bleHasSaved = false;
char g_bleSavedAddr[20] = "";
char g_bleSavedName[28] = "";
uint8_t g_bleSavedType = 0;

char g_notice[72] = "";
volatile bool g_noticePending = false;

// worker-only retry bookkeeping
bool g_bleAutoRetry = false;
uint8_t g_bleRetryCount = 0;
uint32_t g_bleNextRetryMs = 0;
constexpr uint8_t kMaxAutoRetry = 5;
constexpr uint32_t kRetryDelayMs = 3000;

// UART (GNSS channel)
HardwareSerial g_uart(1);
bool g_uartStarted = false;

bool g_simActive = false;
bool g_simLoggedFirstFix = false;
double g_simLon = 114.5149;
double g_simLat = 38.0428;
uint32_t g_simStartMs = 0;
uint32_t g_simLastMs = 0;

ChannelState& chState(int ch) { return g_ch[ch]; }

// ---------------------------------------------------------------------------
// Small status helpers (all safe across UI / BLE task)
// ---------------------------------------------------------------------------
void setState(BleState st, const char* msg) {
  portENTER_CRITICAL(&g_bleMux);
  g_bleState = st;
  if (msg) strlcpy(g_bleMsg, msg, sizeof(g_bleMsg));
  portEXIT_CRITICAL(&g_bleMux);
}

void noticef(const char* fmt, ...) {
  char buf[72];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  portENTER_CRITICAL(&g_bleMux);
  strlcpy(g_notice, buf, sizeof(g_notice));
  g_noticePending = true;
  portEXIT_CRITICAL(&g_bleMux);
}

bool bleHasSavedSafe() {
  portENTER_CRITICAL(&g_bleMux);
  const bool v = g_bleHasSaved;
  portEXIT_CRITICAL(&g_bleMux);
  return v;
}

void savedSet(const char* addr, const char* name, uint8_t type) {
  portENTER_CRITICAL(&g_bleMux);
  g_bleHasSaved = true;
  strlcpy(g_bleSavedAddr, addr, sizeof(g_bleSavedAddr));
  strlcpy(g_bleSavedName, name, sizeof(g_bleSavedName));
  g_bleSavedType = type;
  portEXIT_CRITICAL(&g_bleMux);
}

bool loadBleConfig() {
  Preferences prefs;
  if (!prefs.begin(mapcfg::kNvsNamespace, true)) return false;
  char addr[20] = "";
  char name[28] = "";
  const size_t al = prefs.getString("ble_addr", addr, sizeof(addr));
  prefs.getString("ble_name", name, sizeof(name));
  const uint8_t type = prefs.getUChar("ble_type", 0);
  prefs.end();
  if (al < 17 || addr[0] == '\0') return false;
  g_bleHasSaved = true;
  strlcpy(g_bleSavedAddr, addr, sizeof(g_bleSavedAddr));
  strlcpy(g_bleSavedName, name, sizeof(g_bleSavedName));
  g_bleSavedType = type;
  return true;
}

bool saveBleConfig(const char* addr, const char* name, uint8_t type) {
  Preferences prefs;
  if (!prefs.begin(mapcfg::kNvsNamespace, false)) return false;
  const bool ok = prefs.putString("ble_addr", addr) > 0;
  prefs.putString("ble_name", name);
  prefs.putUChar("ble_type", type);
  prefs.end();
  return ok;
}

void clearBleConfig() {
  Preferences prefs;
  if (!prefs.begin(mapcfg::kNvsNamespace, false)) return;
  prefs.remove("ble_addr");
  prefs.remove("ble_name");
  prefs.remove("ble_type");
  prefs.end();
}

int deviceCountSafe() {
  portENTER_CRITICAL(&g_bleMux);
  const int n = g_deviceCount;
  portEXIT_CRITICAL(&g_bleMux);
  return n;
}

bool deviceCopySafe(int index, GpsBleDevice* out) {
  if (!out) return false;
  bool ok = false;
  portENTER_CRITICAL(&g_bleMux);
  if (index >= 0 && index < g_deviceCount) {
    *out = g_devices[index];
    ok = true;
  }
  portEXIT_CRITICAL(&g_bleMux);
  return ok;
}

// ---------------------------------------------------------------------------
// NMEA 0183 parser (GGA + RMC)
// ---------------------------------------------------------------------------
bool parseCoord(const char* value, const char* hemi, double& out) {
  if (!value || !*value || !hemi || !*hemi) return false;
  char* end = nullptr;
  const double raw = strtod(value, &end);
  if (end == value || raw < 0.0) return false;
  const int deg = static_cast<int>(raw / 100.0);
  const double minutes = raw - static_cast<double>(deg) * 100.0;
  if (minutes < 0.0 || minutes >= 60.0) return false;
  double d = static_cast<double>(deg) + minutes / 60.0;
  const char h = hemi[0];
  if (h == 'S' || h == 'W') {
    d = -d;
  } else if (h != 'N' && h != 'E') {
    return false;
  }
  if (!isfinite(d)) return false;
  out = d;
  return true;
}

bool parseTwoDigits(const char* s, int& out) {
  if (!s || s[0] < '0' || s[0] > '9' || s[1] < '0' || s[1] > '9') return false;
  out = (s[0] - '0') * 10 + (s[1] - '0');
  return true;
}

// RMC UTC time (hhmmss.ss) + date (ddmmyy) -> parts. Returns false when the
// fields are missing or out of range.
bool parseRmcParts(const char* timeField, const char* dateField, int& hh, int& mi, int& ss, int& dd, int& mo,
                   int& yy) {
  if (!timeField || !dateField) return false;
  if (strlen(timeField) < 6 || strlen(dateField) < 6) return false;
  if (!parseTwoDigits(timeField, hh) || !parseTwoDigits(timeField + 2, mi) || !parseTwoDigits(timeField + 4, ss)) {
    return false;
  }
  if (!parseTwoDigits(dateField, dd) || !parseTwoDigits(dateField + 2, mo) || !parseTwoDigits(dateField + 4, yy)) {
    return false;
  }
  if (hh < 0 || hh > 23 || mi < 0 || mi > 59 || ss < 0 || ss > 60) return false;
  if (mo < 1 || mo > 12 || dd < 1 || dd > 31) return false;
  return true;
}

int64_t daysFromCivil(int y, unsigned m, unsigned d) {
  y -= (m <= 2) ? 1 : 0;
  const int64_t era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = static_cast<unsigned>(y - era * 400);
  const unsigned doy = (153u * (m + (m > 2 ? -3u : 9u)) + 2u) / 5u + d - 1u;
  const unsigned doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
  return era * 146097 + static_cast<int64_t>(doe) - 719468;
}

uint32_t utcEpochFromParts(int hh, int mi, int ss, int dd, int mo, int year) {
  const int64_t days = daysFromCivil(year, static_cast<unsigned>(mo), static_cast<unsigned>(dd));
  return static_cast<uint32_t>(days * 86400LL + hh * 3600LL + mi * 60LL + ss);
}

int hexVal(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

bool validateChecksum(char* line) {
  char* star = strchr(line, '*');
  if (!star) return true;  // accept checksum-less sentences from simple bridges
  if (star[1] == '\0' || star[2] == '\0') return false;
  const int h1 = hexVal(star[1]);
  const int h2 = hexVal(star[2]);
  if (h1 < 0 || h2 < 0) return false;
  uint8_t calc = 0;
  for (const char* p = line + 1; p < star; ++p) calc ^= static_cast<uint8_t>(*p);
  if (calc != static_cast<uint8_t>((h1 << 4) | h2)) return false;
  *star = '\0';
  return true;
}

void noteValidFix(int ch, ChannelState& st) {
  if (st.loggedFirstFix) return;
  st.loggedFirstFix = true;
  APPLOG("[GPS] first fix src=%s lat=%.6f lon=%.6f sats=%u hdop=%.1f\n", ch == kChPhone ? "PHONE" : "GNSS",
         st.fix.lat, st.fix.lon, static_cast<unsigned>(st.fix.sats), static_cast<double>(st.fix.hdop));
}

// Channel fix -> LocationData. PHONE (BLE) never reports satellites / HDOP:
// the phone has no such data and its NMEA carries placeholder values (08/0.9),
// so those fields are marked unavailable instead of showing fake numbers.
locmgr::LocationData buildLocation(int ch, const ChannelState& st, uint32_t now) {
  locmgr::LocationData d;
  d.source = (ch == kChPhone) ? locmgr::LocationSource::PHONE : locmgr::LocationSource::GNSS;
  d.fixValid = st.fix.valid;
  d.latitude = st.fix.lat;
  d.longitude = st.fix.lon;
  d.hasAltitude = st.hasAltitude;
  d.altitudeM = st.fix.altitudeM;
  d.hasSpeed = st.hasSpeed;
  d.speedKmh = st.fix.speedKnots * 1.852f;
  d.hasCourse = st.hasCourse;
  d.courseDeg = st.courseDeg;
  if (ch == kChGnss) {
    d.hasSatellites = st.hasSats;
    d.satellites = st.hasSats ? st.fix.sats : 0;
    d.hasHdop = st.hasHdop;
    d.hdop = st.hasHdop ? st.fix.hdop : 0.0f;
  } else {
    d.hasSatellites = false;
    d.satellites = 0;
    d.hasHdop = false;
    d.hdop = 0.0f;
  }
  d.hasUtc = st.hasUtc;
  d.utcEpoch = st.utcEpoch;
  d.updatedMs = now;
  return d;
}

void pushChannel(int ch, const ChannelState& st, uint32_t now) {
  const locmgr::LocationData d = buildLocation(ch, st, now);
  if (ch == kChPhone) {
    locmgr::setPhoneLocation(d, now);
  } else {
    locmgr::setGnssLocation(d, now);
  }
}

void parseNmeaLine(int ch, ChannelState& st, char* line, uint32_t now) {
  // Trim whitespace and locate '$'
  while (*line == ' ' || *line == '\t' || *line == '\r') ++line;
  char* dollar = strchr(line, '$');
  if (!dollar) return;
  line = dollar;
  size_t len = strlen(line);
  if (len < 7) return;
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' || line[len - 1] == ' ')) {
    line[--len] = '\0';
  }
  if (!validateChecksum(line)) {
    st.sentencesBad++;
    return;
  }

  char* fields[24];
  int nf = 0;
  char* p = line;
  while (nf < 24) {
    fields[nf++] = p;
    char* comma = strchr(p, ',');
    if (!comma) break;
    *comma = '\0';
    p = comma + 1;
  }
  if (nf < 2) {
    st.sentencesBad++;
    return;
  }
  const char* type = line + 3;  // $GxXXX -> "XXX"
  const bool isGga = (strncmp(type, "GGA", 3) == 0);
  const bool isRmc = (strncmp(type, "RMC", 3) == 0);
  if (!isGga && !isRmc) return;  // ignore GSV/GSA/VTG etc.

  if (isGga) {
    if (nf < 10) {
      st.sentencesBad++;
      return;
    }
    const int quality = atoi(fields[6]);
    double lat = 0.0, lon = 0.0;
    const bool coordOk = parseCoord(fields[2], fields[3], lat) && parseCoord(fields[4], fields[5], lon);
    bool touched = false;
    if (quality > 0 && coordOk) {
      st.fix.valid = true;
      st.fix.lat = lat;
      st.fix.lon = lon;
      st.fix.quality = static_cast<uint8_t>(quality);
      st.hasSats = fields[7] && fields[7][0] != '\0';
      if (st.hasSats) st.fix.sats = static_cast<uint8_t>(atoi(fields[7]));
      st.hasHdop = fields[8] && fields[8][0] != '\0';
      if (st.hasHdop) st.fix.hdop = static_cast<float>(atof(fields[8]));
      st.hasAltitude = fields[9] && fields[9][0] != '\0';
      if (st.hasAltitude) st.fix.altitudeM = static_cast<float>(atof(fields[9]));
      st.fix.accuracyM = st.fix.hdop > 0.05f ? st.fix.hdop * 5.0f : 10.0f;
      st.fix.updatedMs = now;
      st.sentencesOk++;
      noteValidFix(ch, st);
      touched = true;
    } else if (quality == 0) {
      st.fix.valid = false;
      st.fix.updatedMs = now;
      st.sentencesOk++;
      touched = true;
    }
    if (touched) pushChannel(ch, st, now);
    return;
  }

  // RMC
  if (nf < 10) {
    st.sentencesBad++;
    return;
  }
  const char status = fields[2][0];
  int hh = 0, mi = 0, ss = 0, dd = 0, mo = 0, yy = 0;
  const bool haveUtc = parseRmcParts(fields[1], fields[9], hh, mi, ss, dd, mo, yy);
  if (haveUtc) {
    st.utcEpoch = utcEpochFromParts(hh, mi, ss, dd, mo, 2000 + yy);
    st.hasUtc = true;
    // RMC UTC feeds PPS / the system clock ONLY for the GNSS (UART) channel.
    // Phone (BLE) RMC never calls pps::noteRmcUtc: phone positioning must not
    // pollute the PPS statistics or the system clock.
    if (ch == kChGnss) {
      pps::noteRmcUtc(hh, mi, ss, dd, mo, 2000 + yy, status == 'A', esp_timer_get_time());
    }
  }
  bool touched = false;
  if (status == 'A') {
    double lat = 0.0, lon = 0.0;
    if (parseCoord(fields[3], fields[4], lat) && parseCoord(fields[5], fields[6], lon)) {
      st.fix.valid = true;
      st.fix.lat = lat;
      st.fix.lon = lon;
      st.hasSpeed = fields[7] && fields[7][0] != '\0';
      if (st.hasSpeed) st.fix.speedKnots = static_cast<float>(atof(fields[7]));
      st.hasCourse = fields[8] && fields[8][0] != '\0';
      if (st.hasCourse) {
        const float c = static_cast<float>(atof(fields[8]));
        if (c >= 0.0f && c < 360.0f) {
          st.courseDeg = c;
        } else {
          st.hasCourse = false;
        }
      }
      if (st.fix.accuracyM <= 0.0f) st.fix.accuracyM = 10.0f;
      st.fix.updatedMs = now;
      st.sentencesOk++;
      noteValidFix(ch, st);
      touched = true;
    }
  } else if (status == 'V') {
    st.fix.valid = false;
    st.fix.updatedMs = now;
    st.sentencesOk++;
    touched = true;
  }
  if (touched) pushChannel(ch, st, now);
}

// Best-effort read of the connected central's GAP Device Name (0x2A00).
// Runs on the NimBLE host task; stores name if readable, otherwise UI falls back to MAC.
int blePeerNameCb(uint16_t conn_handle, const struct ble_gatt_error* error, struct ble_gatt_attr* attr, void* arg) {
  (void)conn_handle;
  (void)arg;
  if (!attr || !attr->om) {
    if (error && error->status != 0 && error->status != BLE_HS_EDONE) {
      APPLOG("[BLE] peer GAP name read end status=%d (use MAC)\n", error->status);
    }
    return 0;
  }
  char nb[40] = "";
  uint16_t len = 0;
  if (ble_hs_mbuf_to_flat(attr->om, nb, sizeof(nb) - 1, &len) == 0 && len > 0) {
    nb[len] = '\0';
    for (uint16_t i = 0; i < len; ++i) {
      const unsigned char c = static_cast<unsigned char>(nb[i]);
      if (c < 0x20 || c == 0x7F) nb[i] = '\0';
    }
    if (nb[0] != '\0') {
      portENTER_CRITICAL(&g_bleMux);
      strlcpy(g_peerName, nb, sizeof(g_peerName));
      portEXIT_CRITICAL(&g_bleMux);
      APPLOG("[BLE] peer GAP name=\"%s\"\n", nb);
    }
  }
  return 0;
}

// ---------------------------------------------------------------------------
// BLE worker task
// ---------------------------------------------------------------------------
bool bleEnsureInit() {
  if (g_bleInitialized) return true;
  if (g_bleInitTried) return false;
  g_bleInitTried = true;
  BTStatus st = BLE.begin(kBleDeviceName);
  g_bleInitialized = static_cast<bool>(st);
  if (g_bleInitialized) {
    g_scan = BLE.getScan();
    // Peripheral role: advertise a fixed name so phones can discover this board
    // from their Bluetooth settings (phones do not advertise themselves to our scan).
    g_server = BLE.createServer();
    g_server.onConnect([](BLEServer&, const BLEConnInfo& conn) {
      g_peerConnected = true;
      g_advRestartPending = false;
      g_peerNamePending = true;
      g_peerNameReqMs = 0;
      const BTAddress addr = conn.getAddress();
      const String a = addr.toString(true);
      portENTER_CRITICAL(&g_bleMux);
      g_peerConnHandle = conn.getHandle();
      g_peerName[0] = '\0';
      strlcpy(g_peerAddr, a.c_str(), sizeof(g_peerAddr));
      portEXIT_CRITICAL(&g_bleMux);
      APPLOG("[BLE] peer connected to board (phone/PC) addr=%s handle=%u\n", a.c_str(),
             static_cast<unsigned>(conn.getHandle()));
    });
    g_server.onDisconnect([](BLEServer&, const BLEConnInfo&, uint8_t reason) {
      g_peerConnected = false;
      g_advRestartPending = true;
      g_advRetryMs = 0;
      g_peerNamePending = false;
      portENTER_CRITICAL(&g_bleMux);
      g_peerConnHandle = 0xFFFF;
      g_peerAddr[0] = '\0';
      g_peerName[0] = '\0';
      portEXIT_CRITICAL(&g_bleMux);
      APPLOG("[BLE] peer disconnected from board reason=%u, will re-advertise\n", static_cast<unsigned>(reason));
    });
    BLEService svc = g_server.createService(BLEUUID(kUartSvcUuid), 12);
    g_rxChar = svc.createCharacteristic(BLEUUID(kUartRxUuid), BLEProperty::Write | BLEProperty::WriteNR,
                                        BLEPermission::WriteOpen);
    g_txChar = svc.createCharacteristic(BLEUUID(kUartTxUuid), BLEProperty::Read | BLEProperty::Notify,
                                        BLEPermission::ReadOpen);
    g_txChar.setValue("Offline Map NMEA ready");
    g_rxChar.onWrite([](BLECharacteristic& chr, const BLEConnInfo&) {
      size_t len = 0;
      const uint8_t* data = chr.getValue(&len);
      if (data && len > 0) {
        ringPush(data, len);
        APPLOG("[BLE] phone/peer wrote %u bytes\n", static_cast<unsigned>(len));
      }
    });
    const BTStatus sst = g_server.start();
    BLEAdvertising adv = BLE.getAdvertising();
    adv.setName(kBleDeviceName);
    adv.setInterval(160, 240);
    adv.setScanResponse(true);
    const BTStatus ast = adv.start();
    APPLOG("[BLE] init ok=%d (%s) heap=%u server=%d svc_ok=%d adv_name=%s adv_ok=%d (%s)\n", static_cast<int>(st),
           st.toString(), static_cast<unsigned>(ESP.getFreeHeap()), static_cast<int>(sst),
           static_cast<int>(static_cast<bool>(svc)), kBleDeviceName, static_cast<int>(ast), ast.toString());
  } else {
    APPLOG("[BLE] init failed (%s) heap=%u\n", st.toString(), static_cast<unsigned>(ESP.getFreeHeap()));
  }
  if (!g_bleInitialized) {
    setState(BleState::FAILED, "蓝牙初始化失败");
    noticef("蓝牙初始化失败，内存不足？");
  }
  return g_bleInitialized;
}

void bleWorkerTick();
void bleDoScan();
void bleDoScanStop();
void bleDoConnect(const BleCmd& cmd, bool autoReconnect);
void bleDoDisconnect();
void bleDoForget();

void bleWorkerTask(void* arg) {
  (void)arg;
  g_bleTaskAlive = true;
  APPLOG("[BLE] worker task started\n");
  for (;;) {
    BleCmd cmd;
    if (g_bleQueue && xQueueReceive(g_bleQueue, &cmd, pdMS_TO_TICKS(100)) == pdTRUE) {
      switch (cmd.type) {
        case BLE_CMD_SCAN: bleDoScan(); break;
        case BLE_CMD_SCAN_STOP: bleDoScanStop(); break;
        case BLE_CMD_CONNECT: bleDoConnect(cmd, false); break;
        case BLE_CMD_DISCONNECT: bleDoDisconnect(); break;
        case BLE_CMD_FORGET: bleDoForget(); break;
        case BLE_CMD_START_ADV: (void)bleEnsureInit(); break;
        default: break;
      }
    }
    bleWorkerTick();
  }
}

void bleDoScan() {
  if (!bleEnsureInit()) return;
  if (g_bleConnected) {
    noticef("已连接，请先断开再扫描");
    return;
  }
  g_bleAutoRetry = false;
  g_scan.stop();
  portENTER_CRITICAL(&g_bleMux);
  g_deviceCount = 0;
  portEXIT_CRITICAL(&g_bleMux);
  g_bleScanDonePending = false;
  g_bleScanning = true;
  setState(BleState::SCANNING, "扫描中…");
  g_scan.setActiveScan(true);
  g_scan.setInterval(100);
  g_scan.setWindow(80);
  g_scan.setFilterDuplicates(false);
  g_scan.onResult([](const BLEAdvertisedDevice& dev) {
    String nm = dev.getName();
    if (nm.length() == 0) return;  // only named devices are actionable
    const BTAddress addr = dev.getAddress();
    const String addrStr = addr.toString(true);
    const int8_t rssi = dev.getRSSI();
    const int type = static_cast<int>(dev.getAddressType());
    portENTER_CRITICAL(&g_bleMux);
    int found = -1;
    for (int i = 0; i < g_deviceCount; ++i) {
      if (strcmp(g_devices[i].addr, addrStr.c_str()) == 0) {
        found = i;
        break;
      }
    }
    if (found < 0 && g_deviceCount < kMaxBleDevices) {
      found = g_deviceCount++;
      memset(&g_devices[found], 0, sizeof(GpsBleDevice));
      strlcpy(g_devices[found].addr, addrStr.c_str(), sizeof(g_devices[found].addr));
      memcpy(g_devices[found].addrRaw, addr.data(), 6);
      g_devices[found].addrType = static_cast<uint8_t>(type);
    }
    if (found >= 0) {
      strlcpy(g_devices[found].name, nm.c_str(), sizeof(g_devices[found].name));
      g_devices[found].rssi = rssi;
    }
    portEXIT_CRITICAL(&g_bleMux);
  });
  g_scan.onComplete([](BLEScan::Results&) {
    g_bleScanning = false;
    g_bleScanDonePending = true;
  });
  BTStatus st = g_scan.start(6000);
  if (!st) {
    g_bleScanning = false;
    setState(BleState::FAILED, "扫描启动失败");
    noticef("蓝牙扫描启动失败");
    APPLOG("[BLE] scan start failed: %s\n", st.toString());
  } else {
    APPLOG("[BLE] scan started (6s)\n");
  }
}

void bleDoScanStop() {
  if (g_bleScanning) {
    g_scan.stop();
    g_bleScanning = false;
  }
  if (g_bleState == BleState::SCANNING) setState(BleState::IDLE, "未连接");
  noticef("扫描已停止");
  APPLOG("[BLE] scan stopped\n");
}

void bleConnectFailed(bool autoReconnect) {
  const bool hasSaved = bleHasSavedSafe();
  if (autoReconnect) {
    if (!hasSaved || g_bleRetryCount >= kMaxAutoRetry) {
      g_bleAutoRetry = false;
      setState(BleState::FAILED, "自动重连失败");
      noticef("蓝牙自动重连失败，请检查设备");
      APPLOG("[BLE] auto reconnect failed after %u attempts\n", static_cast<unsigned>(g_bleRetryCount));
    } else {
      g_bleAutoRetry = true;
      g_bleNextRetryMs = millis() + kRetryDelayMs;
      setState(BleState::FAILED, "连接失败，稍后重试");
    }
  } else {
    noticef("蓝牙连接失败");
    if (hasSaved) {
      g_bleAutoRetry = true;
      g_bleRetryCount = 1;
      g_bleNextRetryMs = millis() + kRetryDelayMs;
      setState(BleState::FAILED, "连接失败，自动重试中…");
    } else {
      g_bleAutoRetry = false;
      setState(BleState::FAILED, "连接失败");
    }
  }
}

void bleDoConnect(const BleCmd& cmd, bool autoReconnect) {
  if (cmd.addr[0] == '\0') return;
  if (!bleEnsureInit()) return;
  if (g_bleConnected && strcmp(cmd.addr, g_bleAddr) == 0) {
    g_bleAutoRetry = false;
    setState(BleState::CONNECTED, "已连接");
    return;
  }
  if (g_bleScanning) {
    g_scan.stop();
    g_bleScanning = false;
  }
  g_bleScanDonePending = false;
  if (g_bleConnected && g_client) {
    g_client.disconnect();
    portENTER_CRITICAL(&g_bleMux);
    g_bleConnected = false;
    portEXIT_CRITICAL(&g_bleMux);
  }
  portENTER_CRITICAL(&g_bleMux);
  strlcpy(g_bleTargetAddr, cmd.addr, sizeof(g_bleTargetAddr));
  strlcpy(g_bleTargetName, cmd.name, sizeof(g_bleTargetName));
  portEXIT_CRITICAL(&g_bleMux);
  g_bleAutoRetry = false;
  if (!autoReconnect) g_bleRetryCount = 0;
  setState(BleState::CONNECTING, autoReconnect ? "自动重连中…" : "正在连接…");
  if (!autoReconnect) noticef("正在连接蓝牙设备…");
  APPLOG("[BLE] connecting %s (%s) type=%u auto=%d\n", cmd.name, cmd.addr,
         static_cast<unsigned>(cmd.addrType), autoReconnect ? 1 : 0);

  if (!g_client) {
    g_client = BLE.createClient();
    g_client.onDisconnect([](BLEClient&, const BLEConnInfo&, uint8_t reason) {
      portENTER_CRITICAL(&g_bleMux);
      g_bleConnected = false;
      portEXIT_CRITICAL(&g_bleMux);
      g_bleEventReason = reason;
      g_bleEvent = 1;
    });
    g_client.onConnectFail([](BLEClient&, int reason) {
      portENTER_CRITICAL(&g_bleMux);
      g_bleConnected = false;
      portEXIT_CRITICAL(&g_bleMux);
      g_bleEventReason = static_cast<uint8_t>(reason & 0xFF);
      g_bleEvent = 2;
    });
  }

  BTAddress parsed(cmd.addr);
  BTAddress addr(parsed.data(), static_cast<BTAddress::Type>(cmd.addrType));
  BTStatus st = g_client.connect(addr, 5000);
  if (!st) {
    APPLOG("[BLE] connect %s failed: %s\n", cmd.addr, st.toString());
    portENTER_CRITICAL(&g_bleMux);
    g_bleConnected = false;
    portEXIT_CRITICAL(&g_bleMux);
    bleConnectFailed(autoReconnect);
    return;
  }
  portENTER_CRITICAL(&g_bleMux);
  g_bleConnected = true;
  strlcpy(g_bleName, cmd.name, sizeof(g_bleName));
  strlcpy(g_bleAddr, cmd.addr, sizeof(g_bleAddr));
  portEXIT_CRITICAL(&g_bleMux);

  if (!autoReconnect) {
    if (!saveBleConfig(cmd.addr, cmd.name, cmd.addrType)) {
      APPLOG("[BLE] NVS save failed\n");
    }
    savedSet(cmd.addr, cmd.name, cmd.addrType);
  }

  BTStatus ds = g_client.discoverServices();
  if (!ds) APPLOG("[BLE] service discovery failed: %s\n", ds.toString());
  int subs = 0;
  const auto services = g_client.getServices();
  for (const auto& svc : services) {
    const BLEUUID su = svc.getUUID();
    if (su == BLEUUID(static_cast<uint16_t>(0x180F)) || su == BLEUUID(static_cast<uint16_t>(0x180A)) ||
        su == BLEUUID(static_cast<uint16_t>(0x1800))) continue;
    auto chars = svc.getCharacteristics();
    for (auto& chr : chars) {
      if (!chr.canNotify() && !chr.canIndicate()) continue;
      BLESubscription mode = BLESubscription::None;
      if (chr.canNotify()) mode |= BLESubscription::Notify;
      if (chr.canIndicate()) mode |= BLESubscription::Indicate;
      BTStatus ss = chr.subscribe(mode, [](BLERemoteCharacteristic&, const uint8_t* data, size_t len,
                                           BLESubscription) {
        if (data && len > 0) ringPush(data, len);
      });
      if (ss) ++subs;
    }
  }
  g_bleRetryCount = 0;
  g_bleAutoRetry = false;
  setState(BleState::CONNECTED, subs > 0 ? "已连接" : "已连接，无可订阅通知");
  APPLOG("[BLE] connected %s services=%u notify_chars=%d saved=%d\n", cmd.name,
         static_cast<unsigned>(services.size()), subs, bleHasSavedSafe() ? 1 : 0);
  if (subs > 0) {
    char nb[24];
    strlcpy(nb, cmd.name, sizeof(nb));
    noticef("蓝牙已连接：%s", nb);
  } else {
    noticef("蓝牙已连接，但设备无通知特征");
  }
}

void bleDoDisconnect() {
  g_bleAutoRetry = false;
  if (g_bleScanning) {
    g_scan.stop();
    g_bleScanning = false;
  }
  const bool wasConnected = g_bleConnected;
  if (g_bleConnected && g_client) g_client.disconnect();
  portENTER_CRITICAL(&g_bleMux);
  g_bleConnected = false;
  g_bleName[0] = '\0';
  g_bleAddr[0] = '\0';
  portEXIT_CRITICAL(&g_bleMux);
  setState(BleState::IDLE, "未连接");
  if (wasConnected) noticef("蓝牙已断开");
  APPLOG("[BLE] disconnected by user\n");
}

void bleDoForget() {
  bleDoDisconnect();
  clearBleConfig();
  portENTER_CRITICAL(&g_bleMux);
  g_bleHasSaved = false;
  g_bleSavedAddr[0] = '\0';
  g_bleSavedName[0] = '\0';
  portEXIT_CRITICAL(&g_bleMux);
  g_bleRetryCount = 0;
  g_bleAutoRetry = false;
  setState(BleState::IDLE, "未配置");
  noticef("已清除蓝牙保存配置");
  APPLOG("[BLE] saved config cleared\n");
}

void bleWorkerTick() {
  // Best-effort read of the central's GAP name shortly after it connects.
  if (g_peerNamePending && g_peerConnected) {
    if (g_peerNameReqMs == 0) {
      g_peerNameReqMs = millis() + 400;
    } else if (static_cast<int32_t>(millis() - g_peerNameReqMs) >= 0) {
      g_peerNamePending = false;
      static ble_uuid16_t nameUuid = BLE_UUID16_INIT(0x2A00);
      const uint16_t h = g_peerConnHandle;
      if (h != 0xFFFF) {
        const int rc = ble_gattc_read_by_uuid(h, 0x0001, 0xFFFF, &nameUuid.u, blePeerNameCb, nullptr);
        APPLOG("[BLE] peer GAP name read rc=%d\n", rc);
      }
    }
  }

  // Re-advertise after a phone/PC disconnects (done here in the worker task, not in the BLE callback).
  if (g_advRestartPending && !g_peerConnected && g_bleInitialized) {
    if (g_advRetryMs == 0 || static_cast<int32_t>(millis() - g_advRetryMs) >= 0) {
      const BTStatus st = BLE.startAdvertising();
      if (st) {
        g_advRestartPending = false;
        g_advRetryMs = 0;
        APPLOG("[BLE] re-advertising after peer disconnect\n");
      } else {
        g_advRetryMs = millis() + 2000;
      }
    }
  }

  if (g_bleScanDonePending) {
    g_bleScanDonePending = false;
    if (g_bleState == BleState::SCANNING) {
      const int cnt = deviceCountSafe();
      APPLOG("[BLE] scan complete, named devices=%d\n", cnt);
      setState(BleState::IDLE, "未连接");
      if (cnt > 0) {
        noticef("扫描完成，发现 %d 个设备", cnt);
      } else {
        noticef("未发现蓝牙设备");
      }
    }
  }

  if (!g_bleConnected && g_bleState == BleState::CONNECTED) {
    APPLOG("[BLE] link lost\n");
    setState(BleState::FAILED, "连接已断开");
    noticef("蓝牙连接已断开");
    if (bleHasSavedSafe()) {
      g_bleAutoRetry = true;
      g_bleRetryCount = 0;
      g_bleNextRetryMs = millis() + 2000;
    }
  }

  if (g_bleAutoRetry && !g_bleConnected && g_bleState == BleState::FAILED) {
    if (!bleHasSavedSafe()) {
      g_bleAutoRetry = false;
      return;
    }
    if (g_bleRetryCount >= kMaxAutoRetry) {
      g_bleAutoRetry = false;
      setState(BleState::FAILED, "自动重连失败");
      noticef("蓝牙自动重连失败，请检查设备");
      return;
    }
    if (static_cast<int32_t>(millis() - g_bleNextRetryMs) >= 0) {
      g_bleRetryCount++;
      BleCmd c;
      c.type = BLE_CMD_CONNECT;
      portENTER_CRITICAL(&g_bleMux);
      strlcpy(c.addr, g_bleSavedAddr, sizeof(c.addr));
      strlcpy(c.name, g_bleSavedName, sizeof(c.name));
      c.addrType = g_bleSavedType;
      portEXIT_CRITICAL(&g_bleMux);
      APPLOG("[BLE] auto reconnect %u/%u %s\n", static_cast<unsigned>(g_bleRetryCount),
             static_cast<unsigned>(kMaxAutoRetry), c.addr);
      bleDoConnect(c, true);
    }
  }
}

bool bleEnqueue(const BleCmd& cmd) {
  if (!g_bleQueue) return false;
  return xQueueSend(g_bleQueue, &cmd, 0) == pdTRUE;
}

void startBleTask() {
  if (g_bleQueue) return;
  g_bleQueue = xQueueCreate(6, sizeof(BleCmd));
  if (!g_bleQueue) {
    APPLOG("[BLE] queue create failed (heap=%u)\n", static_cast<unsigned>(ESP.getFreeHeap()));
    return;
  }
  if (xTaskCreatePinnedToCore(bleWorkerTask, "ble_gps", 8192, nullptr, 1, &g_bleTask, 1) != pdPASS) {
    APPLOG("[BLE] task create failed (heap=%u)\n", static_cast<unsigned>(ESP.getFreeHeap()));
    vQueueDelete(g_bleQueue);
    g_bleQueue = nullptr;
    g_bleTask = nullptr;
  }
}

void resetChannel(int ch) { g_ch[ch] = ChannelState{}; }

// Called from the UI task when the user wants BLE input without triggering
// an automatic scan/connect burst (e.g. while selecting a device to connect).
// V0.5: only enables the PHONE (BLE) receive channel; the GNSS (UART) channel
// is left untouched so AUTO / GNSS reception keeps running.
void enterBleSourceQuiet() {
  if (g_simActive) gps::stopSim();
  if (!g_bleEnabled) {
    g_bleEnabled = true;
    resetChannel(kChPhone);
    APPLOG("[GPS] channel PHONE(BLE) ON\n");
  }
}

}  // namespace

namespace gps {

void begin() {
  resetChannel(kChGnss);
  resetChannel(kChPhone);
  g_uartEnabled = false;
  g_bleEnabled = false;
  g_simActive = false;
  loadBleConfig();
  startBleTask();
  APPLOG("[GPS] input ready (V0.5 dual channel; LocationManager selects the source). UART RX=GPIO%d, BLE central=NimBLE task=%d adv_name=%s\n",
         mapcfg::kGpsUartRxPin, g_bleTaskAlive ? 1 : 0, kBleDeviceName);
  {
    BleCmd adv;
    adv.type = BLE_CMD_START_ADV;
    bleEnqueue(adv);  // boot-time BLE init + advertise so phones can find the board
  }
  if (g_bleHasSaved) {
    APPLOG("[GPS] saved BLE device %s (%s) -> auto reconnect when the PHONE channel is enabled\n", g_bleSavedName,
           g_bleSavedAddr);
  }
}

void feedNmeaCh(int ch, const char* data, size_t len) {
  if (!data || len == 0) return;
  ChannelState& st = chState(ch);
  st.charsRx += static_cast<uint32_t>(len);
  st.lastByteMs = millis();
  for (size_t i = 0; i < len; ++i) {
    const char c = data[i];
    if (c == '\r') continue;
    if (c == '\n') {
      if (st.lineLen > 0) {
        st.line[st.lineLen] = '\0';
        if (!st.loggedFirstLine) {
          st.loggedFirstLine = true;
          APPLOG("[GPS] first NMEA line [%s]: %.80s\n", ch == kChPhone ? "PHONE" : "GNSS", st.line);
        }
        parseNmeaLine(ch, st, st.line, millis());
        if (!st.loggedFirstSentence && st.sentencesOk > 0) {
          st.loggedFirstSentence = true;
          APPLOG("[GPS] first NMEA sentence parsed ok (src=%s)\n", ch == kChPhone ? "PHONE" : "GNSS");
        }
        st.lineLen = 0;
      }
      continue;
    }
    if (c == '$' && st.lineLen > 0) st.lineLen = 0;
    if (st.lineLen + 1 < sizeof(st.line)) {
      st.line[st.lineLen++] = c;
    } else {
      st.lineLen = 0;  // drop oversized garbage line
    }
  }
}

void feedNmea(const char* data, size_t len) {
  // Legacy entry point: feeds the GNSS (UART) channel.
  feedNmeaCh(kChGnss, data, len);
}

void cycleBaud(uint32_t now) {
  static const uint32_t kBauds[] = {4800, 9600, 19200, 38400};
  int idx = 0;
  for (int i = 0; i < 4; ++i) {
    if (kBauds[i] == g_baud) {
      idx = i;
      break;
    }
  }
  setBaud(kBauds[(idx + 1) % 4]);
  (void)now;
}

void setBaud(uint32_t baud) {
  if (baud < 1200 || baud > 115200) return;
  g_baud = baud;
  if (g_uartEnabled && g_uartStarted) {
    g_uart.end();
    g_uartStarted = false;
    g_uart.begin(g_baud, SERIAL_8N1, mapcfg::kGpsUartRxPin, mapcfg::kGpsUartTxPin);
    g_uartStarted = true;
    APPLOG("[GPS] UART restart baud=%lu\n", static_cast<unsigned long>(g_baud));
  }
}

uint32_t baud() { return g_baud; }

void setChannels(bool uart, bool ble) {
  const uint32_t now = millis();
  if (uart != g_uartEnabled) {
    g_uartEnabled = uart;
    resetChannel(kChGnss);
    if (uart) {
      g_uart.begin(g_baud, SERIAL_8N1, mapcfg::kGpsUartRxPin, mapcfg::kGpsUartTxPin);
      g_uartStarted = true;
      APPLOG("[GPS] channel GNSS(UART) ON baud=%lu rx=GPIO%d\n", static_cast<unsigned long>(g_baud),
             mapcfg::kGpsUartRxPin);
    } else {
      if (g_uartStarted) {
        g_uart.end();
        g_uartStarted = false;
      }
      locmgr::invalidateSource(locmgr::LocationSource::GNSS, now);
      APPLOG("[GPS] channel GNSS(UART) OFF\n");
    }
  }
  if (ble != g_bleEnabled) {
    g_bleEnabled = ble;
    resetChannel(kChPhone);
    if (ble) {
      APPLOG("[GPS] channel PHONE(BLE) ON\n");
    } else {
      locmgr::invalidateSource(locmgr::LocationSource::PHONE, now);
      if (g_bleConnected || g_bleScanning || g_bleState == BleState::CONNECTING) {
        BleCmd c;
        c.type = BLE_CMD_DISCONNECT;
        bleEnqueue(c);
      }
      APPLOG("[GPS] channel PHONE(BLE) OFF\n");
    }
  }
}

bool channelEnabled(GpsSource src) {
  switch (src) {
    case GpsSource::UART: return g_uartEnabled;
    case GpsSource::BLE: return g_bleEnabled;
    case GpsSource::SIM: return g_simActive;
    default: return false;
  }
}

GpsChannelInfo channelInfo(GpsSource src) {
  GpsChannelInfo out;
  const int ch = (src == GpsSource::BLE) ? kChPhone : (src == GpsSource::UART ? kChGnss : -1);
  if (ch < 0) return out;
  const ChannelState& st = g_ch[ch];
  out.fix = st.fix;
  out.enabled = (ch == kChPhone) ? g_bleEnabled : g_uartEnabled;
  out.sentencesOk = st.sentencesOk;
  out.sentencesBad = st.sentencesBad;
  out.charsRx = st.charsRx;
  out.lastByteMs = st.lastByteMs;
  return out;
}

void stopSim() {
  if (!g_simActive) return;
  g_simActive = false;
  g_simLastMs = 0;
  locmgr::invalidateSource(locmgr::LocationSource::SIM, millis());
  APPLOG("[GPS] source=SIM stopped\n");
}

void setSource(GpsSource src) {
  if (src == GpsSource::SIM) return;  // legacy: SIM is started through startSim()
  stopSim();
  if (src == GpsSource::UART) {
    setChannels(true, false);
    APPLOG("[GPS] source=UART baud=%lu rx=GPIO%d\n", static_cast<unsigned long>(g_baud),
           mapcfg::kGpsUartRxPin);
  } else if (src == GpsSource::BLE) {
    setChannels(false, true);
    APPLOG("[GPS] source=BLE (NMEA over GATT notify)\n");
    if (g_bleHasSaved) {
      BleCmd c;
      c.type = BLE_CMD_CONNECT;
      portENTER_CRITICAL(&g_bleMux);
      strlcpy(c.addr, g_bleSavedAddr, sizeof(c.addr));
      strlcpy(c.name, g_bleSavedName, sizeof(c.name));
      c.addrType = g_bleSavedType;
      portEXIT_CRITICAL(&g_bleMux);
      bleEnqueue(c);
    } else {
      BleCmd c;
      c.type = BLE_CMD_SCAN;
      bleEnqueue(c);
    }
  } else {
    setChannels(false, false);
    APPLOG("[GPS] source=OFF\n");
  }
}

GpsSource source() {
  if (g_simActive) return GpsSource::SIM;
  if (g_uartEnabled && !g_bleEnabled) return GpsSource::UART;
  if (g_bleEnabled && !g_uartEnabled) return GpsSource::BLE;
  if (g_uartEnabled && g_bleEnabled) return GpsSource::BLE;  // legacy API has no dual value
  return GpsSource::OFF;
}

const char* sourceName(GpsSource src) {
  switch (src) {
    case GpsSource::UART: return "UART";
    case GpsSource::BLE: return "BLE";
    case GpsSource::SIM: return "SIM";
    default: return "OFF";
  }
}

const char* sourceNameCn(GpsSource src) {
  switch (src) {
    case GpsSource::UART: return "串口";
    case GpsSource::BLE: return "蓝牙";
    case GpsSource::SIM: return "模拟";
    default: return "关闭";
  }
}

bool fresh(uint32_t now, uint32_t maxAgeMs) {
  const GpsFix f = fix();
  if (!f.valid) return false;
  const int32_t age = static_cast<int32_t>(now - f.updatedMs);
  return age >= 0 && static_cast<uint32_t>(age) <= maxAgeMs;
}

GpsFix fix() {
  if (g_uartEnabled && g_bleEnabled) {
    return (static_cast<int32_t>(g_ch[kChGnss].fix.updatedMs - g_ch[kChPhone].fix.updatedMs) >= 0)
               ? g_ch[kChGnss].fix
               : g_ch[kChPhone].fix;
  }
  if (g_bleEnabled) return g_ch[kChPhone].fix;
  return g_ch[kChGnss].fix;
}

GpsStatus status() {
  GpsStatus s;
  s.source = source();
  s.uartBaud = g_baud;
  s.bleInitialized = g_bleInitialized;
  s.bleScanning = g_bleScanning;
  portENTER_CRITICAL(&g_bleMux);
  s.bleConnected = g_bleConnected;
  s.bleState = g_bleState;
  strlcpy(s.bleName, g_bleName, sizeof(s.bleName));
  strlcpy(s.bleAddr, g_bleAddr, sizeof(s.bleAddr));
  strlcpy(s.bleTargetAddr, g_bleTargetAddr, sizeof(s.bleTargetAddr));
  strlcpy(s.bleTargetName, g_bleTargetName, sizeof(s.bleTargetName));
  strlcpy(s.bleMsg, g_bleMsg, sizeof(s.bleMsg));
  s.bleHasSaved = g_bleHasSaved;
  strlcpy(s.bleSavedAddr, g_bleSavedAddr, sizeof(s.bleSavedAddr));
  strlcpy(s.bleSavedName, g_bleSavedName, sizeof(s.bleSavedName));
  s.peerConnected = g_peerConnected;
  strlcpy(s.peerAddr, g_peerAddr, sizeof(s.peerAddr));
  strlcpy(s.peerName, g_peerName, sizeof(s.peerName));
  portEXIT_CRITICAL(&g_bleMux);
  s.bleRetry = g_bleRetryCount;
  s.bleTaskAlive = g_bleTaskAlive;
  s.sentencesOk = g_ch[kChGnss].sentencesOk + g_ch[kChPhone].sentencesOk;
  s.sentencesBad = g_ch[kChGnss].sentencesBad + g_ch[kChPhone].sentencesBad;
  s.charsRx = g_ch[kChGnss].charsRx + g_ch[kChPhone].charsRx;
  s.simActive = g_simActive;
  s.lastByteMs = (g_ch[kChGnss].lastByteMs >= g_ch[kChPhone].lastByteMs) ? g_ch[kChGnss].lastByteMs
                                                                        : g_ch[kChPhone].lastByteMs;
  return s;
}

void startSim(double lon, double lat) {
  if (!isfinite(lon) || !isfinite(lat)) return;
  setChannels(false, false);  // bench simulation is exclusive, like V0.4.0
  g_simLon = lon;
  g_simLat = lat;
  g_simStartMs = millis();
  g_simLastMs = 0;
  g_simActive = true;
  g_simLoggedFirstFix = false;
  locmgr::invalidateSource(locmgr::LocationSource::SIM, millis());
  APPLOG("[GPS] source=SIM around %.6f,%.6f\n", lon, lat);
}

void poll(uint32_t now) {
  // GNSS channel: UART bytes
  if (g_uartEnabled && g_uartStarted) {
    uint8_t buf[64];
    int avail = g_uart.available();
    while (avail-- > 0) {
      const int n = g_uart.read(buf, sizeof(buf));
      if (n <= 0) break;
      feedNmeaCh(kChGnss, reinterpret_cast<const char*>(buf), static_cast<size_t>(n));
      if (g_uart.available() <= 0) break;
    }
  }

  // PHONE channel: BLE ring (BLE NMEA bridge or phone/PC write to the board's RX characteristic)
  if (g_ringHead != g_ringTail) {
    uint8_t buf[96];
    const size_t n = ringPop(buf, sizeof(buf));
    if (n > 0) {
      if (g_bleEnabled) {
        feedNmeaCh(kChPhone, reinterpret_cast<const char*>(buf), n);
      } else {
        g_ringDrops += static_cast<uint32_t>(n);  // PHONE channel disabled: drop
      }
    }
  }

  // SIM bench drift: ~60 m circle around start point, 2 Hz
  if (g_simActive) {
    if (g_simLastMs == 0 || (now - g_simLastMs) >= 500) {
      const float t = static_cast<float>(now - g_simStartMs) / 1000.0f;
      const float ang = t * 0.35f;
      const double dLat = 0.00055 * cosf(ang);
      const double dLon = 0.00070 * sinf(ang) / cos(g_simLat * 3.14159265358979 / 180.0);
      locmgr::LocationData d;
      d.source = locmgr::LocationSource::SIM;
      d.fixValid = true;
      d.latitude = g_simLat + dLat;
      d.longitude = g_simLon + dLon;
      d.hasSatellites = true;
      d.satellites = 9;
      d.hasHdop = true;
      d.hdop = 1.1f;
      d.updatedMs = now;
      locmgr::setSimLocation(d, now);
      g_simLastMs = now;
      if (!g_simLoggedFirstFix) {
        g_simLoggedFirstFix = true;
        APPLOG("[GPS] first fix src=SIM lat=%.6f lon=%.6f sats=9 hdop=1.1\n", d.latitude, d.longitude);
      }
    }
  }

  const uint8_t ev = g_bleEvent;
  if (ev != 0) {
    g_bleEvent = 0;
    if (ev == 1) {
      APPLOG("[BLE] disconnected event reason=%u\n", static_cast<unsigned>(g_bleEventReason));
    } else {
      APPLOG("[BLE] connect failed event reason=%u\n", static_cast<unsigned>(g_bleEventReason));
    }
  }
}

bool bleRequestScan() {
  startBleTask();
  if (!g_bleQueue) return false;
  enterBleSourceQuiet();
  BleCmd c;
  c.type = BLE_CMD_SCAN;
  return bleEnqueue(c);
}

void bleRequestScanStop() {
  BleCmd c;
  c.type = BLE_CMD_SCAN_STOP;
  bleEnqueue(c);
}

bool bleRequestConnect(int index) {
  startBleTask();
  GpsBleDevice dev;
  if (!deviceCopySafe(index, &dev)) return false;
  if (!g_bleQueue) return false;
  enterBleSourceQuiet();
  BleCmd c;
  c.type = BLE_CMD_CONNECT;
  strlcpy(c.addr, dev.addr, sizeof(c.addr));
  strlcpy(c.name, dev.name, sizeof(c.name));
  c.addrType = dev.addrType;
  return bleEnqueue(c);
}

bool bleRequestConnectSaved() {
  startBleTask();
  if (!g_bleQueue) return false;
  BleCmd c;
  portENTER_CRITICAL(&g_bleMux);
  const bool has = g_bleHasSaved;
  if (has) {
    strlcpy(c.addr, g_bleSavedAddr, sizeof(c.addr));
    strlcpy(c.name, g_bleSavedName, sizeof(c.name));
    c.addrType = g_bleSavedType;
  }
  portEXIT_CRITICAL(&g_bleMux);
  if (!has) return false;
  enterBleSourceQuiet();
  c.type = BLE_CMD_CONNECT;
  return bleEnqueue(c);
}

void bleRequestDisconnect() {
  BleCmd c;
  c.type = BLE_CMD_DISCONNECT;
  bleEnqueue(c);
}

void bleRequestForgetSaved() {
  BleCmd c;
  c.type = BLE_CMD_FORGET;
  bleEnqueue(c);
}

bool bleTakeNotice(char* out, size_t outLen) {
  if (!out || outLen == 0) return false;
  bool has = false;
  portENTER_CRITICAL(&g_bleMux);
  if (g_noticePending) {
    strlcpy(out, g_notice, outLen);
    g_noticePending = false;
    has = true;
  }
  portEXIT_CRITICAL(&g_bleMux);
  return has;
}

int bleDeviceCount() { return deviceCountSafe(); }

GpsBleDevice bleDevice(int index) {
  GpsBleDevice out;
  deviceCopySafe(index, &out);
  return out;
}

bool bleConnected() { return g_bleConnected; }
bool bleScanning() { return g_bleScanning; }

}  // namespace gps
