#pragma once

#include <stddef.h>
#include <stdint.h>

/*
 * GPS position input for Offline Map.
 *
 * Sources:
 *   OFF  - no receiver
 *   UART - NMEA 0183 GGA/RMC on a hardware UART (default RX GPIO21, 3.3V TTL)
 *   BLE  - NMEA 0183 GGA/RMC streamed over BLE GATT notifications from a
 *          generic BLE-UART / NMEA bridge (ESP32-S3 has BLE only, no Classic BT)
 *   SIM  - clearly labelled bench-test fix drifting around the map center
 *
 * BLE scanning / connecting runs on a dedicated FreeRTOS task so the UI loop
 * (touch, tile rendering) never blocks. The selected device MAC is persisted
 * in NVS and reconnected automatically on boot.
 *
 * NOTE: Some handheld radios do not expose GPS data over Bluetooth, or use
 * Bluetooth only for audio accessories. Use a standard NMEA 0183 UART output
 * or a generic BLE-UART bridge; no proprietary radio protocol is parsed here.
 */

enum class GpsSource : uint8_t {
  OFF = 0,
  UART = 1,
  BLE = 2,
  SIM = 3,
};

enum class BleState : uint8_t {
  IDLE = 0,
  SCANNING,
  CONNECTING,
  CONNECTED,
  FAILED,
};

struct GpsFix {
  bool valid = false;
  double lon = 0.0;
  double lat = 0.0;
  float accuracyM = 0.0f;
  float hdop = 0.0f;
  float altitudeM = 0.0f;
  float speedKnots = 0.0f;
  uint8_t sats = 0;
  uint8_t quality = 0;
  uint32_t updatedMs = 0;
};

struct GpsStatus {
  GpsSource source = GpsSource::OFF;
  uint32_t uartBaud = 9600;
  bool bleInitialized = false;
  bool bleScanning = false;
  bool bleConnected = false;
  BleState bleState = BleState::IDLE;
  char bleName[28] = "";
  char bleAddr[20] = "";
  char bleTargetAddr[20] = "";
  char bleTargetName[28] = "";
  char bleMsg[48] = "";
  bool bleHasSaved = false;
  char bleSavedAddr[20] = "";
  char bleSavedName[28] = "";
  uint8_t bleRetry = 0;
  bool bleTaskAlive = false;
  bool peerConnected = false;   // a phone/PC central is connected to our GATT server
  char peerAddr[20] = "";
  char peerName[32] = "";
  uint32_t sentencesOk = 0;
  uint32_t sentencesBad = 0;
  uint32_t charsRx = 0;
  bool simActive = false;
  uint32_t lastByteMs = 0;
};

struct GpsBleDevice {
  char name[28] = "";
  char addr[20] = "";
  int8_t rssi = -127;
  uint8_t addrRaw[6] = {0};
  uint8_t addrType = 0;
};

// V0.5: per-channel receive statistics (GNSS = UART, PHONE = BLE).
struct GpsChannelInfo {
  GpsFix fix;
  bool enabled = false;
  uint32_t sentencesOk = 0;
  uint32_t sentencesBad = 0;
  uint32_t charsRx = 0;
  uint32_t lastByteMs = 0;
};

// Bench-only switch (default 0, never set in the delivered build): start in
// GNSS (UART) mode at boot so positioning can be verified without touching
// the UI. Build with PLATFORMIO_BUILD_FLAGS=-DGPS_BOOT_SOURCE_UART=1.
#ifndef GPS_BOOT_SOURCE_UART
#define GPS_BOOT_SOURCE_UART 0
#endif

namespace gps {

void begin();
void poll(uint32_t now);

// V0.5 dual-channel receive: GNSS (UART GPIO21) and PHONE (BLE) can run at
// the same time (AUTO mode). LocationManager decides which one is used.
void setChannels(bool uart, bool ble);
bool channelEnabled(GpsSource src);       // UART / BLE / SIM
GpsChannelInfo channelInfo(GpsSource src);
void stopSim();

// Source selection
void setSource(GpsSource src);
GpsSource source();
const char* sourceName(GpsSource src);
const char* sourceNameCn(GpsSource src);
bool fresh(uint32_t now, uint32_t maxAgeMs);
void setBaud(uint32_t baud);
void cycleBaud(uint32_t now);
uint32_t baud();

// Data & status
GpsFix fix();
GpsStatus status();
void feedNmea(const char* data, size_t len);

// Bench simulation (clearly labelled SIM in the UI)
void startSim(double lon, double lat);

// BLE central control (all asynchronous; work runs on a background task)
bool bleRequestScan();
void bleRequestScanStop();
bool bleRequestConnect(int index);      // select a scanned device, save MAC, connect
bool bleRequestConnectSaved();          // reconnect the saved device
void bleRequestDisconnect();
void bleRequestForgetSaved();
bool bleTakeNotice(char* out, size_t outLen);  // one-shot UI toast/notice
int bleDeviceCount();
GpsBleDevice bleDevice(int index);
bool bleConnected();
bool bleScanning();

}  // namespace gps
