#pragma once

/*
 * Board profile for the ESP32-S3 N16R8 4.0-inch display board:
 * LCDWIKI ES3C40P 4.0" module on ESP32-S3 N16R8.
 *
 * Display : ST7796S 320x480 native, rotated to 480x320 landscape, SPI2 80MHz
 * Touch   : FT6336U, I2C address 0x38, 400kHz, polling mode
 * TF card : SDMMC 4-bit official pinout (verified in existing board projects)
 *           CLK=38 CMD=40 D0=39 D1=41 D2=48 D3=47
 */

#include <Arduino.h>

#if !defined(BOARD_LCDWIKI_ES3C40P)
#error "This build expects -DBOARD_LCDWIKI_ES3C40P in platformio.ini"
#endif

#define BOARD_PROFILE_NAME      "LCDWIKI ES3C40P 4.0\""

#define PIN_TFT_SCLK            12
#define PIN_TFT_MOSI            11
#define PIN_TFT_MISO            13
#define PIN_TFT_CS              10
#define PIN_TFT_DC              46
#define PIN_TFT_RST             -1
#define PIN_TFT_BL              45
#define PIN_TFT_BL_PWM          true

#define PIN_TP_SDA              16
#define PIN_TP_SCL              15
#define PIN_TP_INT              -1
#define PIN_TP_RST              18
#define TP_I2C_ADDRESS          0x38
#define TP_I2C_FREQUENCY        400000

#define PIN_SD_CLK              38
#define PIN_SD_CMD              40
#define PIN_SD_D0               39
#define PIN_SD_D1               41
#define PIN_SD_D2               48
#define PIN_SD_D3               47
#define SD_MMC_FREQUENCY        20000000
#define SD_MOUNT_POINT          "/sdcard"

#define LCD_SPI_HOST            SPI2_HOST
#define LCD_SPI_FREQ            80000000
#define LCD_BACKLIGHT_ON        HIGH

/* Battery voltage sense:
 * BAT+ -- R14 200K --+-- R15 200K -- GND, midpoint BAT_ADC -> GPIO9.
 * Divider ratio 200K/200K => battery voltage = pin voltage x 2.0.
 * GPIO9 (ADC1_CH8) is not used by LCD/touch/SDMMC/GPS UART. */
#define PIN_BAT_ADC             9
#define BAT_ADC_DIVIDER         2.0f

/* Optional TP4054 CHRG fly-wire to GPIO2 (open-drain, LOW = charging).
 * With INPUT_PULLUP an unconnected pin reads HIGH, so "charging" is only
 * reported when the wire is actually present. GPIO2 is otherwise unused. */
#define PIN_CHG_DETECT          2

#define BOARD_SCREEN_W          480
#define BOARD_SCREEN_H          320
