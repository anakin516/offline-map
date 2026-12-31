#pragma once

/*
 * LovyanGFX configuration for the ESP32-S3 + ST7796S + FT6336U board.
 * ESP32-S3 + ST7796S 4.0" + FT6336U.
 */

#include <Arduino.h>
#include <LovyanGFX.hpp>
#include "board_pins.h"

class LGFX : public lgfx::LGFX_Device {
  lgfx::Bus_SPI     _bus_spi;
  lgfx::Panel_ST7796 _panel;
  lgfx::Touch_FT5x06 _touch;

  static lgfx::ILight* make_backlight() {
    auto bl = new lgfx::Light_PWM();
    auto cfg = bl->config();
    cfg.pin_bl      = PIN_TFT_BL;
    cfg.freq        = 12000;
    cfg.pwm_channel = 7;
    cfg.offset      = 0;
    cfg.invert      = false;
    bl->config(cfg);
    return bl;
  }

public:
  LGFX() {
    {
      auto cfg = _bus_spi.config();
      cfg.spi_host   = LCD_SPI_HOST;
      cfg.pin_sclk   = PIN_TFT_SCLK;
      cfg.pin_mosi   = PIN_TFT_MOSI;
      cfg.pin_miso   = PIN_TFT_MISO;
      cfg.pin_dc     = PIN_TFT_DC;
      cfg.spi_mode   = 0;
      cfg.spi_3wire  = false;
      cfg.freq_write = LCD_SPI_FREQ;
      cfg.freq_read  = 16000000;
      cfg.use_lock   = true;
      _bus_spi.config(cfg);
    }

    {
      auto cfg = _panel.config();
      cfg.pin_cs           = PIN_TFT_CS;
      cfg.pin_rst          = PIN_TFT_RST;
      cfg.memory_width     = 320;
      cfg.memory_height    = 480;
      cfg.panel_width      = 320;
      cfg.panel_height     = 480;
      cfg.offset_rotation  = 0;
      cfg.dummy_read_pixel = 8;
      cfg.readable         = true;
      cfg.invert           = true;
      cfg.rgb_order        = false;
      cfg.dlen_16bit       = false;
      cfg.bus_shared       = false;
      _panel.config(cfg);
      _panel.setRotation(1);
      _panel.light(make_backlight());
    }

    {
      auto cfg = _touch.config();
      cfg.x_min           = 0;
      cfg.x_max           = 319;
      cfg.y_min           = 0;
      cfg.y_max           = 479;
      cfg.pin_int         = PIN_TP_INT;
      cfg.pin_rst         = PIN_TP_RST;
      cfg.pin_sda         = PIN_TP_SDA;
      cfg.pin_scl         = PIN_TP_SCL;
      cfg.i2c_addr        = TP_I2C_ADDRESS;
      cfg.i2c_port        = 0;
      cfg.freq            = TP_I2C_FREQUENCY;
      cfg.offset_rotation = 0;
      cfg.bus_shared      = false;
      _touch.config(cfg);
    }

    setPanel(&_panel);
    panel()->setBus(&_bus_spi);
    panel()->touch(&_touch);
  }

  void setDisplayFlip(bool flip) {
    setRotation(flip ? 3 : 1);
  }
};
