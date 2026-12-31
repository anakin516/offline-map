#pragma once

#include <Arduino.h>

#define APPLOG(...) do { Serial.printf(__VA_ARGS__); } while (0)
