#include <Arduino.h>

#include "map_app.h"

namespace {

MapApp g_app;

}  // namespace

void setup() {
  g_app.begin();
}

void loop() {
  g_app.loop();
}
