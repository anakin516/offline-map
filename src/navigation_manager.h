#pragma once

#include <stdint.h>

/*
 * Device-side persistence for navigation settings (NVS, namespace offline_map).
 *   nav_tgt : uint32 waypoint id of the active navigation target (0 = none)
 *   nav_rad : uint8 arrival radius selection (0 = 30 m, 1 = 50 m, 2 = 100 m)
 */

namespace navstore {

uint32_t loadTargetId();
void saveTargetId(uint32_t id);

uint8_t loadRadiusSel();
void saveRadiusSel(uint8_t sel);
float radiusFromSel(uint8_t sel);   // 30 / 50 / 100 m
uint8_t nextRadiusSel(uint8_t sel); // cycles 0 -> 1 -> 2 -> 0

}  // namespace navstore
