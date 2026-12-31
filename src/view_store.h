#pragma once

namespace viewstore {

bool load(double& lon, double& lat, int& zoom);
bool save(double lon, double lat, int zoom);

}  // namespace viewstore
