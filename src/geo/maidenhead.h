#pragma once
#include <cstdint>
#include "../types.h"

constexpr uint8_t MAX_MAIDENHEAD_LEN = 12;

// Convert 4- to 12-character (even length) Maidenhead grid string to center geographic coordinates
bool gridToGeoPoint(const char *grid, GeoPoint &outPoint);
bool gridToGeoPoint(const char *grid, double *lat, double *lon);

// Convert geographic coordinates to 8-character Maidenhead grid (or even length 4..12)
bool geoPointToGrid(const GeoPoint &point, char *outGrid, uint8_t length = 8);
bool geoPointToGrid(double lat, double lon, char *outGrid, uint8_t length = 8);
