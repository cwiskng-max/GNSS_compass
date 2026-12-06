#include "maidenhead.h"
#include <cctype>
#include <cstring>

bool gridToGeoPoint(const char *grid, double *lat, double *lon) {
    if (!grid || !lat || !lon) return false;
    size_t len = std::strlen(grid);
    if (len < 4) return false;

    double lonDeg = -180.0;
    double latDeg = -90.0;
    double dlon = 2.0;
    double dlat = 1.0;

    lonDeg += (std::toupper(static_cast<unsigned char>(grid[0])) - 'A') * 20.0 + (grid[2] - '0') * 2.0;
    latDeg += (std::toupper(static_cast<unsigned char>(grid[1])) - 'A') * 10.0 + (grid[3] - '0') * 1.0;

    for (size_t pair = 2; pair * 2 <= len && pair * 2 <= MAX_MAIDENHEAD_LEN; ++pair) {
        unsigned char c0 = static_cast<unsigned char>(grid[pair * 2]);
        unsigned char c1 = static_cast<unsigned char>(grid[pair * 2 + 1]);
        if (pair % 2 == 0) {
            char u0 = static_cast<char>(std::toupper(c0));
            char u1 = static_cast<char>(std::toupper(c1));
            if (u0 < 'A' || u0 > 'X' || u1 < 'A' || u1 > 'X') break;
            dlon /= 24.0;
            dlat /= 24.0;
            lonDeg += (u0 - 'A') * dlon;
            latDeg += (u1 - 'A') * dlat;
        } else {
            if (c0 < '0' || c0 > '9' || c1 < '0' || c1 > '9') break;
            dlon /= 10.0;
            dlat /= 10.0;
            lonDeg += (c0 - '0') * dlon;
            latDeg += (c1 - '0') * dlat;
        }
    }

    *lon = lonDeg + dlon * 0.5;
    *lat = latDeg + dlat * 0.5;
    return (*lat >= -90.0 && *lat <= 90.0 && *lon >= -180.0 && *lon <= 180.0);
}

bool gridToGeoPoint(const char *grid, GeoPoint &outPoint) {
    double lat = 0.0, lon = 0.0;
    if (!gridToGeoPoint(grid, &lat, &lon)) {
        outPoint.isValid = false;
        return false;
    }
    outPoint.latitude = lat;
    outPoint.longitude = lon;
    outPoint.isValid = true;
    return true;
}

bool geoPointToGrid(double lat, double lon, char *outGrid, uint8_t length) {
    if (!outGrid || length < 4 || length > MAX_MAIDENHEAD_LEN || (length % 2 != 0)) return false;

    // Clamp latitude to valid Maidenhead domain [-90.0, +90.0]
    // +90.0 is clamped just below +90 to avoid out-of-bounds field 'S' (max field is 'R')
    if (lat >= 90.0) lat = 89.999999;
    if (lat < -90.0) lat = -90.0;

    // Normalize longitude to [-180.0, +180.0)
    while (lon >= 180.0) lon -= 360.0;
    while (lon < -180.0) lon += 360.0;
    if (lon >= 180.0) lon = 179.999999;
    if (lon < -180.0) lon = -180.0;

    double lonRem = lon + 180.0;
    double latRem = lat + 90.0;
    double lonStep = 20.0;
    double latStep = 10.0;

    uint8_t pairs = length / 2;
    for (uint8_t p = 0; p < pairs; ++p) {
        int maxVal = (p == 0) ? 17 : ((p % 2 == 0) ? 23 : 9);
        char baseChar = (p % 2 == 0) ? 'A' : '0';

        int lonIdx = static_cast<int>(lonRem / lonStep);
        if (lonIdx > maxVal) lonIdx = maxVal;
        if (lonIdx < 0) lonIdx = 0;
        lonRem -= static_cast<double>(lonIdx) * lonStep;

        int latIdx = static_cast<int>(latRem / latStep);
        if (latIdx > maxVal) latIdx = maxVal;
        if (latIdx < 0) latIdx = 0;
        latRem -= static_cast<double>(latIdx) * latStep;

        outGrid[p * 2] = static_cast<char>(baseChar + lonIdx);
        outGrid[p * 2 + 1] = static_cast<char>(baseChar + latIdx);

        int nextDiv = ((p + 1) % 2 == 0) ? 24 : 10;
        lonStep /= static_cast<double>(nextDiv);
        latStep /= static_cast<double>(nextDiv);
    }

    outGrid[length] = '\0';
    return true;
}

bool geoPointToGrid(const GeoPoint &point, char *outGrid, uint8_t length) {
    return geoPointToGrid(point.latitude, point.longitude, outGrid, length);
}
