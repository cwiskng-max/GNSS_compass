#pragma once

#include <cstdint>
#include <cstring>
#include <cmath>
#include "../config.h"
#include "../types.h"

/**
 * @brief Represents a persistent contest QSO entry.
 *
 * Stored in ESP32-S3 NVS flash as a packed 62-byte record.
 */
#pragma pack(push, 1)
struct QsoEntry {
    uint32_t timestamp;                   // GPS UTC epoch timestamp (seconds)
    char     callsign[12];                // Target callsign (e.g. "K6MG/R\0")
    char     band[8];                     // Band identifier (e.g. "10 GHz\0")
    uint32_t freq_khz;                    // Frequency in kHz (e.g. 10368100), 0 if band-only
    char     my_grid[MAX_TARGET_GRID_LEN];// Operator Maidenhead grid at QSO time (up to 12 chars)
    char     his_grid[MAX_TARGET_GRID_LEN];// Target Maidenhead grid at QSO time (up to 12 chars)
    float    distance_km;                 // Geodesic path distance in km
    float    bearing_deg;                 // Geodesic true bearing in degrees

    QsoEntry() {
        std::memset(this, 0, sizeof(*this));
    }

    QsoEntry(uint32_t ts, const char *call, const char *bnd, uint32_t freqKhz,
             const char *myGrid, const char *hisGrid, float distKm, float brgDeg) {
        std::memset(this, 0, sizeof(*this));
        timestamp = ts;
        freq_khz = freqKhz;
        distance_km = distKm;
        bearing_deg = brgDeg;
        setCallsign(call);
        setBand(bnd);
        setMyGrid(myGrid);
        setHisGrid(hisGrid);
    }

    void setCallsign(const char *call) { copyBoundedString(callsign, sizeof(callsign), call); }
    void setBand(const char *bnd) { copyBoundedString(band, sizeof(band), bnd); }
    void setMyGrid(const char *grid) { copyBoundedString(my_grid, sizeof(my_grid), grid); }
    void setHisGrid(const char *grid) { copyBoundedString(his_grid, sizeof(his_grid), grid); }

    bool operator==(const QsoEntry &other) const {
        return timestamp == other.timestamp &&
               std::strncmp(callsign, other.callsign, sizeof(callsign)) == 0 &&
               std::strncmp(band, other.band, sizeof(band)) == 0 &&
               freq_khz == other.freq_khz &&
               std::strncmp(my_grid, other.my_grid, sizeof(my_grid)) == 0 &&
               std::strncmp(his_grid, other.his_grid, sizeof(his_grid)) == 0 &&
               std::abs(distance_km - other.distance_km) < 1e-3f &&
               std::abs(bearing_deg - other.bearing_deg) < 1e-3f;
    }

    bool operator!=(const QsoEntry &other) const {
        return !(*this == other);
    }
};
#pragma pack(pop)

