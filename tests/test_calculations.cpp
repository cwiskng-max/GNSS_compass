#include <iostream>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include "../src/types.h"
#include "../src/config.h"
#include "../src/geo/geo_math.h"
#include "../src/geo/maidenhead.h"
#include "../src/protocol/nmea_parser.h"
#include "../src/system/calibration.h"
#include "../src/gnss/simulator.h"
#include "../src/gnss/gps_manager.h"
#include "../src/protocol/serial_cli.h"
#include "../src/ui/input_manager.h"
#include "../src/ui/cal_modal.h"
#include "../src/ui/display_ui.h"
#include "../src/ui/rover_card.h"
#include "../src/ui/grid_editor.h"
#include "../src/system/board.h"
#include "../src/system/app_controller.h"
#include "../src/system/rover_log_manager.h"
#include "../src/system/qso_entry.h"
#include "../src/system/qso_log_manager.h"
#include "../src/system/target_preset_manager.h"
#include "../src/protocol/voice_qso_parser.h"
#include "../src/protocol/ble_serial_manager.h"
#include "../src/protocol/line_buffer.h"
#include "../src/protocol/text_output.h"
#include "../src/system/self_test.h"

int tests_run = 0;
int tests_passed = 0;

#define TEST(name) \
    std::cout << "[TEST] " << name << "... "; \
    tests_run++;

#define PASS() \
    std::cout << "PASS" << std::endl; \
    tests_passed++;

#define FAIL(msg) \
    do { \
        std::cerr << "FAIL: " << msg << " (line " << __LINE__ << ")" << std::endl; \
        exit(1); \
    } while(0)

#define ASSERT_TRUE(cond) if (!(cond)) { FAIL(#cond); }
#define ASSERT_NEAR(a, b, eps) if (std::abs((a) - (b)) > (eps)) { FAIL(#a " not near " #b); }
#define ASSERT_STR_EQ(a, b) if (std::strcmp((a), (b)) != 0) { FAIL(std::string(a) + " != " + std::string(b)); }

void test_trig_helpers() {
    TEST("toRad and toDeg conversions");
    ASSERT_NEAR(toRad(180.0), M_PI, 1e-9);
    ASSERT_NEAR(toDeg(M_PI), 180.0, 1e-9);
    ASSERT_NEAR(toDeg(toRad(45.0)), 45.0, 1e-9);
    ASSERT_NEAR(toDeg(toRad(360.0)), 360.0, 1e-9);
    PASS();
}

void test_grid_to_geopoint() {
    TEST("gridToGeoPoint center coordinates");
    double lat = 0.0, lon = 0.0;

    // JJ00AA: Origin grid center (Equator and Prime Meridian)
    ASSERT_TRUE(gridToGeoPoint("JJ00AA", &lat, &lon));
    ASSERT_NEAR(lat, 1.25 / 60.0, 1e-6); // +0.020833 deg
    ASSERT_NEAR(lon, 2.5 / 60.0, 1e-6);  // +0.041667 deg

    // 4-character grid: EN40 defaults to center of 2 deg x 1 deg square
    ASSERT_TRUE(gridToGeoPoint("EN40", &lat, &lon));
    ASSERT_NEAR(lat, 40.5, 1e-5);
    ASSERT_NEAR(lon, -91.0, 1e-5);

    // 8-character grid: EN40ab56 preserves extended precision
    ASSERT_TRUE(gridToGeoPoint("EN40ab56", &lat, &lon));
    ASSERT_NEAR(lat, 40.06875, 1e-5);
    ASSERT_NEAR(lon, -91.954167, 1e-5);

    // Partial/odd-length grids must parse safely without buffer overrun
    GeoPoint ptSafe;
    ASSERT_TRUE(gridToGeoPoint("EN40a", ptSafe));
    ASSERT_NEAR(ptSafe.latitude, 40.5, 1e-5);
    ASSERT_TRUE(gridToGeoPoint("EN40ab5", ptSafe));
    ASSERT_NEAR(ptSafe.latitude, 40.0625, 1e-4);

    // Coordinates should stay within valid geographic bounds
    ASSERT_TRUE(lat >= -90.0 && lat <= 90.0);
    PASS();
}

void test_arrl_1km_rule() {
    TEST("ARRL 1 km minimum distance rule");
    // Same 6-character grid must return exactly 1.0 km
    ASSERT_NEAR(calculateArrlContestDistance("CM87wa", "CM87wa"), 1.0, 1e-9);
    ASSERT_NEAR(calculateArrlContestDistance("FN31AA", "FN31AA"), 1.0, 1e-9);
    ASSERT_NEAR(calculateArrlContestDistance("JJ00AA", "JJ00AA"), 1.0, 1e-9);
    ASSERT_NEAR(calculateArrlContestDistance("ZA00AA", "ZA00AA"), 1.0, 1e-9);

    // Adjacent subsquares (2.5' lat step ~ 4.63 km) must exceed 1.0 km
    double adj = calculateArrlContestDistance("CM87AA", "CM87AB");
    ASSERT_TRUE(adj > 1.0);
    ASSERT_NEAR(adj, 4.63, 0.1);
    PASS();
}

void test_arrl_symmetry_and_known_paths() {
    TEST("ARRL distance symmetry and known distance ranges");
    // Symmetry: distance(A, B) == distance(B, A)
    double d1 = calculateArrlContestDistance("CM87wa", "DM04ms");
    double d2 = calculateArrlContestDistance("DM04ms", "CM87wa");
    ASSERT_NEAR(d1, d2, 1e-9);

    // CM87wa to DM04ms center-to-center is ~379.37 km
    ASSERT_NEAR(d1, 379.37, 0.5);

    // Boot default distance: JJ00AA to ZA00AA is > 10,000 km
    double boot_dist = calculateArrlContestDistance("JJ00AA", "ZA00AA");
    ASSERT_TRUE(boot_dist > 10000.0);
    PASS();
}

void test_wgs84_distance_and_bearing() {
    TEST("calculateWgs84 distance and cardinal bearings");
    double dist = 0.0, bearing = 0.0;

    // Same coordinates
    calculateWgs84(37.5, -122.0, 37.5, -122.0, dist, bearing);
    ASSERT_NEAR(dist, 0.0, 1e-6);

    // True North: lat increases, lon constant -> bearing 0 deg
    calculateWgs84(0.0, 0.0, 1.0, 0.0, dist, bearing);
    ASSERT_NEAR(bearing, 0.0, 1e-4);
    ASSERT_NEAR(dist, 111319.5, 1000.0);

    // True East: lat constant, lon increases -> bearing 90 deg
    calculateWgs84(0.0, 0.0, 0.0, 1.0, dist, bearing);
    ASSERT_NEAR(bearing, 90.0, 1e-4);

    // True South: lat decreases, lon constant -> bearing 180 deg
    calculateWgs84(1.0, 0.0, 0.0, 0.0, dist, bearing);
    ASSERT_NEAR(bearing, 180.0, 1e-4);

    // True West: lat constant, lon decreases -> bearing 270 deg
    calculateWgs84(0.0, 1.0, 0.0, 0.0, dist, bearing);
    ASSERT_NEAR(bearing, 270.0, 1e-4);

    // Antipodal point bounds check (ensures a is clamped and no NaN occurs)
    calculateWgs84(0.0, 0.0, 0.0, 180.0, dist, bearing);
    ASSERT_TRUE(!std::isnan(dist));
    ASSERT_TRUE(!std::isnan(bearing));
    ASSERT_NEAR(dist, 20037508.34, 1.0); // Half Earth circumference (pi * 6378137 m)
    PASS();
}

void test_locator_round_trip() {
    TEST("geoPointToGrid and gridToGeoPoint round-trip consistency");
    const char *grids[] = {"CM87AA", "FN31AA", "JJ00AA", "IO91AA"};
    for (const char *expected : grids) {
        double lat = 0.0, lon = 0.0;
        ASSERT_TRUE(gridToGeoPoint(expected, &lat, &lon));

        char result[9];
        ASSERT_TRUE(geoPointToGrid(lat, lon, result, 8));
        ASSERT_TRUE(std::strncmp(result, expected, 6) == 0);
    }

    // 8-character full precision round-trip
    double lat8 = 0.0, lon8 = 0.0;
    ASSERT_TRUE(gridToGeoPoint("EN40ab56", &lat8, &lon8));
    char result8[9];
    ASSERT_TRUE(geoPointToGrid(lat8, lon8, result8, 8));
    ASSERT_TRUE(std::strcmp(result8, "EN40AB56") == 0);

    // Extreme pole and antimeridian bounds safety
    char poleBuf[9];
    ASSERT_TRUE(geoPointToGrid(90.0, 0.0, poleBuf, 8));
    ASSERT_TRUE(poleBuf[1] == 'R'); // Field clamped to 'R' (never illegal 'S')
    ASSERT_TRUE(geoPointToGrid(-90.0, 0.0, poleBuf, 8));
    ASSERT_TRUE(poleBuf[1] == 'A');

    char antiBuf[9];
    ASSERT_TRUE(geoPointToGrid(0.0, 180.0, antiBuf, 8));
    ASSERT_TRUE(antiBuf[0] >= 'A' && antiBuf[0] <= 'R');
    ASSERT_TRUE(geoPointToGrid(0.0, -180.0, antiBuf, 8));
    ASSERT_TRUE(antiBuf[0] >= 'A' && antiBuf[0] <= 'R');

    // Out-of-bounds coordinates clamped safely
    char clampBuf[9];
    ASSERT_TRUE(geoPointToGrid(95.0, 200.0, clampBuf, 8));
    ASSERT_TRUE(clampBuf[0] <= 'R' && clampBuf[1] <= 'R');
    ASSERT_TRUE(geoPointToGrid(-95.0, -200.0, clampBuf, 8));
    ASSERT_TRUE(clampBuf[0] >= 'A' && clampBuf[1] >= 'A');

    PASS();
}

void test_arrl_string_formatting_and_buffer_safety() {
    TEST("ARRL string formatting, buffer bounds, and ghost character erasure");
    char arrl_str[24];
    double test_distances[] = {1.0, 15.4, 99.9, 999.9, 1000.0, 4520.3, 10008.1, 20015.0};

    for (double d : test_distances) {
        std::memset(arrl_str, 0, sizeof(arrl_str));
        int written = std::snprintf(arrl_str, sizeof(arrl_str), "ARRL %6.1f k  ", d);

        // Must never exceed buffer size of 24
        ASSERT_TRUE(written > 0 && written < (int)sizeof(arrl_str));
        ASSERT_TRUE(std::strlen(arrl_str) < sizeof(arrl_str));

        // Must always start with "ARRL "
        ASSERT_TRUE(std::strncmp(arrl_str, "ARRL ", 5) == 0);

        // Must always end with trailing spaces to erase ghost characters
        ASSERT_TRUE(arrl_str[written - 1] == ' ');
        ASSERT_TRUE(arrl_str[written - 2] == ' ');
        ASSERT_TRUE(arrl_str[written - 3] == 'k');
    }

    // Verify trailing space alignment for < 1000 km
    std::snprintf(arrl_str, sizeof(arrl_str), "ARRL %6.1f k  ", 1.0);
    ASSERT_STR_EQ(arrl_str, "ARRL    1.0 k  ");

    // Verify alignment for 999.9 km
    std::snprintf(arrl_str, sizeof(arrl_str), "ARRL %6.1f k  ", 999.9);
    ASSERT_STR_EQ(arrl_str, "ARRL  999.9 k  ");

    // Verify alignment for >= 1000 km
    std::snprintf(arrl_str, sizeof(arrl_str), "ARRL %6.1f k  ", 1000.0);
    ASSERT_STR_EQ(arrl_str, "ARRL 1000.0 k  ");
    PASS();
}

void test_rover_transit_threshold() {
    TEST("Rover 16 km transit threshold logic");
    // Under 16 km (< 16000 meters)
    double dist_under = 15999.0;
    int rdist_under = (int)std::floor(dist_under / 1000.0);
    ASSERT_TRUE(rdist_under < 16);

    // Exactly 16 km (16000 meters)
    double dist_exact = 16000.0;
    int rdist_exact = (int)std::floor(dist_exact / 1000.0);
    ASSERT_TRUE(rdist_exact >= 16);

    // Over 16 km
    double dist_over = 16001.0;
    int rdist_over = (int)std::floor(dist_over / 1000.0);
    ASSERT_TRUE(rdist_over >= 16);
    PASS();
}

void test_get_nth_field() {
    TEST("getNthField comma-separated field extraction");
    const char *csv = "$KSXT,20261024,116.23,40.07,68.3,299.22,-67.03,190.28,0.022,0.0,1,3,46,28*27";
    const char *f0 = getNthField(csv, 0);
    ASSERT_TRUE(f0 != NULL && std::strncmp(f0, "$KSXT", 5) == 0);

    const char *f1 = getNthField(csv, 1);
    ASSERT_TRUE(f1 != NULL && std::strncmp(f1, "20261024", 8) == 0);

    const char *f5 = getNthField(csv, 5);
    ASSERT_TRUE(f5 != NULL && std::strncmp(f5, "299.22", 6) == 0);

    const char *f11 = getNthField(csv, 11);
    ASSERT_TRUE(f11 != NULL && f11[0] == '3');

    // Out of bounds field
    const char *f99 = getNthField(csv, 99);
    ASSERT_TRUE(f99 == NULL);

    // Empty field
    const char *empty_csv = "$GNHDT,,T*1E";
    const char *ef1 = getNthField(empty_csv, 1);
    ASSERT_TRUE(ef1 != NULL && ef1[0] == ',');
    PASS();
}

void test_ksxt_parsing() {
    TEST("parseKSXT heading and quality extraction (Fixed, Float, Invalid)");
    float heading = 0.0f;
    BearingQuality quality = BEARING_NONE;

    // Status 3: RTK Fixed (Unicore native fixed)
    const char *ksxt_fixed3 = "$KSXT,20261024.00,116.23,40.07,68.3,299.22,-67.03,190.28,0.022,0.0,1,3,46,28*27";
    ASSERT_TRUE(parseHeadingSentence(ksxt_fixed3, &heading, &quality));
    ASSERT_NEAR(heading, 299.22, 1e-2);
    ASSERT_TRUE(quality == BEARING_FIXED);

    // Status 4: RTK Fixed (NMEA standard enum)
    const char *ksxt_fixed4 = "$KSXT,20261024.00,116.23,40.07,68.3,120.50,-10.00,190.28,0.022,0.0,1,4,46,28*27";
    ASSERT_TRUE(parseHeadingSentence(ksxt_fixed4, &heading, &quality));
    ASSERT_NEAR(heading, 120.50, 1e-2);
    ASSERT_TRUE(quality == BEARING_FIXED);

    // Status 2: RTK Float (Unicore native float)
    const char *ksxt_float2 = "$KSXT,20261024.00,116.23,40.07,68.3,145.75,-10.00,190.28,0.022,0.0,1,2,30,18*27";
    ASSERT_TRUE(parseHeadingSentence(ksxt_float2, &heading, &quality));
    ASSERT_NEAR(heading, 145.75, 1e-2);
    ASSERT_TRUE(quality == BEARING_FLOAT);

    // Status 5: RTK Float (NMEA standard enum)
    const char *ksxt_float5 = "$KSXT,20261024.00,116.23,40.07,68.3,145.75,-10.00,190.28,0.022,0.0,1,5,30,18*27";
    ASSERT_TRUE(parseHeadingSentence(ksxt_float5, &heading, &quality));
    ASSERT_NEAR(heading, 145.75, 1e-2);
    ASSERT_TRUE(quality == BEARING_FLOAT);

    // Status 1: Single Point Positioning (carrier-phase baseline not resolved -> must be rejected)
    const char *ksxt_single = "$KSXT,20261024.00,116.23,40.07,68.3,145.75,-10.00,190.28,0.022,0.0,1,1,30,18*27";
    ASSERT_TRUE(!parseHeadingSentence(ksxt_single, &heading, &quality));
    ASSERT_TRUE(quality == BEARING_LOST);

    // Status 0: Invalid solution
    const char *ksxt_inv = "$KSXT,20261024.00,116.23,40.07,68.3,145.75,-10.00,190.28,0.022,0.0,1,0,10,5*27";
    ASSERT_TRUE(!parseHeadingSentence(ksxt_inv, &heading, &quality));
    ASSERT_TRUE(quality == BEARING_LOST);

    // Empty heading field: Baseline lost
    const char *ksxt_empty = "$KSXT,20261024.00,116.23,40.07,68.3,,-10.00,190.28,0.022,0.0,1,0,10,5*27";
    ASSERT_TRUE(!parseHeadingSentence(ksxt_empty, &heading, &quality));
    ASSERT_TRUE(quality == BEARING_LOST);
    PASS();
}

void test_ksxt_time_and_location() {
    TEST("parseKSXTTime and parseKSXTLocation extraction");
    int h = 0, m = 0;

    // 1. Full 14-digit UTC timestamp (yyyymmddhhmmss.ss)
    const char *ksxt_full = "$KSXT,20261024185730.00,116.23662400,40.07897925,68.3830,299.22,-67.03,190.28,0.022,,1,3,46,28*27";
    ASSERT_TRUE(parseKSXTTime(ksxt_full, &h, &m));
    ASSERT_TRUE(h == 18);
    ASSERT_TRUE(m == 57);

    // Full Date & Time and Epoch Extraction
    int yr = 0, mo = 0, dy = 0, hr = 0, mn = 0, sc = 0;
    ASSERT_TRUE(parseKsxtDateTime(ksxt_full, yr, mo, dy, hr, mn, sc));
    ASSERT_TRUE(yr == 2026 && mo == 10 && dy == 24 && hr == 18 && mn == 57 && sc == 30);
    uint32_t epoch = 0;
    ASSERT_TRUE(parseKsxtEpochTime(ksxt_full, epoch));
    ASSERT_TRUE(epoch == 1792868250);

    // 2. Short 6-digit UTC timestamp (hhmmss.ss)
    const char *ksxt_short_time = "$KSXT,091545.00,116.23662400,40.07897925,68.3830,299.22,-67.03,190.28,0.022,,1,3,46,28*27";
    ASSERT_TRUE(parseKSXTTime(ksxt_short_time, &h, &m));
    ASSERT_TRUE(h == 9);
    ASSERT_TRUE(m == 15);
    ASSERT_TRUE(!parseKsxtEpochTime(ksxt_short_time, epoch)); // Short time lacks calendar date

    // 3. Date only (8-digit yyyymmdd) - must return false (no time)
    const char *ksxt_date_only = "$KSXT,20261024.00,116.23662400,40.07897925,68.3830,299.22,-67.03,190.28,0.022,,1,3,46,28*27";
    ASSERT_TRUE(!parseKSXTTime(ksxt_date_only, &h, &m));

    // 4. Empty UTC field
    const char *ksxt_empty_time = "$KSXT,,116.23662400,40.07897925,68.3830,299.22,-67.03,190.28,0.022,,1,3,46,28*27";
    ASSERT_TRUE(!parseKSXTTime(ksxt_empty_time, &h, &m));

    // 5. Valid Location extraction (Pos qual == 1, Single, full 8-decimal double precision)
    double lat = 0.0, lon = 0.0;
    ASSERT_TRUE(parseKSXTLocation(ksxt_full, &lat, &lon));
    ASSERT_NEAR(lat, 40.07897925, 1e-8);
    ASSERT_NEAR(lon, 116.23662400, 1e-8);

    // 6. Western / Southern hemisphere coordinates
    const char *ksxt_west = "$KSXT,20261024185730.00,-122.12345678,37.45678901,68.3830,299.22,-67.03,190.28,0.022,,1,3,46,28*27";
    ASSERT_TRUE(parseKSXTLocation(ksxt_west, &lat, &lon));
    ASSERT_NEAR(lat, 37.45678901, 1e-8);
    ASSERT_NEAR(lon, -122.12345678, 1e-8);

    // 7. Invalid Location (Pos qual == 0)
    const char *ksxt_no_pos = "$KSXT,20261024185730.00,116.23662400,40.07897925,68.3830,299.22,-67.03,190.28,0.022,,0,0,0,0*27";
    ASSERT_TRUE(!parseKSXTLocation(ksxt_no_pos, &lat, &lon));

    // 8. Empty Lat/Lon fields
    const char *ksxt_empty_loc = "$KSXT,20261024185730.00,,,68.3830,299.22,-67.03,190.28,0.022,,1,0,0,0*27";
    ASSERT_TRUE(!parseKSXTLocation(ksxt_empty_loc, &lat, &lon));

    PASS();
}

void test_legacy_hdt_ths_parsing() {
    TEST("Legacy GNHDT and GNTHS parsing and lost-signal detection");
    float heading = 0.0f;
    BearingQuality quality = BEARING_NONE;

    // Valid GNHDT
    const char *hdt_valid = "$GNHDT,180.50,T*1C";
    ASSERT_TRUE(parseHeadingSentence(hdt_valid, &heading, &quality));
    ASSERT_NEAR(heading, 180.50, 1e-2);
    ASSERT_TRUE(quality == BEARING_FIXED);

    // Valid GPHDT prefix
    const char *gphdt_valid = "$GPHDT,45.20,T*2B";
    ASSERT_TRUE(parseHeadingSentence(gphdt_valid, &heading, &quality));
    ASSERT_NEAR(heading, 45.20, 1e-2);
    ASSERT_TRUE(quality == BEARING_FIXED);

    // Empty GNHDT (no differential lock)
    const char *hdt_empty = "$GNHDT,,T*1E";
    ASSERT_TRUE(!parseHeadingSentence(hdt_empty, &heading, &quality));
    ASSERT_TRUE(quality == BEARING_LOST);

    // Valid GNTHS with mode 'A'
    const char *ths_valid = "$GNTHS,270.80,A*1F";
    ASSERT_TRUE(parseHeadingSentence(ths_valid, &heading, &quality));
    ASSERT_NEAR(heading, 270.80, 1e-2);
    ASSERT_TRUE(quality == BEARING_FIXED);

    // Invalid GNTHS with mode 'V'
    const char *ths_invalid = "$GNTHS,270.80,V*2A";
    ASSERT_TRUE(!parseHeadingSentence(ths_invalid, &heading, &quality));
    ASSERT_TRUE(quality == BEARING_LOST);

    // Empty GNTHS with mode 'V'
    const char *ths_empty_v = "$GNTHS,,V*35";
    ASSERT_TRUE(!parseHeadingSentence(ths_empty_v, &heading, &quality));
    ASSERT_TRUE(quality == BEARING_LOST);

    // Valid GNHDT via parseHdtHeading wrapper & scoped enum
    float hdtHdg = 0.0f;
    BearingQuality hdtQual = BearingQuality::None;
    ASSERT_TRUE(parseHdtHeading(hdt_valid, hdtHdg, hdtQual));
    ASSERT_NEAR(hdtHdg, 180.50, 1e-2);
    ASSERT_TRUE(hdtQual == BearingQuality::Fixed);

    // Valid GNTHS via parseThsHeading wrapper
    float thsHdg = 0.0f;
    BearingQuality thsQual = BearingQuality::None;
    const char *ths_wrapper_test = "$GNTHS,312.4,A*18";
    ASSERT_TRUE(parseThsHeading(ths_wrapper_test, thsHdg, thsQual));
    ASSERT_NEAR(thsHdg, 312.4, 1e-2);
    ASSERT_TRUE(thsQual == BearingQuality::Fixed);

    // KSXT configured the old way without quality fields (compact sentence)
    const char *ksxt_no_quality = "$KSXT,20261024185730.00,-122.084000,37.421998,15.2,142.50*2A";
    float noqHdg = 0.0f;
    BearingQuality noqQual = BearingQuality::None;
    ASSERT_TRUE(parseHeadingSentence(ksxt_no_quality, &noqHdg, &noqQual));
    ASSERT_NEAR(noqHdg, 142.50, 1e-2);
    ASSERT_TRUE(noqQual == BearingQuality::Fixed);

    double noqLat = 0.0, noqLon = 0.0;
    ASSERT_TRUE(parseKSXTLocation(ksxt_no_quality, &noqLat, &noqLon));
    ASSERT_NEAR(noqLat, 37.421998, 1e-6);
    ASSERT_NEAR(noqLon, -122.084000, 1e-6);

    PASS();
}

void test_current_bearing_calculation() {
    TEST("calcCurrentBearing 270 deg offset and circular wrap-around");
    // Baseline pointing North (0 deg): (0 + 270) % 360 = 270 deg
    float s0 = std::sin(toRad(0.0)) * BSZ;
    float c0 = std::cos(toRad(0.0)) * BSZ;
    ASSERT_NEAR(calcCurrentBearing(s0, c0), 270.0, 1e-3);

    // Baseline pointing East (90 deg): (90 + 270) % 360 = 0 deg
    float s90 = std::sin(toRad(90.0)) * BSZ;
    float c90 = std::cos(toRad(90.0)) * BSZ;
    ASSERT_NEAR(calcCurrentBearing(s90, c90), 0.0, 1e-3);

    // Baseline pointing South (180 deg): (180 + 270) % 360 = 90 deg
    float s180 = std::sin(toRad(180.0)) * BSZ;
    float c180 = std::cos(toRad(180.0)) * BSZ;
    ASSERT_NEAR(calcCurrentBearing(s180, c180), 90.0, 1e-3);

    // Baseline pointing West (270 deg): (270 + 270) % 360 = 180 deg
    float s270 = std::sin(toRad(270.0)) * BSZ;
    float c270 = std::cos(toRad(270.0)) * BSZ;
    ASSERT_NEAR(calcCurrentBearing(s270, c270), 180.0, 1e-3);
    PASS();
}

void test_antenna_calibration() {
    TEST("Antenna offset normalization, bearing offset application, and circular wrapping");

    // 0. normalizeHeading
    ASSERT_NEAR(normalizeHeading(370.5f), 10.5f, 1e-4);
    ASSERT_NEAR(normalizeHeading(-10.0f), 350.0f, 1e-4);
    ASSERT_NEAR(normalizeHeading(720.0f), 0.0f, 1e-4);
    ASSERT_NEAR(normalizeHeading(0.0f), 0.0f, 1e-4);
    ASSERT_NEAR(normalizeHeading(359.9f), 359.9f, 1e-4);

    // 1. normalizeOffset
    ASSERT_NEAR(normalizeOffset(0.0f), 0.0f, 1e-4);
    ASSERT_NEAR(normalizeOffset(4.2f), 4.2f, 1e-4);
    ASSERT_NEAR(normalizeOffset(-12.5f), -12.5f, 1e-4);
    ASSERT_NEAR(normalizeOffset(180.0f), 180.0f, 1e-4);
    ASSERT_NEAR(normalizeOffset(-180.0f), -180.0f, 1e-4);
    // Wrap around over 180 deg
    ASSERT_NEAR(normalizeOffset(185.0f), -175.0f, 1e-4);
    ASSERT_NEAR(normalizeOffset(-185.0f), 175.0f, 1e-4);
    // Wrap around from compass subtraction: Target = 5 deg, Raw = 355 deg -> delta = -350 deg -> normalized +10 deg
    ASSERT_NEAR(normalizeOffset(5.0f - 355.0f), 10.0f, 1e-4);
    // Target = 355 deg, Raw = 5 deg -> delta = +350 deg -> normalized -10 deg
    ASSERT_NEAR(normalizeOffset(355.0f - 5.0f), -10.0f, 1e-4);

    // 2. applyBearingOffset
    ASSERT_NEAR(applyBearingOffset(120.3, 4.2f), 124.5, 1e-4);
    ASSERT_NEAR(applyBearingOffset(358.0, 4.0f), 2.0, 1e-4);
    ASSERT_NEAR(applyBearingOffset(2.0, -5.0f), 357.0, 1e-4);
    ASSERT_NEAR(applyBearingOffset(0.0, 0.0f), 0.0, 1e-4);

    // 3. calcCurrentBearing with calibration offset
    float s0 = std::sin(toRad(0.0)) * BSZ;
    float c0 = std::cos(toRad(0.0)) * BSZ;
    // Raw is 270.0 deg. With +10.0 offset -> 280.0 deg
    ASSERT_NEAR(calcCurrentBearing(s0, c0, 10.0f), 280.0, 1e-3);
    // Raw 270.0 deg with -10.0 offset -> 260.0 deg
    ASSERT_NEAR(calcCurrentBearing(s0, c0, -10.0f), 260.0, 1e-3);

    float s90 = std::sin(toRad(90.0)) * BSZ;
    float c90 = std::cos(toRad(90.0)) * BSZ;
    // Raw is 0.0 deg. With -5.0 offset -> 355.0 deg
    ASSERT_NEAR(calcCurrentBearing(s90, c90, -5.0f), 355.0, 1e-3);
    // Default offset parameter should equal 0.0 offset
    ASSERT_NEAR(calcCurrentBearing(s90, c90), 0.0, 1e-3);
    PASS();
}

void test_bearing_filter_class() {
    TEST("BearingFilter Circular EMA smoothing, seed, and 360 wrap-around");
    BearingFilter filter;
    ASSERT_TRUE(!filter.hasSamples());
    ASSERT_TRUE(filter.sampleCount() == 0);

    // Baseline pointing North (0 deg): (0 + 270) % 360 = 270 deg
    filter.seed(0.0f);
    ASSERT_TRUE(filter.hasSamples());
    ASSERT_TRUE(filter.sampleCount() == 1);
    ASSERT_NEAR(filter.getRawHeading(), 270.0, 1e-3);

    // With +10 deg calibration offset -> 280 deg
    ASSERT_NEAR(filter.getCalibratedHeading(10.0f), 280.0, 1e-3);
    // With -10 deg calibration offset -> 260 deg
    ASSERT_NEAR(filter.getCalibratedHeading(-10.0f), 260.0, 1e-3);

    // Baseline pointing East (90 deg): (90 + 270) % 360 = 0 deg
    filter.seed(90.0f);
    ASSERT_NEAR(filter.getRawHeading(), 0.0, 1e-3);

    // Push samples across 0/360 wrap-around: alternate 359 deg and 1 deg
    // True circular average around 0 deg -> Raw heading = (0 + 270) = 270 deg
    filter.reset();
    filter.push(359.0f, BEARING_FIXED, 1000);
    filter.push(1.0f, BEARING_FIXED, 1200);
    filter.push(359.0f, BEARING_FIXED, 1400);
    filter.push(1.0f, BEARING_FIXED, 1600);
    filter.push(0.0f, BEARING_FIXED, 1800);
    ASSERT_TRUE(filter.sampleCount() == 5);
    ASSERT_NEAR(filter.getRawHeading(), 270.0, 1.0);

    PASS();
}

void test_gps_stream_evaluation() {
    TEST("evaluateGpsStream link verdicts (Disconnected, Corrupt, Acquiring, Float, Fixed)");

    // 1. Zero bytes received (unplugged since boot)
    GpsLinkVerdict v1 = evaluateGpsStream(10000, 0, 0, 0, 0, 0, false, false, BEARING_NONE);
    ASSERT_TRUE(v1 == GPS_LINK_DISCONNECTED);

    // 2. Stale bytes (> 3000 ms elapsed since last byte)
    GpsLinkVerdict v2 = evaluateGpsStream(10000, 500, 6000, 10, 50, 0, true, true, BEARING_FIXED);
    ASSERT_TRUE(v2 == GPS_LINK_DISCONNECTED);

    // 3. Raw bytes streaming, but no recognized NMEA/KSXT sentences (corrupt / wrong baud)
    GpsLinkVerdict v3 = evaluateGpsStream(10000, 1500, 9900, 0, 0, 0, false, false, BEARING_NONE);
    ASSERT_TRUE(v3 == GPS_LINK_NOISY_CORRUPT);

    // 4. Packets arriving, but searching for satellites (no location, no heading)
    GpsLinkVerdict v4 = evaluateGpsStream(10000, 2000, 9900, 1, 5, 0, false, false, BEARING_NONE);
    ASSERT_TRUE(v4 == GPS_LINK_ACQUIRING);

    // 5. Position locked via GLL, but no dual-antenna heading lock yet
    GpsLinkVerdict v5 = evaluateGpsStream(10000, 2500, 9900, 2, 0, 0, true, false, BEARING_NONE);
    ASSERT_TRUE(v5 == GPS_LINK_POSITION_ONLY);

    // 6. Dual-antenna heading locked in RTK Float mode (degraded / yellow)
    GpsLinkVerdict v6 = evaluateGpsStream(10000, 5000, 9900, 5, 25, 0, true, true, BEARING_FLOAT);
    ASSERT_TRUE(v6 == GPS_LINK_HEADING_FLOAT);

    // 7. Full dual-antenna lock in RTK Fixed mode (high-precision / white)
    GpsLinkVerdict v7 = evaluateGpsStream(10000, 5000, 9900, 5, 25, 0, true, true, BEARING_FIXED);
    ASSERT_TRUE(v7 == GPS_LINK_OK_FIXED);
    PASS();
}

void test_geopoint_and_modern_domain() {
    TEST("GeoPoint domain model, grid projection, and rover threshold checks");
    GeoPoint origin(38.354, -119.458, true);
    GeoPoint target;

    // Grid center to GeoPoint
    ASSERT_TRUE(gridToGeoPoint("CM87wb", target));
    ASSERT_TRUE(target.isValid);
    ASSERT_NEAR(target.latitude, 37.0625, 1e-4);
    ASSERT_NEAR(target.longitude, -122.125, 1e-4);

    // GeoPoint back to Grid
    char grid6[7];
    ASSERT_TRUE(geoPointToGrid(origin, grid6, 6));
    ASSERT_STR_EQ(grid6, "DM08GI");

    // WGS84 with GeoPoint structs
    double distM = 0.0, bearingDeg = 0.0;
    calculateWgs84(origin, target, distM, bearingDeg);
    ASSERT_TRUE(distM > 270000.0 && distM < 280000.0); // ~275 km

    // Reverse bearing
    double revBearing = calculateReverseBearing(origin, target);
    ASSERT_NEAR(revBearing, 57.72, 0.05);

    // Rover transit alert: station within 15 km is inside alert; station at 17 km is outside
    GeoPoint nearby(38.360, -119.460, true);
    ASSERT_TRUE(isRoverTransitInsideAlert(nearby, origin, 16.0));

    GeoPoint farAway(38.550, -119.460, true); // ~21 km North
    ASSERT_TRUE(!isRoverTransitInsideAlert(farAway, origin, 16.0));

    // KSXT location parser into GeoPoint
    const char *ksxt_sample = "$KSXT,20261024185730.00,-119.45821000,38.35412000,68.3830,299.22,-67.03,190.28,0.022,,1,3,46,28*27";
    GeoPoint parsedGps;
    ASSERT_TRUE(parseKsxtLocation(ksxt_sample, parsedGps));
    ASSERT_TRUE(parsedGps.isValid);
    ASSERT_NEAR(parsedGps.latitude, 38.35412000, 1e-6);
    ASSERT_NEAR(parsedGps.longitude, -119.45821000, 1e-6);

    PASS();
}

void test_config_constants() {
    TEST("src/config.h constants and macro dimensions");
    ASSERT_TRUE(SCREEN_WIDTH == 480);
    ASSERT_TRUE(SCREEN_HEIGHT == 480);
    ASSERT_TRUE(CHAR_W(2) == 12);
    ASSERT_TRUE(CHAR_H(2) == 16);
    ASSERT_TRUE(RICH_YELLOW == 0xFEA0);
    ASSERT_TRUE(HEADING_TIMEOUT_MS == 1500);
    ASSERT_TRUE(EDIT_TIMEOUT_MS == 5000);
    ASSERT_TRUE(CAL_MODAL_TIMEOUT_MS == 15000);
    ASSERT_NEAR(ROVER_ALERT_THRESHOLD_KM, 16.0, 1e-6);
    ASSERT_TRUE(DEFAULT_MAX_ROVER_STOPS == 100);
    ASSERT_TRUE(MIN_ROVER_STOPS == 10);
    ASSERT_TRUE(ABS_MAX_ROVER_STOPS == 500);
    ASSERT_TRUE(ROVER_CARD_SZ == 3);
    ASSERT_TRUE(ROVER_CARD_W == 320);
    ASSERT_TRUE(ROVER_CARD_H == 40);
    ASSERT_TRUE(ROVER_CARD_X == 80);
    ASSERT_TRUE(ROVER_CARD_TEXT_X == 96);
    ASSERT_TRUE(COLOR_ROVER_TRANSIT_RED == 0xF800);
    ASSERT_TRUE(COLOR_ROVER_QUALIFIED_GREEN == 0x03E0);
    ASSERT_TRUE(COLOR_ROVER_REVISIT_BLUE == 0x011C);
    ASSERT_TRUE(COLOR_ROVER_NOGPS_AMBER == 0xDC00);
    ASSERT_TRUE(GPS_TX_PROBE_TIMEOUT_MS == 1000);
    ASSERT_TRUE(GPS_TX_PROBE_MAX_RETRIES == 2);
    ASSERT_TRUE(GPS_CONFIG_STEP_TIMEOUT_MS == 1000);
    ASSERT_TRUE(GPS_CONFIG_VERIFY_TIMEOUT_MS == 1500);

    // Test grid character rolling macros
    char c = 'A';
    ASSERT_TRUE(INCA(c) == 'B');
    ASSERT_TRUE(DECA(c) == 'Z');
    c = 'Z';
    ASSERT_TRUE(INCA(c) == 'A');

    char n = '0';
    ASSERT_TRUE(INCN(n) == '1');
    ASSERT_TRUE(DECN(n) == '9');
    n = '9';
    ASSERT_TRUE(INCN(n) == '0');

    // Test ASCII to numeric digit conversion
    ASSERT_TRUE(charToDigit('0') == 0);
    ASSERT_TRUE(charToDigit('5') == 5);
    ASSERT_TRUE(charToDigit('9') == 9);
    ASSERT_TRUE(charToDigit('X') == 0);
    ASSERT_TRUE(aton('7') == 7);

    PASS();
}

void test_calibration_class() {
    TEST("Calibration class offset staging and persistence");
    Calibration::resetHostStorage();

    Calibration cal;
    cal.begin();
    ASSERT_NEAR(cal.getOffset(), 0.0f, 1e-4);
    ASSERT_TRUE(!cal.isCalibrated());

    // Setting offset and wrap normalization
    cal.setOffset(4.2f);
    ASSERT_NEAR(cal.getOffset(), 4.2f, 1e-4);
    ASSERT_TRUE(cal.isCalibrated());

    // Wrap-around normalization > 180 and < -180
    cal.setOffset(190.0f);
    ASSERT_NEAR(cal.getOffset(), -170.0f, 1e-4);

    cal.setOffset(-200.0f);
    ASSERT_NEAR(cal.getOffset(), 160.0f, 1e-4);

    // Snapping: target = 10.0, raw = 355.0 -> delta = +15.0
    cal.snap(10.0, 355.0);
    ASSERT_NEAR(cal.getOffset(), 15.0f, 1e-4);

    // Staging and proposed offset manipulation
    cal.reset();
    ASSERT_NEAR(cal.getOffset(), 0.0f, 1e-4);
    ASSERT_TRUE(!cal.isCalibrated());

    cal.stageProposedOffset(5.0f);
    ASSERT_NEAR(cal.getProposedOffset(), 5.0f, 1e-4);
    ASSERT_NEAR(cal.getOffset(), 0.0f, 1e-4); // Active unchanged until commit

    cal.adjustProposedOffset(0.1f);
    ASSERT_NEAR(cal.getProposedOffset(), 5.1f, 1e-4);

    cal.adjustProposedOffset(-0.2f);
    ASSERT_NEAR(cal.getProposedOffset(), 4.9f, 1e-4);

    cal.snapProposed(45.0, 40.0); // +5.0
    ASSERT_NEAR(cal.getProposedOffset(), 5.0f, 1e-4);

    cal.commitProposed();
    ASSERT_NEAR(cal.getOffset(), 5.0f, 1e-4);

    // Persistence verification: new instance loads persisted value
    Calibration cal2;
    cal2.begin();
    ASSERT_NEAR(cal2.getOffset(), 5.0f, 1e-4);
    ASSERT_TRUE(cal2.isCalibrated());

    // Bearing application
    ASSERT_NEAR(cal2.apply(358.0), 3.0, 1e-4);

    // In-memory update without persistence (used during Self-Test demo to avoid flash wear)
    cal2.setOffset(4.2f, false);
    ASSERT_NEAR(cal2.getOffset(), 4.2f, 1e-4);
    Calibration cal3;
    cal3.begin();
    ASSERT_NEAR(cal3.getOffset(), 5.0f, 1e-4); // NVS storage preserved at 5.0f!

    PASS();
}

void test_gps_simulator() {
    TEST("GpsSimulator synthetic sentences and virtual rover displacement");
    GpsSimulator sim;
    ASSERT_TRUE(!sim.isActive());
    ASSERT_TRUE(sim.getPacketCount() == 0);

    // Checksum verification
    uint8_t csum = GpsSimulator::computeChecksum("$GNHDT,123.4,T");
    ASSERT_TRUE(csum != 0);

    // Sentence injection and callback
    static bool sentenceReceived = false;
    static std::string lastSentence;
    sim.injectSentence("$GNHDT,045.0,T*26", [](const char *s) {
        sentenceReceived = true;
        lastSentence = s;
    }, 1000);

    ASSERT_TRUE(sentenceReceived);
    ASSERT_STR_EQ(lastSentence.c_str(), "$GNHDT,045.0,T*26");
    ASSERT_TRUE(sim.isActive());
    ASSERT_TRUE(sim.getPacketCount() == 1);
    ASSERT_TRUE(sim.getLastInjectionMillis() == 1000);

    // Synthetic KSXT generation & roundtrip parsing
    char ksxtBuf[256];
    ASSERT_TRUE(GpsSimulator::generateKsxt(ksxtBuf, sizeof(ksxtBuf),
                                          "20261106180000.00", 38.35412, -119.45821,
                                          125.5, BEARING_FIXED));
    float hOut = 0.0f;
    BearingQuality qOut = BEARING_LOST;
    ASSERT_TRUE(parseKsxtHeading(ksxtBuf, hOut, qOut));
    ASSERT_NEAR(hOut, 125.5, 0.01);
    ASSERT_TRUE(qOut == BEARING_FIXED);

    GeoPoint ptOut;
    ASSERT_TRUE(parseKsxtLocation(ksxtBuf, ptOut));
    ASSERT_NEAR(ptOut.latitude, 38.35412, 1e-5);
    ASSERT_NEAR(ptOut.longitude, -119.45821, 1e-5);

    // Synthetic HDT generation & roundtrip parsing
    char hdtBuf[64];
    ASSERT_TRUE(GpsSimulator::generateHdt(hdtBuf, sizeof(hdtBuf), 270.5));
    ASSERT_TRUE(parseHDT(hdtBuf, &hOut, &qOut));
    ASSERT_NEAR(hOut, 270.5, 0.01);

    // Virtual rover displacement math
    GeoPoint origin(38.35412, -119.45821, true); // CM87wa center
    GeoPoint displaced10km = GpsSimulator::calculateRoverDisplacement(origin, 10.0, 45.0);
    double dist10m = 0.0, brg10 = 0.0;
    calculateWgs84(origin, displaced10km, dist10m, brg10);
    ASSERT_NEAR(dist10m / 1000.0, 10.0, 0.2); // within 200m over 10km planar approximation
    ASSERT_NEAR(brg10, 45.0, 1.0);
    ASSERT_TRUE(isRoverTransitInsideAlert(displaced10km, origin, 16.0));

    GeoPoint displaced20km = GpsSimulator::calculateRoverDisplacement(origin, 20.0, 45.0);
    double dist20m = 0.0, brg20 = 0.0;
    calculateWgs84(origin, displaced20km, dist20m, brg20);
    ASSERT_NEAR(dist20m / 1000.0, 20.0, 0.4);
    ASSERT_TRUE(!isRoverTransitInsideAlert(displaced20km, origin, 16.0));

    PASS();
}

void test_gps_manager() {
    TEST("GpsManager streaming sentence assembly, watchdog, and health evaluation");
    GpsManager gm;
    ASSERT_TRUE(!gm.hasHeading());
    ASSERT_TRUE(!gm.hasLocation());
    ASSERT_TRUE(!gm.hasTime());
    ASSERT_TRUE(gm.getTotalBytesReceived() == 0);

    // Ingest synthetic KSXT sentence byte by byte via feedByte
    char ksxtBuf[256];
    GpsSimulator::generateKsxt(ksxtBuf, sizeof(ksxtBuf),
                              "20261106180000.00", 38.35412, -119.45821,
                              123.4, BEARING_FIXED);

    size_t len = strlen(ksxtBuf);
    for (size_t i = 0; i < len; ++i) {
        gm.feedByte((uint8_t)ksxtBuf[i], 1000);
    }

    ASSERT_TRUE(gm.hasHeading());
    ASSERT_NEAR(gm.getHeading(), std::fmod(123.4 + 270.0, 360.0), 0.1);
    ASSERT_TRUE(gm.getBearingQuality() == BEARING_FIXED);
    ASSERT_TRUE(gm.getLastHeadingUpdate() == 1000);

    ASSERT_TRUE(gm.hasLocation());
    ASSERT_NEAR(gm.getLocation().latitude, 38.35412, 1e-5);
    ASSERT_NEAR(gm.getLocation().longitude, -119.45821, 1e-5);

    ASSERT_TRUE(gm.hasTime());
    ASSERT_TRUE(gm.getHours() == 18);
    ASSERT_TRUE(gm.getMinutes() == 0);

    // Watchdog check before timeout
    gm.checkStaleness(1500); // 500 ms elapsed
    ASSERT_TRUE(gm.getBearingQuality() == BEARING_FIXED);

    // Watchdog check after timeout (HEADING_TIMEOUT_MS = 1500)
    gm.checkStaleness(2501); // 1501 ms elapsed -> BEARING_LOST
    ASSERT_TRUE(gm.getBearingQuality() == BEARING_LOST);

    // Feed fresh heading recovery
    gm.feedSentence(ksxtBuf, 3000);
    ASSERT_TRUE(gm.getBearingQuality() == BEARING_FIXED);
    ASSERT_TRUE(gm.getLastHeadingUpdate() == 3000);

    // Stream health evaluation
    GpsLinkVerdict v = gm.evaluateStreamHealth(3000);
    ASSERT_TRUE(v == GPS_LINK_OK_FIXED);

    // GLL sentence ingestion with standard South and West indicators
    const char *gllStandard = "$GNGLL,3821.2472,S,11927.4926,W,193000.00,A*3C";
    gm.feedSentence(gllStandard, 3100);
    ASSERT_TRUE(gm.hasLocation());
    ASSERT_NEAR(gm.getLocation().latitude, -38.35412, 1e-4);
    ASSERT_NEAR(gm.getLocation().longitude, -119.45821, 1e-4);
    ASSERT_TRUE(gm.getHours() == 19);
    ASSERT_TRUE(gm.getMinutes() == 30);

    // Malformed/truncated GLL sentences must be rejected safely without out-of-bounds reads
    gm.feedSentence("$GNGLL,38*12", 3200);
    gm.feedSentence("$GNGLL,,,,,", 3300);
    gm.feedSentence("$GNGLL", 3400);

    // Watchdog staleness across 32-bit millis() rollover
    gm.setHeading(90.0f, BEARING_FIXED, 0xFFFFFFF0UL);
    ASSERT_TRUE(gm.getBearingQuality() == BEARING_FIXED);
    gm.checkStaleness(1500UL); // 1500 - 0xFFFFFFF0 = 1516 ms >= 1500 ms -> BEARING_LOST
    ASSERT_TRUE(gm.getBearingQuality() == BEARING_LOST);

    // Bidirectional TX command transmission
    std::string sentData;
    gm.setTxHandler([](const uint8_t *data, size_t len, void *ctx) {
        auto *s = static_cast<std::string*>(ctx);
        if (s) s->append(reinterpret_cast<const char*>(data), len);
    }, &sentData);
    ASSERT_TRUE(gm.sendCommand("$PCFG,SAVE"));
    ASSERT_STR_EQ(sentData.c_str(), "$PCFG,SAVE\r\n");

    // Malformed & truncated NMEA boundary safety
    gm.feedSentence("$GNGLL");
    gm.feedSentence("$GPGLL");
    gm.feedSentence("$GNGLL,");

    PASS();
}

void test_gps_tx_discovery() {
    TEST("GNSS TX discovery probe state machine, retries, and response parsing");
    GpsManager gm;

    // 1. Initial State
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Unknown);
    ASSERT_TRUE(!gm.isSendAvailable());
    ASSERT_TRUE(gm.getProbeRetries() == 0);
    ASSERT_TRUE(gm.getLastProbeTime() == 0);
    ASSERT_STR_EQ(gm.getTxStateString(), "UNKNOWN");

    std::string sentData;
    gm.setTxHandler([](const uint8_t *data, size_t len, void *ctx) {
        auto *s = static_cast<std::string*>(ctx);
        if (s) s->append(reinterpret_cast<const char*>(data), len);
    }, &sentData);

    // 2. Start Probe
    gm.probeTx(1000);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    ASSERT_TRUE(!gm.isSendAvailable());
    ASSERT_TRUE(gm.getLastProbeTime() == 1000);
    ASSERT_TRUE(gm.getProbeRetries() == 0);
    ASSERT_STR_EQ(gm.getTxStateString(), "PROBING");
    ASSERT_STR_EQ(sentData.c_str(), "version\r\n");

    // Normal NMEA or non-response streams must not trigger probe acknowledgment
    gm.feedSentence("$GNGLL,3821.2472,N,11927.4926,W,193000.00,A*3C", 1020);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    ASSERT_TRUE(!gm.isSendAvailable());

    // 3. Receive <OK acknowledgment -> Available
    gm.feedSentence("<OK", 1050);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Available);
    ASSERT_TRUE(gm.isSendAvailable());
    ASSERT_STR_EQ(gm.getTxStateString(), "AVAILABLE");

    // 4. Manual re-probe from Available
    sentData.clear();
    gm.probeTx(2000);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    ASSERT_TRUE(!gm.isSendAvailable());
    ASSERT_TRUE(gm.getLastProbeTime() == 2000);
    ASSERT_STR_EQ(sentData.c_str(), "version\r\n");

    // Acknowledge with #VERSIONA log
    gm.feedSentence("#VERSIONA,91,GPS,FINE,2320,150123000,0,0,18,0;UM982,R4.10Build11252*9543ab12", 2100);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Available);
    ASSERT_TRUE(gm.isSendAvailable());

    // 5. Manual re-probe and $command response
    sentData.clear();
    gm.probeTx(3000);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    gm.feedSentence("$command,version,response: OK*24", 3100);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Available);
    ASSERT_TRUE(gm.isSendAvailable());

    // 6. Byte-by-byte ingestion of acknowledgment (< OK with whitespace)
    sentData.clear();
    gm.probeTx(4000);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    const char *replyWithSpace = "< OK\r\n";
    for (size_t i = 0; replyWithSpace[i]; ++i) {
        gm.feedByte((uint8_t)replyWithSpace[i], 4050);
    }
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Available);
    ASSERT_TRUE(gm.isSendAvailable());

    // 7. Timeout and Retry Sequence to Unavailable
    struct ProbeCallbackData {
        GpsTxState state = GpsTxState::Unknown;
        std::string msg;
    } probeData;

    gm.setOnProbeResult([](GpsTxState state, const char *msg, void *ctx) {
        auto *p = static_cast<ProbeCallbackData*>(ctx);
        if (p) {
            p->state = state;
            p->msg = msg ? msg : "";
        }
    }, &probeData);

    sentData.clear();
    gm.probeTx(5000);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    ASSERT_TRUE(gm.getProbeRetries() == 0);
    ASSERT_STR_EQ(sentData.c_str(), "version\r\n");

    // Update before timeout (500 ms elapsed)
    gm.update(5500);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    ASSERT_TRUE(gm.getProbeRetries() == 0);

    // Timeout: Retry 1 at t = 6000 (1000 ms elapsed)
    gm.update(6000);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    ASSERT_TRUE(gm.getProbeRetries() == 1);
    ASSERT_TRUE(gm.getLastProbeTime() == 6000);
    ASSERT_STR_EQ(sentData.c_str(), "version\r\nversion\r\n");
    ASSERT_TRUE(probeData.state == GpsTxState::Probing);
    ASSERT_TRUE(probeData.msg.find("retrying (attempt 1/2)") != std::string::npos);

    // Before second timeout (500 ms elapsed)
    gm.update(6500);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    ASSERT_TRUE(gm.getProbeRetries() == 1);

    // Timeout: Retry 2 at t = 7000 (1000 ms elapsed)
    gm.update(7000);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    ASSERT_TRUE(gm.getProbeRetries() == 2);
    ASSERT_TRUE(gm.getLastProbeTime() == 7000);
    ASSERT_STR_EQ(sentData.c_str(), "version\r\nversion\r\nversion\r\n");
    ASSERT_TRUE(probeData.state == GpsTxState::Probing);
    ASSERT_TRUE(probeData.msg.find("retrying (attempt 2/2)") != std::string::npos);

    // Before expiration (500 ms elapsed)
    gm.update(7500);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    ASSERT_TRUE(gm.getProbeRetries() == 2);

    // Timeout: Max retries (2) exceeded at t = 8000 -> Unavailable
    gm.update(8000);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Unavailable);
    ASSERT_TRUE(!gm.isSendAvailable());
    ASSERT_STR_EQ(gm.getTxStateString(), "UNAVAILABLE");
    ASSERT_TRUE(probeData.state == GpsTxState::Unavailable);
    ASSERT_TRUE(probeData.msg.find("No response from receiver") != std::string::npos);
    // Ensure no additional probe was sent on transition to Unavailable
    ASSERT_STR_EQ(sentData.c_str(), "version\r\nversion\r\nversion\r\n");

    // Subsequent updates when Unavailable should not transmit
    gm.update(9000);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Unavailable);
    ASSERT_STR_EQ(sentData.c_str(), "version\r\nversion\r\nversion\r\n");

    // 8. Manual re-probe from Unavailable
    sentData.clear();
    gm.probeTx(10000);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    ASSERT_TRUE(gm.getProbeRetries() == 0);
    ASSERT_TRUE(gm.getLastProbeTime() == 10000);
    ASSERT_STR_EQ(sentData.c_str(), "version\r\n");

    // 9. Response callback registration
    std::string lastResponse;
    gm.setOnResponse([](const char *resp, void *ctx) {
        auto *s = static_cast<std::string*>(ctx);
        if (s) *s = resp;
    }, &lastResponse);

    gm.feedSentence("<OK", 10050);
    ASSERT_STR_EQ(lastResponse.c_str(), "<OK");
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Available);
    ASSERT_TRUE(probeData.state == GpsTxState::Available);
    ASSERT_TRUE(probeData.msg.find("Receiver acknowledged") != std::string::npos);

    gm.feedSentence("#MODE,ROVER,UAV", 10100);
    ASSERT_STR_EQ(lastResponse.c_str(), "#MODE,ROVER,UAV");

    // 10. Millis rollover handling
    gm.probeTx(0xFFFFFFF0UL);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    gm.update(1000UL); // 1016 ms elapsed across 0xFFFFFFFF rollover -> retry 1
    ASSERT_TRUE(gm.getProbeRetries() == 1);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);

    // 11. Auto-probe upon initial stream sentence arrival from Unknown state
    GpsManager gmAuto;
    std::string autoSentData;
    gmAuto.setTxHandler([](const uint8_t *data, size_t len, void *ctx) {
        auto *s = static_cast<std::string*>(ctx);
        if (s) s->append(reinterpret_cast<const char*>(data), len);
    }, &autoSentData);
    ASSERT_TRUE(gmAuto.getTxState() == GpsTxState::Unknown);
    gmAuto.feedSentence("$GNGLL,3821.2472,N,11927.4926,W,193000.00,A*3C", 100);
    ASSERT_TRUE(gmAuto.getTxState() == GpsTxState::Probing);
    ASSERT_STR_EQ(autoSentData.c_str(), "version\r\n");

    // Receiver acknowledges auto-probe
    gmAuto.feedSentence("<OK", 150);
    ASSERT_TRUE(gmAuto.getTxState() == GpsTxState::Available);

    // 12. Stream silence timeout (>= 5000 ms) resets state to Unknown, and fresh data re-probes
    gmAuto.checkStaleness(5151); // 5001 ms elapsed since 150 -> resets to Unknown
    ASSERT_TRUE(gmAuto.getTxState() == GpsTxState::Unknown);
    autoSentData.clear();
    gmAuto.feedSentence("$KSXT,20261110180000.00,119.45,38.35,100.0,0.0,0.0,0.0,0,0,3,10,0*00", 5200);
    ASSERT_TRUE(gmAuto.getTxState() == GpsTxState::Probing);
    ASSERT_STR_EQ(autoSentData.c_str(), "version\r\n");

    PASS();
}

void test_gps_config_pipeline() {
    TEST("GpsConfigPipeline sequential commands, safeguards, and stream verification");
    GpsManager gm;

    // Helper lambda to make TX available
    auto makeTxAvailable = [&gm]() {
        gm.probeTx(100);
        gm.feedSentence("<OK", 150);
        ASSERT_TRUE(gm.isSendAvailable());
    };

    // 1. TX unavailable rejection guard
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Unknown);
    ASSERT_TRUE(!gm.startConfiguration(0.0f, 2.5f, true, 1000));
    ASSERT_TRUE(gm.getConfigPipeline().isFailed());
    ASSERT_TRUE(gm.getConfigPipeline().getFailureReason() == ConfigFailureReason::TxNotAvailable);
    ASSERT_STR_EQ(gm.getConfigPipeline().getFailureReasonString(), "TX_NOT_AVAILABLE");

    // Make TX available
    makeTxAvailable();

    std::string sentData;
    gm.setTxHandler([](const uint8_t *data, size_t len, void *ctx) {
        auto *s = static_cast<std::string*>(ctx);
        if (s) s->append(reinterpret_cast<const char*>(data), len);
    }, &sentData);

    // 2. Full successful configuration sequence without baseline constraint
    sentData.clear();
    ASSERT_TRUE(gm.startConfiguration(0.0f, 2.5f, true, 1000));
    auto &pipe = gm.getConfigPipeline();
    ASSERT_TRUE(pipe.isRunning());
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::ModeRoverUav);
    ASSERT_STR_EQ(sentData.c_str(), "MODE ROVER UAV\r\n");

    // Acknowledge step 1 -> Step 2 CONFIG SIGNALGROUP 3 6
    sentData.clear();
    gm.feedSentence("<OK", 1050);
    ASSERT_TRUE(pipe.isRunning());
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::ConfigSignalGroup);
    ASSERT_STR_EQ(sentData.c_str(), "CONFIG SIGNALGROUP 3 6\r\n");

    // Acknowledge step 2 -> Step 3 UNLOG COM1
    sentData.clear();
    gm.feedSentence("<OK", 1100);
    ASSERT_TRUE(pipe.isRunning());
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::UnlogCom1);
    ASSERT_STR_EQ(sentData.c_str(), "UNLOG COM1\r\n");

    // Acknowledge step 3 -> Step 4 KSXT com1 0.2
    sentData.clear();
    gm.feedSentence("<OK", 1150);
    ASSERT_TRUE(pipe.isRunning());
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::KsxtOutput);
    ASSERT_STR_EQ(sentData.c_str(), "KSXT com1 0.2\r\n");

    // Acknowledge step 4 -> Step 5 CONFIG HEADING FIXLENGTH (standard on all builds)
    sentData.clear();
    gm.feedSentence("<OK", 1200);
    ASSERT_TRUE(pipe.isRunning());
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::HeadingFixLength);
    ASSERT_STR_EQ(sentData.c_str(), "CONFIG HEADING FIXLENGTH\r\n");

    // Acknowledge step 5 -> Step 6 SAVECONFIG (explicit baseline length skipped when baselineCm == 0)
    sentData.clear();
    gm.feedSentence("<OK", 1250);
    ASSERT_TRUE(pipe.isRunning());
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::SaveConfig);
    ASSERT_STR_EQ(sentData.c_str(), "SAVECONFIG\r\n");

    // Acknowledge step 6 -> Step 7 VerifyStream
    sentData.clear();
    gm.feedSentence("<OK", 1300);
    ASSERT_TRUE(pipe.isRunning());
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::VerifyStream);
    ASSERT_TRUE(pipe.isWaitingForStream());
    ASSERT_TRUE(sentData.empty()); // No command sent while waiting for stream

    // Feed a valid $KSXT sentence to complete stream verification
    char ksxtBuf[256];
    GpsSimulator::generateKsxt(ksxtBuf, sizeof(ksxtBuf),
                              "20261109120000.00", 37.7749, -122.4194,
                              90.0, BEARING_FIXED);
    gm.feedSentence(ksxtBuf, 1350);
    ASSERT_TRUE(pipe.isSuccess());
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::Done);
    ASSERT_STR_EQ(pipe.getStateString(), "SUCCESS");

    // 3. Full configuration sequence WITH baseline length constraint (e.g. 101.6 cm, tol 2.5 cm)
    pipe.reset();
    ASSERT_TRUE(pipe.isIdle());
    sentData.clear();
    ASSERT_TRUE(gm.startConfiguration(101.6f, 2.5f, false, 2000)); // verifyStream = false
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::ModeRoverUav);
    ASSERT_STR_EQ(sentData.c_str(), "MODE ROVER UAV\r\n");

    sentData.clear();
    gm.feedSentence("<OK", 2050); // MODE -> SIGNALGROUP
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::ConfigSignalGroup);
    ASSERT_STR_EQ(sentData.c_str(), "CONFIG SIGNALGROUP 3 6\r\n");

    sentData.clear();
    gm.feedSentence("<OK", 2100); // SIGNALGROUP -> UNLOG COM1
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::UnlogCom1);
    ASSERT_STR_EQ(sentData.c_str(), "UNLOG COM1\r\n");

    sentData.clear();
    gm.feedSentence("<OK", 2150); // UNLOG -> KSXT
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::KsxtOutput);
    ASSERT_STR_EQ(sentData.c_str(), "KSXT com1 0.2\r\n");

    sentData.clear();
    gm.feedSentence("<OK", 2200); // KSXT -> CONFIG HEADING FIXLENGTH
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::HeadingFixLength);
    ASSERT_STR_EQ(sentData.c_str(), "CONFIG HEADING FIXLENGTH\r\n");

    sentData.clear();
    gm.feedSentence("<OK", 2250); // FIXLENGTH -> CONFIG HEADING LENGTH 101.6 2.5
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::HeadingLength);
    ASSERT_STR_EQ(sentData.c_str(), "CONFIG HEADING LENGTH 101.6 2.5\r\n");

    sentData.clear();
    gm.feedSentence("<OK", 2300); // LENGTH -> SAVECONFIG
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::SaveConfig);
    ASSERT_STR_EQ(sentData.c_str(), "SAVECONFIG\r\n");

    // Acknowledge SAVECONFIG -> with verifyStream = false, finishes immediately!
    sentData.clear();
    gm.feedSentence("<OK", 2350);
    ASSERT_TRUE(pipe.isSuccess());
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::Done);

    // 4. Flash Write Safeguard: Abort on Command Rejection (SAVECONFIG must NEVER be sent)
    pipe.reset();
    sentData.clear();
    ASSERT_TRUE(gm.startConfiguration(0.0f, 2.5f, false, 3000));
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::ModeRoverUav);
    gm.feedSentence("<OK", 3050); // Advance to SIGNALGROUP
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::ConfigSignalGroup);

    // Receiver rejects command with <ERROR
    gm.feedSentence("<ERROR: Command syntax invalid", 3100);
    ASSERT_TRUE(pipe.isFailed());
    ASSERT_TRUE(pipe.getFailureReason() == ConfigFailureReason::CommandRejected);
    ASSERT_TRUE(pipe.getFailedStep() == ConfigStep::ConfigSignalGroup);
    ASSERT_STR_EQ(pipe.getFailureReasonString(), "COMMAND_REJECTED");

    // Critical assertion: SAVECONFIG must NOT appear in sentData!
    ASSERT_TRUE(sentData.find("SAVECONFIG") == std::string::npos);

    // 5. Flash Write Safeguard: Abort on Step Timeout (SAVECONFIG must NEVER be sent)
    pipe.reset();
    sentData.clear();
    ASSERT_TRUE(gm.startConfiguration(0.0f, 2.5f, false, 4000));
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::ModeRoverUav);
    gm.feedSentence("<OK", 4050); // Advance to SIGNALGROUP
    gm.feedSentence("<OK", 4100); // Advance to UNLOG COM1
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::UnlogCom1);

    // Time elapses: 500 ms (before timeout) -> still running
    gm.update(4600);
    ASSERT_TRUE(pipe.isRunning());
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::UnlogCom1);

    // Time elapses: 1000 ms elapsed -> Timeout!
    gm.update(5100);
    ASSERT_TRUE(pipe.isFailed());
    ASSERT_TRUE(pipe.getFailureReason() == ConfigFailureReason::StepTimeout);
    ASSERT_TRUE(pipe.getFailedStep() == ConfigStep::UnlogCom1);
    ASSERT_STR_EQ(pipe.getFailureReasonString(), "STEP_TIMEOUT");

    // Critical assertion: SAVECONFIG must NOT appear in sentData!
    ASSERT_TRUE(sentData.find("SAVECONFIG") == std::string::npos);

    // 6. Stream Verification Timeout
    pipe.reset();
    sentData.clear();
    ASSERT_TRUE(gm.startConfiguration(0.0f, 2.5f, true, 6000));
    gm.feedSentence("<OK", 6050); // MODE
    gm.feedSentence("<OK", 6100); // SIGNALGROUP
    gm.feedSentence("<OK", 6150); // UNLOG
    gm.feedSentence("<OK", 6200); // KSXT
    gm.feedSentence("<OK", 6250); // FIXLENGTH
    gm.feedSentence("<OK", 6300); // SAVECONFIG
    ASSERT_TRUE(pipe.getCurrentStep() == ConfigStep::VerifyStream);

    // Advance time: 1000 ms (< 1500 ms verify timeout) -> still waiting
    gm.update(7300);
    ASSERT_TRUE(pipe.isWaitingForStream());

    // Advance time: 1500 ms elapsed -> Stream verification timeout!
    gm.update(7801);
    ASSERT_TRUE(pipe.isFailed());
    ASSERT_TRUE(pipe.getFailureReason() == ConfigFailureReason::StreamVerifyTimeout);
    ASSERT_STR_EQ(pipe.getFailureReasonString(), "STREAM_VERIFY_TIMEOUT");

    // 7. Pipeline Progress Callback and String Helpers
    struct ProgressTracker {
        std::string msg;
        ConfigStep step = ConfigStep::None;
    } tracker;

    pipe.reset();
    pipe.setOnProgress([](ConfigStep step, ConfigPipelineState, const char *msg, void *ctx) {
        auto *t = static_cast<ProgressTracker*>(ctx);
        if (t) {
            if (msg) t->msg = msg;
            t->step = step;
        }
    }, &tracker);

    ASSERT_TRUE(gm.startConfiguration(0.0f, 2.5f, false, 8000));
    ASSERT_TRUE(tracker.step == ConfigStep::ModeRoverUav);
    ASSERT_TRUE(!tracker.msg.empty());

    // String helpers coverage
    ASSERT_STR_EQ(GpsConfigPipeline::stepToString(ConfigStep::ModeRoverUav), "MODE ROVER UAV");
    ASSERT_STR_EQ(GpsConfigPipeline::stepToString(ConfigStep::ConfigSignalGroup), "CONFIG SIGNALGROUP 3 6");
    ASSERT_STR_EQ(GpsConfigPipeline::stepToString(ConfigStep::UnlogCom1), "UNLOG COM1");
    ASSERT_STR_EQ(GpsConfigPipeline::stepToString(ConfigStep::KsxtOutput), "KSXT com1 0.2");
    ASSERT_STR_EQ(GpsConfigPipeline::stepToString(ConfigStep::HeadingFixLength), "CONFIG HEADING FIXLENGTH");
    ASSERT_STR_EQ(GpsConfigPipeline::stepToString(ConfigStep::HeadingLength), "CONFIG HEADING LENGTH");
    ASSERT_STR_EQ(GpsConfigPipeline::stepToString(ConfigStep::SaveConfig), "SAVECONFIG");
    ASSERT_STR_EQ(GpsConfigPipeline::stepToString(ConfigStep::VerifyStream), "VERIFY STREAM");
    ASSERT_STR_EQ(GpsConfigPipeline::stepToString(ConfigStep::Done), "DONE");
    ASSERT_STR_EQ(GpsConfigPipeline::stepToString(ConfigStep::None), "NONE");

    pipe.setOnProgress(nullptr, nullptr);

    PASS();
}

void test_serial_cli() {
    TEST("SerialCli host USB command execution, reports, and dispatching");
    GpsManager gm;
    Calibration cal;
    GpsSimulator sim;
    SerialCli cli(gm, cal, sim);

    static std::string cliOutput;
    cliOutput.clear();
    cli.setOutputHandler([](const char *str, void *ctx) {
        auto *out = static_cast<std::string*>(ctx);
        if (out) *out += str;
    }, &cliOutput);

    // Test help command
    cli.executeCommand("help");
    ASSERT_TRUE(cliOutput.find("GNSS Compass Serial Commands") != std::string::npos);
    cliOutput.clear();

    // Test status command
    cli.executeCommand("status");
    ASSERT_TRUE(cliOutput.find("GNSS Receiver Stream Diagnosis") != std::string::npos);
    cliOutput.clear();

    // Test sim commands
    ASSERT_TRUE(!sim.isActive());
    cli.executeCommand("sim on");
    ASSERT_TRUE(sim.isActive());
    ASSERT_TRUE(cliOutput.find("Simulation mode enabled") != std::string::npos);
    cliOutput.clear();

    cli.executeCommand("sim hdg 180.5 float");
    ASSERT_TRUE(gm.hasHeading());
    ASSERT_NEAR(gm.getHeading(), std::fmod(180.5 + 270.0, 360.0), 0.1);
    ASSERT_TRUE(gm.getBearingQuality() == BEARING_FLOAT);
    ASSERT_TRUE(cliOutput.find("Heading set to 180.5") != std::string::npos);
    cliOutput.clear();

    cli.executeCommand("sim pos 38.354 -119.458");
    ASSERT_TRUE(gm.hasLocation());
    ASSERT_NEAR(gm.getLocation().latitude, 38.354, 1e-4);
    ASSERT_NEAR(gm.getLocation().longitude, -119.458, 1e-4);
    cliOutput.clear();

    cli.executeCommand("sim time 14:25");
    ASSERT_TRUE(gm.hasTime());
    ASSERT_TRUE(gm.getHours() == 14);
    ASSERT_TRUE(gm.getMinutes() == 25);
    cliOutput.clear();

    // Test cal commands: raw antenna heading is 90.5 deg (180.5 baseline + 270 deg orthogonal offset)
    cli.setTargetBearing(95.5);
    cli.executeCommand("cal set 2.0");
    ASSERT_NEAR(cal.getOffset(), 2.0f, 1e-4);
    cliOutput.clear();

    // Snap test: raw antenna heading is 90.5, target bearing is 95.5 -> snapped offset = +5.0
    cli.executeCommand("cal snap");
    ASSERT_NEAR(cal.getOffset(), 5.0f, 1e-4);
    cliOutput.clear();

    cli.executeCommand("cal zero");
    ASSERT_NEAR(cal.getOffset(), 0.0f, 1e-4);
    cliOutput.clear();

    // Raw sentence injection through CLI: 090.0 baseline
    char ksxtBuf[256];
    GpsSimulator::generateKsxt(ksxtBuf, sizeof(ksxtBuf),
                              "20261106193000.00", 38.35412, -119.45821,
                              090.0, BEARING_FIXED);
    cli.executeCommand(ksxtBuf);
    ASSERT_TRUE(gm.hasHeading());
    ASSERT_TRUE(gm.getBearingQuality() == BEARING_FIXED);
    ASSERT_TRUE(sim.isActive());

    cli.executeCommand("sim off");
    ASSERT_TRUE(!sim.isActive());

    // Whitespace trimming tests (leading and trailing spaces, tabs, e.g. 'help ')
    cliOutput.clear();
    cli.executeCommand("help   ");
    ASSERT_TRUE(cliOutput.find("=== GNSS Compass Serial Commands ===") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Unknown command") == std::string::npos);
    cliOutput.clear();

    cli.executeCommand("   status  ");
    ASSERT_TRUE(cliOutput.find("GNSS Receiver Stream Diagnosis") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Unknown command") == std::string::npos);
    cliOutput.clear();

    // Help subcommands for gps, sim, cal (non-destructive)
    cli.executeCommand("gps help");
    ASSERT_TRUE(cliOutput.find("=== GPS Receiver Commands ===") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("[GPS ERROR]") == std::string::npos);
    cliOutput.clear();

    cli.executeCommand("gps ?");
    ASSERT_TRUE(cliOutput.find("=== GPS Receiver Commands ===") != std::string::npos);
    cliOutput.clear();

    cli.executeCommand("sim help");
    ASSERT_TRUE(cliOutput.find("=== GPS Simulation Commands ===") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("[SIM ERROR]") == std::string::npos);
    ASSERT_TRUE(!sim.isActive()); // sim help must not enable simulation mode
    cliOutput.clear();

    cli.executeCommand("sim ?");
    ASSERT_TRUE(cliOutput.find("=== GPS Simulation Commands ===") != std::string::npos);
    ASSERT_TRUE(!sim.isActive());
    cliOutput.clear();

    cli.executeCommand("cal set 3.0");
    cliOutput.clear();
    cli.executeCommand("cal help");
    ASSERT_TRUE(cliOutput.find("=== Antenna Calibration Commands ===") != std::string::npos);
    ASSERT_NEAR(cal.getOffset(), 3.0f, 1e-4); // cal help must not overwrite offset
    cliOutput.clear();

    cli.executeCommand("cal ?");
    ASSERT_TRUE(cliOutput.find("=== Antenna Calibration Commands ===") != std::string::npos);
    ASSERT_NEAR(cal.getOffset(), 3.0f, 1e-4);
    cliOutput.clear();

    cli.executeCommand("  cal zero  ");
    ASSERT_NEAR(cal.getOffset(), 0.0f, 1e-4);
    ASSERT_TRUE(cliOutput.find("[CAL] Offset reset to 0.0 deg") != std::string::npos);
    cliOutput.clear();

    // Prompt '> ' tests
    cliOutput.clear();
    cli.executeCommand(""); // Empty Enter
    ASSERT_STR_EQ(cliOutput.c_str(), "> ");
    cliOutput.clear();

    cli.executeCommand("   "); // Spaces only Enter
    ASSERT_STR_EQ(cliOutput.c_str(), "> ");
    cliOutput.clear();

    cli.printPrompt();
    ASSERT_STR_EQ(cliOutput.c_str(), "> ");
    cliOutput.clear();

    // Sentence injection must NOT emit prompt
    cli.executeCommand("$GNGLL,3821.2472,N,11927.4926,W,193000.00,A*3C");
    ASSERT_TRUE(cliOutput.find("> ") == std::string::npos);
    cliOutput.clear();

    // Restart / reboot command tests
    bool restartCalled = false;
    cli.setRestartCallback([](void *ctx) {
        *static_cast<bool*>(ctx) = true;
    }, &restartCalled);

    cliOutput.clear();
    cli.executeCommand("restart");
    ASSERT_TRUE(restartCalled);
    ASSERT_TRUE(cliOutput.find("[SYSTEM] Restarting ESP32 controller...") != std::string::npos);

    restartCalled = false;
    cliOutput.clear();
    cli.executeCommand("reboot");
    ASSERT_TRUE(restartCalled);
    ASSERT_TRUE(cliOutput.find("[SYSTEM] Restarting ESP32 controller...") != std::string::npos);
    cliOutput.clear();

    PASS();
}

void test_serial_cli_gps_commands() {
    TEST("SerialCli GPS commands: probe, config, send, check, and status reporting");
    GpsManager gm;
    Calibration cal;
    GpsSimulator sim;
    BleSerialManager ble;
    SerialCli cli(gm, cal, sim, nullptr, &ble);
    cli.begin();

    std::string cliOutput;
    cli.setOutputHandler([](const char *str, void *ctx) {
        static_cast<std::string*>(ctx)->append(str);
    }, &cliOutput);

    std::string sentUartData;
    gm.setTxHandler([](const uint8_t *data, size_t len, void *ctx) {
        static_cast<std::string*>(ctx)->append(reinterpret_cast<const char*>(data), len);
    }, &sentUartData);

    // 1. Initial 'status' report with Receive-Only / Untested link
    cli.executeCommand("status", 1000);
    ASSERT_TRUE(cliOutput.find("GNSS Receiver Stream Diagnosis") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Link Status:") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("- Connection:           CONNECTED (Receive-Only Mode)") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("- TX Capability:        UNKNOWN") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("- Config State:         NO DATA") != std::string::npos);
    cliOutput.clear();

    // 2. 'gps probe' execution
    sentUartData.clear();
    cli.executeCommand("gps probe", 1100);
    ASSERT_TRUE(cliOutput.find("[GPS PROBE] Transmitting 'version'") != std::string::npos);
    ASSERT_TRUE(gm.getTxState() == GpsTxState::Probing);
    ASSERT_STR_EQ(sentUartData.c_str(), "version\r\n");
    cliOutput.clear();

    // 3. 'gps send' when TX is unavailable / probing (not yet confirmed)
    cli.executeCommand("gps send version");
    ASSERT_TRUE(cliOutput.find("[GPS] Cannot send: TX wire not connected.") != std::string::npos);
    cliOutput.clear();

    // 4. 'gps config' when TX is unavailable
    cli.executeCommand("gps config");
    ASSERT_TRUE(cliOutput.find("[GPS] TX wire not detected.") != std::string::npos);
    cliOutput.clear();

    // 5. 'gps check' when TX is unavailable
    cli.executeCommand("gps check");
    ASSERT_TRUE(cliOutput.find("[GPS] Cannot audit: TX wire not connected") != std::string::npos);
    cliOutput.clear();

    // Confirm TX by feeding <OK response
    gm.feedSentence("<OK", 1200);
    ASSERT_TRUE(gm.isSendAvailable());
    ASSERT_TRUE(cliOutput.find("Receiver acknowledged!") != std::string::npos);
    cliOutput.clear();

    // 6. Enhanced 'status' report when Bidirectional TX is confirmed
    cli.executeCommand("gps status", 1300);
    ASSERT_TRUE(cliOutput.find("- Connection:           CONNECTED (Bidirectional TX/RX Active)") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("- TX Capability:        AVAILABLE") != std::string::npos);
    cliOutput.clear();

    // 7. 'gps send <command>' when TX is available
    sentUartData.clear();
    cli.executeCommand("gps send uniloglist com1");
    ASSERT_TRUE(cliOutput.find("[GPS TX] Sent: 'uniloglist com1'") != std::string::npos);
    ASSERT_STR_EQ(sentUartData.c_str(), "uniloglist com1\r\n");
    cliOutput.clear();

    // Verify response echoes to CLI via [GPS RX]
    gm.feedSentence("<OK", 1400);
    ASSERT_TRUE(cliOutput.find("[GPS RX] <OK") != std::string::npos);
    cliOutput.clear();

    // Empty send usage check
    cli.executeCommand("gps send");
    ASSERT_TRUE(cliOutput.find("[GPS ERROR] Usage: gps send") != std::string::npos);
    cliOutput.clear();

    // 8. 'gps check' / 'gps audit' query commands & structured report parsing
    sentUartData.clear();
    cli.executeCommand("gps check");
    ASSERT_TRUE(cliOutput.find("[GPS AUDIT] Querying receiver parameters") != std::string::npos);
    ASSERT_TRUE(sentUartData.find("VERSION\r\n") != std::string::npos);
    ASSERT_TRUE(sentUartData.find("MODE\r\n") != std::string::npos);
    ASSERT_TRUE(sentUartData.find("UNILOGLIST COM1\r\n") != std::string::npos);
    ASSERT_TRUE(sentUartData.find("LOG COM1 HEADINGSTATUSA ONCE\r\n") != std::string::npos);
    cliOutput.clear();

    // Feed Unicore UM982 response lines including $command echoes
    gm.feedSentence("$command,version,response: OK*76");
    gm.feedSentence("#VERSION,98,GPS,UNKNOWN,1,14.733,30,0,0,18;UM982,R4.10Build13495,HRPT00-S10C-P,2310415000012-LR23C1261413487,ff2ab7d1d50ed90e,2024/04/02*d5252814");
    gm.feedSentence("$command,mode,response: OK*27");
    gm.feedSentence("#MODE,98,GPS,UNKNOWN,1,14.733,30,0,0,18;MODE ROVER UAV,*384fe96e");
    gm.feedSentence("$command,uniloglist com1,response: OK*3c");
    gm.feedSentence("#UNILOGLIST,98,GPS,UNKNOWN,1,14.733,30,0,0,18;");
    gm.feedSentence("< 1");
    gm.feedSentence("< KSXT COM1 0.2 ");
    gm.feedSentence("$command,log com1 headingstatusa once,response: OK*47");
    gm.feedSentence("#HEADINGSTATUSA,98,GPS,UNKNOWN,1,14.733,30,0,0,18;101.6000,2.5000,0.0000,0.0000,0.0000,0.0000*0cf05c74");

    // $command echoes must be suppressed during audit
    ASSERT_TRUE(cliOutput.find("$command") == std::string::npos);
    // Structured audit report card must be rendered
    ASSERT_TRUE(cliOutput.find("GNSS Receiver Audit Report") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Hardware Model: UM982 (PN: HRPT00-S10C-P)") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Serial Number:  2310415000012-LR23C1261413487") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Firmware:       R4.10Build13495 (2024/04/02)") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Operating Mode: ROVER UAV") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("COM1 Output:    KSXT COM1 0.2s (5 Hz)") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Baseline Range: 101.6 cm (± 2.5 cm)  [CONSTRAINED]") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Overall Config: [OK] Optimal for Dual-Antenna Compass") != std::string::npos);
    cliOutput.clear();

    // 9. 'gps config' execution and progress mirroring
    sentUartData.clear();
    cli.executeCommand("gps config", 2000);
    ASSERT_TRUE(cliOutput.find("[GPS CONFIG] Initiating configuration pipeline") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("[GPS CONFIG] Starting receiver configuration...") != std::string::npos);
    ASSERT_TRUE(gm.getConfigPipeline().isRunning());
    cliOutput.clear();

    // Advance pipeline step-by-step and verify CLI output
    gm.feedSentence("<OK", 2050); // MODE -> SIGNALGROUP
    gm.feedSentence("<OK", 2100); // SIGNALGROUP -> UNLOG
    gm.feedSentence("<OK", 2150); // UNLOG -> KSXT
    gm.feedSentence("<OK", 2200); // KSXT -> FIXLENGTH
    gm.feedSentence("<OK", 2250); // FIXLENGTH -> SAVECONFIG
    gm.feedSentence("<OK", 2300); // SAVECONFIG -> VerifyStream
    ASSERT_TRUE(cliOutput.find("[GPS CONFIG] Settings saved. Verifying KSXT 5 Hz stream...") != std::string::npos);
    cliOutput.clear();

    // Complete stream verification
    char ksxtSentence[256];
    GpsSimulator::generateKsxt(ksxtSentence, sizeof(ksxtSentence),
                              "20261109120000.00", 37.7749, -122.4194,
                              90.0, BEARING_FIXED);
    gm.feedSentence(ksxtSentence, 2350);
    ASSERT_TRUE(cliOutput.find("[GPS CONFIG] Complete! Receiver configured at 5 Hz KSXT.") != std::string::npos);
    cliOutput.clear();

    // 10. 'gps config baseline 101.6 2.5' syntax
    gm.getConfigPipeline().reset();
    cli.executeCommand("gps config baseline 101.6 2.5", 3000);
    ASSERT_TRUE(cliOutput.find("Baseline: 101.6 cm, Tol: 2.5 cm") != std::string::npos);
    ASSERT_NEAR(gm.getConfigPipeline().getBaselineCm(), 101.6f, 1e-4);
    ASSERT_NEAR(gm.getConfigPipeline().getToleranceCm(), 2.5f, 1e-4);
    cliOutput.clear();

    // 11. BLE Wireless transport execution
    cli.setOutputHandler(nullptr, nullptr);
    ble.setConnected(true);
    ble.setSubscribed(true);
    ble.clearTxBuffer();
    ble.simulateRx("gps probe\r\n", 11);
    ASSERT_TRUE(cli.getActiveSource() == CLI_SOURCE_BLE);
    ASSERT_TRUE(ble.getTxBuffer().find("[GPS PROBE] Transmitting 'version'") != std::string::npos);

    // 12. 'ble' status, suffix configuration, and diagnostics toggle over BLE transport
    ble.clearTxBuffer();
    ble.simulateRx("ble suffix\r\n", 12);
    ASSERT_TRUE(ble.getTxBuffer().find("Device name: GNSS-Compass-test") != std::string::npos);
    ble.clearTxBuffer();

    ble.simulateRx("ble suffix Rover-42\r\n", 21);
    ASSERT_TRUE(ble.getTxBuffer().find("Device name updated to: GNSS-Compass-Rover-42") != std::string::npos);
    ASSERT_TRUE(ble.getTxBuffer().find("Saved to non-volatile storage") != std::string::npos);
    ASSERT_TRUE(ble.getTxBuffer().find("scan cache") != std::string::npos);
    ble.clearTxBuffer();

    ble.simulateRx("ble suffix reset\r\n", 18);
    ASSERT_TRUE(ble.getTxBuffer().find("Device name reset to default: GNSS-Compass-test") != std::string::npos);
    ble.clearTxBuffer();

    ble.simulateRx("ble suffix 12345678901234567\r\n", 29);
    ASSERT_TRUE(ble.getTxBuffer().find("Suffix too long") != std::string::npos);
    ble.clearTxBuffer();

    ble.simulateRx("ble suffix bad name\r\n", 21);
    ASSERT_TRUE(ble.getTxBuffer().find("Invalid suffix") != std::string::npos);
    ble.clearTxBuffer();

    ble.simulateRx("ble diag on\r\n", 13);
    ASSERT_TRUE(ble.isDiagEnabled());
    ASSERT_TRUE(ble.getTxBuffer().find("Diagnostics ON") != std::string::npos);
    ble.clearTxBuffer();
    ble.simulateRx("ble\r\n", 5);
    ASSERT_TRUE(ble.getTxBuffer().find("Connected: yes") != std::string::npos);
    ASSERT_TRUE(ble.getTxBuffer().find("Diagnostics: on") != std::string::npos);
    ASSERT_TRUE(ble.getTxBuffer().find("TX queue:") != std::string::npos);
    ble.simulateRx("ble diag off\r\n", 14);
    ASSERT_TRUE(!ble.isDiagEnabled());

    // 13. 'gps check' on-demand probe when TX state is Unknown
    GpsManager gmCheck;
    Calibration calCheck;
    GpsSimulator simCheck;
    SerialCli cliCheck(gmCheck, calCheck, simCheck);
    cliCheck.begin();

    std::string checkOutput;
    cliCheck.setOutputHandler([](const char *str, void *ctx) {
        static_cast<std::string*>(ctx)->append(str);
    }, &checkOutput);

    std::string checkSentUart;
    gmCheck.setTxHandler([](const uint8_t *data, size_t len, void *ctx) {
        static_cast<std::string*>(ctx)->append(reinterpret_cast<const char*>(data), len);
    }, &checkSentUart);

    ASSERT_TRUE(gmCheck.getTxState() == GpsTxState::Unknown);
    cliCheck.executeCommand("gps check", 500);
    ASSERT_TRUE(checkOutput.find("[GPS AUDIT] Testing TX connection on GPIO 43 before query...") != std::string::npos);
    ASSERT_TRUE(gmCheck.getTxState() == GpsTxState::Probing);
    ASSERT_STR_EQ(checkSentUart.c_str(), "version\r\n");

    // Receiver acknowledges: audit queries must execute automatically
    checkSentUart.clear();
    gmCheck.feedSentence("<OK", 550);
    ASSERT_TRUE(gmCheck.isSendAvailable());
    ASSERT_TRUE(checkOutput.find("Receiver acknowledged!") != std::string::npos);
    ASSERT_TRUE(checkOutput.find("[GPS AUDIT] Querying receiver parameters") != std::string::npos);
    ASSERT_TRUE(checkSentUart.find("VERSION\r\n") != std::string::npos);
    ASSERT_TRUE(checkSentUart.find("MODE\r\n") != std::string::npos);
    ASSERT_TRUE(checkSentUart.find("UNILOGLIST COM1\r\n") != std::string::npos);
    ASSERT_TRUE(checkSentUart.find("LOG COM1 HEADINGSTATUSA ONCE\r\n") != std::string::npos);

    PASS();
}

void test_input_manager_hit_testing() {
    TEST("InputManager touch hit-testing and grid character translation");

    // Local Grid Hit Area (100..340, 0..75)
    ASSERT_TRUE(InputManager::isLocalGridTouched(100, 0));
    ASSERT_TRUE(InputManager::isLocalGridTouched(340, 75));
    ASSERT_TRUE(InputManager::isLocalGridTouched(220, 35));
    ASSERT_TRUE(!InputManager::isLocalGridTouched(99, 35));
    ASSERT_TRUE(!InputManager::isLocalGridTouched(341, 35));
    ASSERT_TRUE(!InputManager::isLocalGridTouched(220, 76));

    // Target Grid Hit Area (50..430, 70..200)
    ASSERT_TRUE(InputManager::isTargetGridTouched(50, 70));
    ASSERT_TRUE(InputManager::isTargetGridTouched(430, 200));
    ASSERT_TRUE(InputManager::isTargetGridTouched(200, 150));
    ASSERT_TRUE(!InputManager::isTargetGridTouched(49, 150));
    ASSERT_TRUE(!InputManager::isTargetGridTouched(431, 150));
    ASSERT_TRUE(!InputManager::isTargetGridTouched(200, 69));
    ASSERT_TRUE(!InputManager::isTargetGridTouched(200, 201));

    // Target Grid Character Column Mapping (REMSTARTX=80, CHAR_W(REMSIZE)=48)
    ASSERT_TRUE(InputManager::getTargetGridCharFromTouch(80) == 0);
    ASSERT_TRUE(InputManager::getTargetGridCharFromTouch(127) == 0);
    ASSERT_TRUE(InputManager::getTargetGridCharFromTouch(128) == 1);
    ASSERT_TRUE(InputManager::getTargetGridCharFromTouch(80 + 5 * 48) == 5);
    ASSERT_TRUE(InputManager::getTargetGridCharFromTouch(30) == 0);   // Underflow clamp
    ASSERT_TRUE(InputManager::getTargetGridCharFromTouch(450) == 5);  // Overflow clamp

    // Calibration Pill Hit Area (180..300, 205..280)
    ASSERT_TRUE(InputManager::isCalPillTouched(180, 205));
    ASSERT_TRUE(InputManager::isCalPillTouched(300, 280));
    ASSERT_TRUE(InputManager::isCalPillTouched(240, 245));
    ASSERT_TRUE(!InputManager::isCalPillTouched(179, 245));
    ASSERT_TRUE(!InputManager::isCalPillTouched(301, 245));
    ASSERT_TRUE(!InputManager::isCalPillTouched(240, 204));
    ASSERT_TRUE(!InputManager::isCalPillTouched(240, 281));

    // Footer Hit Area (100..380, >= 435)
    ASSERT_TRUE(InputManager::isFooterTouched(100, 435));
    ASSERT_TRUE(InputManager::isFooterTouched(380, 479));
    ASSERT_TRUE(InputManager::isFooterTouched(240, 450));
    ASSERT_TRUE(!InputManager::isFooterTouched(99, 450));
    ASSERT_TRUE(!InputManager::isFooterTouched(381, 450));
    ASSERT_TRUE(!InputManager::isFooterTouched(240, 434));

    // Modal Buttons Hit Areas
    ASSERT_TRUE(InputManager::getModalButtonFromTouch(100, 250) == ModalButtonId::Snap);
    ASSERT_TRUE(InputManager::getModalButtonFromTouch(300, 250) == ModalButtonId::Reset);
    ASSERT_TRUE(InputManager::getModalButtonFromTouch(200, 300) == ModalButtonId::Save);
    ASSERT_TRUE(InputManager::getModalButtonFromTouch(200, 360) == ModalButtonId::Cancel);
    ASSERT_TRUE(InputManager::getModalButtonFromTouch(10, 10) == ModalButtonId::None);

    PASS();
}

void test_input_manager_gestures() {
    TEST("InputManager gesture state machine, encoder events, and long-press hold");

    InputManager im;

    // 1. Rotary Encoder Events
    im.injectEncoderStep(+1);
    UserEvent evt;
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::RotateClockwise);

    im.injectEncoderStep(-1);
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::RotateCounterClockwise);

    im.injectEncoderButton(true);
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::EncoderButtonPressed);

    // 2. Normal Mode Short Taps
    // Tap on Cal Pill
    im.injectTouch(true, 240, 245, 1000);
    im.injectTouch(false, 0, 0, 1150);
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::TouchCalibrationPill);

    // Tap on Local Grid
    im.injectTouch(true, 200, 35, 1300);
    im.injectTouch(false, 0, 0, 1420);
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::TouchLocalGrid);

    // Tap on Target Grid col 3
    im.injectTouch(true, 80 + 3 * 48 + 10, 120, 1600);
    im.injectTouch(false, 0, 0, 1750);
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::TouchGridCharacter);
    ASSERT_TRUE(evt.gridIndex == 3);

    // Tap on Footer
    im.injectTouch(true, 240, 450, 1900);
    im.injectTouch(false, 0, 0, 2020);
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::TouchVersionFooter);

    // 3. Calibration Mode Interactions
    im.setUiMode(UiMode::Calibrating);

    // Tap on Snap
    im.injectTouch(true, 100, 250, 2200);
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::ModalButtonDown);
    ASSERT_TRUE(evt.buttonId == ModalButtonId::Snap);
    im.injectTouch(false, 0, 0, 2300);
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::SnapOffsetTriggered);

    // Tap on Reset
    im.injectTouch(true, 300, 250, 2500);
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::ModalButtonDown);
    ASSERT_TRUE(evt.buttonId == ModalButtonId::Reset);
    im.injectTouch(false, 0, 0, 2600);
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::ResetOffsetTriggered);

    // Tap on Cancel
    im.injectTouch(true, 200, 360, 2800);
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::ModalButtonDown);
    ASSERT_TRUE(evt.buttonId == ModalButtonId::Cancel);
    im.injectTouch(false, 0, 0, 2900);
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::CancelModalTriggered);

    // 4. Long Press Hold on Save Button
    im.injectTouch(true, 200, 300, 4000);
    im.injectTouch(true, 200, 300, 4750); // 750ms -> 50%
    ASSERT_TRUE(im.pollEvent(evt));
    ASSERT_TRUE(evt.type == UserEventType::HoldSaveButtonProgress);
    ASSERT_NEAR(evt.progress, 0.5f, 0.05f);

    im.injectTouch(true, 200, 300, 5500); // 1500ms -> Commit!
    bool committed = false;
    while (im.pollEvent(evt)) {
        if (evt.type == UserEventType::SaveButtonCommitted) committed = true;
    }
    ASSERT_TRUE(committed);

    // 5. Finger Drift Cancellation (>35px)
    im.injectTouch(false, 0, 0, 5600);
    im.injectTouch(true, 200, 300, 6000);
    im.injectTouch(true, 200, 345, 6300); // 45px drift
    bool canceled = false;
    while (im.pollEvent(evt)) {
        if (evt.type == UserEventType::HoldSaveButtonProgress && evt.progress == 0.0f) canceled = true;
    }
    ASSERT_TRUE(canceled);

    PASS();
}

void test_ui_formatters_and_modal_geometry() {
    TEST("CalModal and DisplayUi string formatters and layout presentation");

    char buf[64];

    // CalModal Formatters
    CalModal::formatTargetBearing(245.8, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Target Bearing : 245.8");

    CalModal::formatRawHeading(12.3, true, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Raw GNSS Hdg   :  12.3");

    CalModal::formatRawHeading(0.0, false, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Raw GNSS Hdg   : ---.-");

    CalModal::formatCurrentOffset(4.2f, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Current Offset :  +4.2");

    CalModal::formatCurrentOffset(-10.5f, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Current Offset : -10.5");

    CalModal::formatProposedOffset(0.0f, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Proposed Offset:  +0.0");

    // DisplayUi Formatters
    DisplayUi::formatTimeString(9, 3, true, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "09:03Z");

    DisplayUi::formatTimeString(0, 0, false, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "--:--Z");

    DisplayUi::formatReverseBearingAndDistance(65.4, 15400.0, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, " 65.4   15 k  ");

    DisplayUi::formatArrlDistance(1.0, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "ARRL    1.0 k  ");

    DisplayUi::formatBearingString(180.0, true, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "180.0");

    DisplayUi::formatBearingString(0.0, false, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "---.-");

    DisplayUi::formatCalibrationPillText(0.0f, false, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "OFF");

    DisplayUi::formatCalibrationPillText(2.5f, true, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "+2.5");

    PASS();
}

void test_self_test_failure_formatting() {
    TEST("DisplayUi self-test failure message formatting and buffer safety");

    char buf[32];

    // Zero failures -> Pass message
    DisplayUi::formatSelfTestFailure(nullptr, 0, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "SELF-TEST PASSED");

    // Single failure -> "FAILED: TEST #3"
    int singleFail[] = {3};
    DisplayUi::formatSelfTestFailure(singleFail, 1, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "FAILED: TEST #3");

    // Two failures -> "FAILED: #1, #2"
    int twoFails[] = {1, 2};
    DisplayUi::formatSelfTestFailure(twoFails, 2, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "FAILED: #1, #2");

    // Three failures -> "FAILED: #1, #2, #7"
    int threeFails[] = {1, 2, 7};
    DisplayUi::formatSelfTestFailure(threeFails, 3, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "FAILED: #1, #2, #7");

    // Four failures -> "FAILED: #1, #2, #3, #4"
    int fourFails[] = {1, 2, 3, 4};
    DisplayUi::formatSelfTestFailure(fourFails, 4, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "FAILED: #1, #2, #3, #4");
    ASSERT_TRUE(std::strlen(buf) < sizeof(buf));

    // Buffer bounds safety with small buffer (16 bytes)
    char smallBuf[16];
    DisplayUi::formatSelfTestFailure(fourFails, 4, smallBuf, sizeof(smallBuf));
    ASSERT_TRUE(std::strlen(smallBuf) < sizeof(smallBuf));

    PASS();
}

void test_grid_editor() {
    TEST("GridEditor character rolling, cursor, and inactivity timeout");
    GridEditor ge;
    ASSERT_STR_EQ(ge.getGrid(), "ZA00AA");
    ASSERT_TRUE(ge.isEditing());
    ASSERT_TRUE(ge.getCursorColumn() == 0);

    // Roll character up ('Z' -> 'A')
    ge.rollChar(+1, 1000);
    ASSERT_STR_EQ(ge.getGrid(), "AA00AA");

    // Roll character down ('A' -> 'Z')
    ge.rollChar(-1, 1100);
    ASSERT_STR_EQ(ge.getGrid(), "ZA00AA");

    // Select character column 2 ('0')
    ge.selectCharacter(2, 1200);
    ASSERT_TRUE(ge.getCursorColumn() == 2);
    ge.rollChar(+1, 1300); // '0' -> '1'
    ASSERT_STR_EQ(ge.getGrid(), "ZA10AA");

    // Clamping cursor column
    ge.setCursorColumn(10);
    ASSERT_TRUE(ge.getCursorColumn() == 5);
    ge.setCursorColumn(-5);
    ASSERT_TRUE(ge.getCursorColumn() == 0);

    // Inactivity timeout: 5000 ms
    ASSERT_TRUE(!ge.checkTimeout(1300 + 4999));
    ASSERT_TRUE(ge.isEditing());
    ASSERT_TRUE(ge.checkTimeout(1300 + 5001));
    ASSERT_TRUE(!ge.isEditing());

    PASS();
}

void test_app_controller() {
    TEST("AppController state coordination, geodesy sync, and event handling");
    Board board;
    DisplayUi displayUi;
    InputManager inputManager;
    GpsManager gpsManager;
    Calibration calibration;
    GpsSimulator gpsSimulator;
    SerialCli serialCli(gpsManager, calibration, gpsSimulator);

    AppController app(board, displayUi, inputManager, gpsManager, calibration, gpsSimulator, serialCli);
    app.begin();

    // Initial state
    ASSERT_STR_EQ(app.getMyGrid(), "JJ00AA00");
    ASSERT_STR_EQ(app.getTargetGrid(), "ZA00AA");
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);

    // Heading state setter & getter verification
    app.setHeadingState(true, BEARING_FIXED, 12345UL);
    ASSERT_TRUE(app.hasHeading());
    ASSERT_TRUE(app.getBearingQuality() == BEARING_FIXED);
    ASSERT_TRUE(app.getLastHeadingUpdate() == 12345UL);

    // GPS Location update through GPS Manager
    gpsManager.setLocation(38.35412, -119.45821, 1000);
    ASSERT_TRUE(app.getCurrentPosition().latitude == 38.35412);
    ASSERT_STR_EQ(app.getMyGrid(), "DM08GI54");
    ASSERT_TRUE(app.getDistance() > 10000000.0); // JJ/ZA distance is > 10,000 km

    // Event: Turn knob clockwise in edit mode (col 0: 'Z' -> 'A')
    UserEvent evRot;
    evRot.type = UserEventType::RotateClockwise;
    app.handleUserEvent(evRot, 2000);
    ASSERT_STR_EQ(app.getTargetGrid(), "AA00AA");

    // Event: Tap Calibration Pill -> Transitions to Calibrating mode
    UserEvent evPill;
    evPill.type = UserEventType::TouchCalibrationPill;
    app.handleUserEvent(evPill, 2100);
    ASSERT_TRUE(app.getUiMode() == UiMode::Calibrating);

    // Bezel depress while CalModal is open: must be ignored and must NOT arm edit mode
    UserEvent evBezelPress;
    evBezelPress.type = UserEventType::EncoderButtonPressed;
    app.handleUserEvent(evBezelPress, 2150);
    ASSERT_TRUE(!app.getGridEditor().isEditing());
    ASSERT_TRUE(app.getUiMode() == UiMode::Calibrating);

    // Event: Turn knob clockwise in calibrating mode -> Nudges proposed offset +0.1 deg
    float initProposed = calibration.getProposedOffset();
    app.handleUserEvent(evRot, 2200);
    ASSERT_NEAR(calibration.getProposedOffset(), initProposed + 0.1f, 1e-4);

    // Event: Commit Save Button -> Persists offset and returns to Normal mode
    UserEvent evSave;
    evSave.type = UserEventType::SaveButtonCommitted;
    app.handleUserEvent(evSave, 2300);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_NEAR(calibration.getOffset(), initProposed + 0.1f, 1e-4);

    // Event: Tap Local Grid -> Copies local station grid, disarms edit mode, and sets Rover Mode active
    UserEvent evLoc;
    evLoc.type = UserEventType::TouchLocalGrid;
    app.handleUserEvent(evLoc, 2400);
    ASSERT_STR_EQ(app.getTargetGrid(), "DM08GI");
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_TRUE(!app.getGridEditor().isEditing());
    // Distance to origin is exact 0.0 m physically (not quantized to grid center!)
    ASSERT_NEAR(app.getDistance(), 0.0, 1e-3);

    // Bezel rotation during rover transit: does NOT roll characters and does NOT disarm rover mode
    UserEvent evBump;
    evBump.type = UserEventType::RotateClockwise;
    app.handleUserEvent(evBump, 2450);
    ASSERT_STR_EQ(app.getTargetGrid(), "DM08GI");
    ASSERT_TRUE(app.isRoverMode());

    // Rover transit movement: 10.0 km physical displacement
    GeoPoint originPos = app.getCurrentPosition();
    GeoPoint displaced10km = GpsSimulator::calculateRoverDisplacement(originPos, 10.0, 45.0);
    gpsManager.setLocation(displaced10km, 2500);
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_NEAR(app.getDistance() / 1000.0, 10.0, 0.05);

    // Rover transit movement: 18.0 km physical displacement (alert clears >= 16 km)
    GeoPoint displaced18km = GpsSimulator::calculateRoverDisplacement(originPos, 18.0, 45.0);
    gpsManager.setLocation(displaced18km, 2600);
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_NEAR(app.getDistance() / 1000.0, 18.0, 0.05);

    // 2-Step exit: Touch Target Grid character selects char and arms editing, but Rover Mode remains active
    UserEvent evChar;
    evChar.type = UserEventType::TouchGridCharacter;
    evChar.gridIndex = 2;
    app.handleUserEvent(evChar, 2700);
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_TRUE(app.getGridEditor().isEditing());

    // Step 2: First bezel rotation while editing commits stop and disarms Rover Mode
    UserEvent evRoll;
    evRoll.type = UserEventType::RotateClockwise;
    app.handleUserEvent(evRoll, 2750);
    ASSERT_TRUE(!app.isRoverMode());
    ASSERT_TRUE(app.getOperationalMode() == OperationalMode::Bearing);

    // Non-blocking modal button unpress timer across 32-bit millis() rollover
    UserEvent evSnap;
    evSnap.type = UserEventType::SnapOffsetTriggered;
    app.handleUserEvent(evSnap, 0xFFFFFFF0UL);
    app.update(0xFFFFFFF0UL + 50); // 50 ms elapsed
    app.update(50UL);              // 56 + 50 = 106 ms elapsed (< 120 ms)
    app.update(100UL);             // 56 + 100 = 156 ms elapsed (>= 120 ms -> released)

    // Decoupled geodesy calculation and navigation rendering
    double prevDist = app.getDistance();
    app.getGridEditor().setGrid("EL29ja");
    // Model state distance remains unchanged until recalculateGeodesy() is called
    ASSERT_NEAR(app.getDistance(), prevDist, 1e-4);
    app.recalculateGeodesy();
    ASSERT_TRUE(app.getDistance() > 2000000.0);
#if !ENABLE_ARRL_DIST
    double expectedDistMeters = calculateArrlContestDistance(app.getMyGrid(), "EL29ja") * 1000.0;
    ASSERT_NEAR(app.getDistance(), expectedDistMeters, 1e-4);

    // Same grid contest distance rule in stationary mode (1.0 km minimum floor)
    app.setMyGrid("CM87wa00");
    app.getGridEditor().setGrid("CM87wa");
    app.recalculateGeodesy();
    ASSERT_NEAR(app.getDistance(), 1000.0, 1e-4);
    char bufRev[24];
    DisplayUi::formatReverseBearingAndDistance(app.getReverseBearing(), app.getDistance(), bufRev, sizeof(bufRev));
    ASSERT_TRUE(std::strstr(bufRev, "   1 k  ") != nullptr);
#endif
    app.renderNavigationRows();
    app.updateNavigation();

    // Verify self-testing mode suppression of live updates
    ASSERT_TRUE(!app.isSelfTesting());
    app.setSelfTesting(true);
    ASSERT_TRUE(app.isSelfTesting());
    GeoPoint posBefore = app.getCurrentPosition();
    gpsManager.setLocation(GeoPoint(40.1234, -120.5678, true), 3000);
    ASSERT_NEAR(app.getCurrentPosition().latitude, posBefore.latitude, 1e-5);
    ASSERT_NEAR(app.getCurrentPosition().longitude, posBefore.longitude, 1e-5);
    app.setSelfTesting(false);
    ASSERT_TRUE(!app.isSelfTesting());

    PASS();
}

void test_self_test_assertions() {
    TEST("SelfTest 9-stage invariant assertions validation (including Rover capabilities)");
    int failedTests[16];
    int failedCount = SelfTest::runAssertions(failedTests, sizeof(failedTests) / sizeof(failedTests[0]));
    ASSERT_TRUE(failedCount == 0);
    PASS();
}

void test_rover_stop_model() {
    TEST("RoverStop data model and operators");
    RoverStop s1;
    ASSERT_TRUE(s1.timestamp == 0);
    ASSERT_NEAR(s1.latitude, 0.0, 1e-9);
    ASSERT_NEAR(s1.longitude, 0.0, 1e-9);
    ASSERT_STR_EQ(s1.grid, "");
    ASSERT_NEAR(s1.displacement_km, 0.0f, 1e-6);
    ASSERT_TRUE(!s1.qualified_16km);

    RoverStop s2(1730000000, 37.421998, -122.084000, "CM87wa22", 24.25f, true);
    ASSERT_TRUE(s2.timestamp == 1730000000);
    ASSERT_NEAR(s2.latitude, 37.421998, 1e-6);
    ASSERT_NEAR(s2.longitude, -122.084000, 1e-6);
    ASSERT_STR_EQ(s2.grid, "CM87wa22");
    ASSERT_NEAR(s2.displacement_km, 24.25f, 1e-4);
    ASSERT_TRUE(s2.qualified_16km);

    RoverStop s3 = s2;
    ASSERT_TRUE(s2 == s3);
    ASSERT_TRUE(!(s2 != s3));

    s3.qualified_16km = false;
    ASSERT_TRUE(s2 != s3);

    // Overlong grid string safety
    RoverStop s4(100, 10.0, 20.0, "1234567890ABCDEF", 5.0f, false);
    ASSERT_TRUE(std::strlen(s4.grid) == 8);
    ASSERT_STR_EQ(s4.grid, "12345678");

    // Null grid safety
    s4.setGrid(nullptr);
    ASSERT_STR_EQ(s4.grid, "");

    // Assert deterministic packed struct size (34 bytes: 4 + 8 + 8 + 9 + 4 + 1)
    ASSERT_TRUE(sizeof(RoverStop) == 34);

    PASS();
}

void test_rover_log_manager_stack_ops() {
    TEST("RoverLogManager stack operations, inspection, and sequential undo");
    RoverLogManager::resetHostStorage();

    RoverLogManager mgr;
    mgr.begin();

    // Initial empty state
    ASSERT_TRUE(mgr.isEmpty());
    ASSERT_TRUE(mgr.getStopCount() == 0);
    ASSERT_TRUE(mgr.getLastStop() == nullptr);
    ASSERT_TRUE(mgr.getPriorStop() == nullptr);
    ASSERT_TRUE(mgr.getStop(0) == nullptr);

    RoverStop temp;
    ASSERT_TRUE(!mgr.getLastStop(temp));
    ASSERT_TRUE(!mgr.getPriorStop(temp));
    ASSERT_TRUE(!mgr.getStop(0, temp));

    // Empty stack pop protection
    ASSERT_TRUE(!mgr.popLastStop());
    ASSERT_TRUE(mgr.getStopCount() == 0);

    // Append Stop 1 (Origin)
    RoverStop stop1(1000, 37.421998, -122.084000, "CM87wa22", 0.0f, false);
    ASSERT_TRUE(mgr.appendStop(stop1));
    ASSERT_TRUE(!mgr.isEmpty());
    ASSERT_TRUE(mgr.getStopCount() == 1);
    ASSERT_TRUE(mgr.getLastStop() != nullptr);
    ASSERT_TRUE(*mgr.getLastStop() == stop1);
    ASSERT_TRUE(mgr.getPriorStop() == nullptr); // only 1 stop
    ASSERT_TRUE(mgr.getStop(0) != nullptr && *mgr.getStop(0) == stop1);
    ASSERT_TRUE(mgr.getStop(1) == nullptr);

    // Append Stop 2 (First transit destination)
    RoverStop stop2(2000, 37.581204, -122.215401, "CM87wb44", 24.2f, true);
    ASSERT_TRUE(mgr.appendStop(stop2));
    ASSERT_TRUE(mgr.getStopCount() == 2);
    ASSERT_TRUE(mgr.getLastStop() != nullptr && *mgr.getLastStop() == stop2);
    ASSERT_TRUE(mgr.getPriorStop() != nullptr && *mgr.getPriorStop() == stop1);

    // Append Stop 3 (Second transit destination)
    RoverStop stop3(3000, 37.774929, -122.419418, "CM88ec12", 28.5f, true);
    ASSERT_TRUE(mgr.appendStop(stop3));
    ASSERT_TRUE(mgr.getStopCount() == 3);
    ASSERT_TRUE(mgr.getLastStop() != nullptr && *mgr.getLastStop() == stop3);
    ASSERT_TRUE(mgr.getPriorStop() != nullptr && *mgr.getPriorStop() == stop2);

    ASSERT_TRUE(mgr.getStop(0, temp) && temp == stop1);
    ASSERT_TRUE(mgr.getStop(1, temp) && temp == stop2);
    ASSERT_TRUE(mgr.getStop(2, temp) && temp == stop3);
    ASSERT_TRUE(!mgr.getStop(3, temp));

    // Range-based for loop traversal via getStops()
    size_t iterCount = 0;
    uint32_t expectedTs[3] = {1000, 2000, 3000};
    for (const auto &stop : mgr.getStops()) {
        ASSERT_TRUE(stop.timestamp == expectedTs[iterCount]);
        iterCount++;
    }
    ASSERT_TRUE(iterCount == 3);

    // Sequential Undo / Pop
    // Pop Stop 3 -> fallback to Stop 2
    ASSERT_TRUE(mgr.popLastStop());
    ASSERT_TRUE(mgr.getStopCount() == 2);
    ASSERT_TRUE(mgr.getLastStop() != nullptr && *mgr.getLastStop() == stop2);
    ASSERT_TRUE(mgr.getPriorStop() != nullptr && *mgr.getPriorStop() == stop1);

    // Pop Stop 2 -> fallback to Stop 1
    ASSERT_TRUE(mgr.popLastStop());
    ASSERT_TRUE(mgr.getStopCount() == 1);
    ASSERT_TRUE(mgr.getLastStop() != nullptr && *mgr.getLastStop() == stop1);
    ASSERT_TRUE(mgr.getPriorStop() == nullptr);

    // Pop Stop 1 -> stack empty
    ASSERT_TRUE(mgr.popLastStop());
    ASSERT_TRUE(mgr.isEmpty());
    ASSERT_TRUE(mgr.getStopCount() == 0);
    ASSERT_TRUE(mgr.getLastStop() == nullptr);
    ASSERT_TRUE(mgr.getPriorStop() == nullptr);

    // Pop again on empty stack returns false safely
    ASSERT_TRUE(!mgr.popLastStop());
    ASSERT_TRUE(mgr.isEmpty());

    PASS();
}

void test_rover_log_manager_duplicate_grid_search() {
    TEST("RoverLogManager duplicate grid subsquare search and casing");
    RoverLogManager::resetHostStorage();

    RoverLogManager mgr;
    mgr.begin();

    // Empty log search
    ASSERT_TRUE(!mgr.hasVisitedGrid("CM87wa"));
    ASSERT_TRUE(!mgr.hasVisitedGrid("CM87wa22"));
    ASSERT_TRUE(!mgr.hasVisitedGrid(nullptr));
    ASSERT_TRUE(!mgr.hasVisitedGrid(""));
    ASSERT_TRUE(!mgr.hasVisitedGrid("CM87")); // < 6 chars

    // Add stops
    RoverStop stop1(1000, 37.42, -122.08, "CM87wa22", 0.0f, false);
    RoverStop stop2(2000, 37.58, -122.21, "CM87wb44", 24.2f, true);
    RoverStop stop3(3000, 37.77, -122.41, "CM88ec12", 28.5f, true);
    mgr.appendStop(stop1);
    mgr.appendStop(stop2);
    mgr.appendStop(stop3);

    // Subsquares in log (6-character check)
    ASSERT_TRUE(mgr.hasVisitedGrid("CM87wa"));
    ASSERT_TRUE(mgr.hasVisitedGrid("CM87wb"));
    ASSERT_TRUE(mgr.hasVisitedGrid("CM88ec"));

    // Case-insensitivity assertions
    ASSERT_TRUE(mgr.hasVisitedGrid("cm87wa"));
    ASSERT_TRUE(mgr.hasVisitedGrid("Cm87Wb"));
    ASSERT_TRUE(mgr.hasVisitedGrid("cm88EC"));

    // 8-character inputs matching 6-character subsquare
    ASSERT_TRUE(mgr.hasVisitedGrid("CM87wa99"));
    ASSERT_TRUE(mgr.hasVisitedGrid("cm87wb00"));

    // Grids not visited
    ASSERT_TRUE(!mgr.hasVisitedGrid("CM87wc"));
    ASSERT_TRUE(!mgr.hasVisitedGrid("CM87aa"));
    ASSERT_TRUE(!mgr.hasVisitedGrid("FN31aa"));
    ASSERT_TRUE(!mgr.hasVisitedGrid("DM04ms"));

    // Discarding a stop removes its grid from visited history
    ASSERT_TRUE(mgr.popLastStop()); // removes CM88ec
    ASSERT_TRUE(!mgr.hasVisitedGrid("CM88ec"));
    ASSERT_TRUE(mgr.hasVisitedGrid("CM87wb")); // still visited
    ASSERT_TRUE(mgr.hasVisitedGrid("CM87wa")); // still visited

    // Clear history removes all visited grids
    mgr.clearHistory();
    ASSERT_TRUE(mgr.isEmpty());
    ASSERT_TRUE(!mgr.hasVisitedGrid("CM87wa"));
    ASSERT_TRUE(!mgr.hasVisitedGrid("CM87wb"));

    PASS();
}

void test_rover_log_manager_capacity_and_nvs() {
    TEST("RoverLogManager capacity clamping, FIFO rollover, and NVS persistence");
    RoverLogManager::resetHostStorage();

    // 1. Factory defaults and bounds clamping
    RoverLogManager mgr1;
    mgr1.begin();
    ASSERT_TRUE(mgr1.getMaxStops() == DEFAULT_MAX_ROVER_STOPS); // default 100

    mgr1.setMaxStops(5); // below MIN_ROVER_STOPS (10)
    ASSERT_TRUE(mgr1.getMaxStops() == MIN_ROVER_STOPS);

    mgr1.setMaxStops(999); // above ABS_MAX_ROVER_STOPS (500)
    ASSERT_TRUE(mgr1.getMaxStops() == ABS_MAX_ROVER_STOPS);

    mgr1.setMaxStops(10, true);
    ASSERT_TRUE(mgr1.getMaxStops() == 10);

    // 2. FIFO Rollover at capacity
    // Fill to capacity of 10 stops
    for (uint32_t i = 1; i <= 10; ++i) {
        char g[9];
        snprintf(g, sizeof(g), "CM87w%c11", (char)('a' + (i - 1)));
        RoverStop s(1000 + i, 37.0 + i * 0.1, -122.0, g, (float)(i * 5.0), true);
        ASSERT_TRUE(mgr1.appendStop(s));
    }
    ASSERT_TRUE(mgr1.getStopCount() == 10);
    ASSERT_TRUE(mgr1.getStop(0)->timestamp == 1001);
    ASSERT_TRUE(mgr1.getLastStop()->timestamp == 1010);

    // Append 11th stop -> stop 1 rolls over, stop 2 becomes index 0
    RoverStop s11(1011, 38.1, -122.0, "CM88aa11", 55.0f, true);
    ASSERT_TRUE(mgr1.appendStop(s11));
    ASSERT_TRUE(mgr1.getStopCount() == 10);
    ASSERT_TRUE(mgr1.getStop(0)->timestamp == 1002);
    ASSERT_TRUE(mgr1.getLastStop()->timestamp == 1011);
    ASSERT_TRUE(mgr1.getPriorStop()->timestamp == 1010);

    // Append 12th stop -> stop 2 rolls over, stop 3 becomes index 0
    RoverStop s12(1012, 38.2, -122.0, "CM88ab11", 60.0f, true);
    ASSERT_TRUE(mgr1.appendStop(s12));
    ASSERT_TRUE(mgr1.getStopCount() == 10);
    ASSERT_TRUE(mgr1.getStop(0)->timestamp == 1003);
    ASSERT_TRUE(mgr1.getLastStop()->timestamp == 1012);

    // 3. NVS Persistence across instances
    // A fresh RoverLogManager instance loading from NVS must recover state exactly
    RoverLogManager mgr2;
    mgr2.begin();
    ASSERT_TRUE(mgr2.getMaxStops() == 10);
    ASSERT_TRUE(mgr2.getStopCount() == 10);
    ASSERT_TRUE(mgr2.getStop(0)->timestamp == 1003);
    ASSERT_TRUE(mgr2.getLastStop()->timestamp == 1012);
    ASSERT_TRUE(mgr2.getPriorStop()->timestamp == 1011);
    ASSERT_TRUE(mgr2.hasVisitedGrid("CM88ab"));
    ASSERT_TRUE(!mgr2.hasVisitedGrid("CM87wa")); // rolled over!

    // 4. Truncation on capacity reduction
    mgr2.setMaxStops(15, true); // expand capacity to 15 without data loss
    ASSERT_TRUE(mgr2.getMaxStops() == 15);
    ASSERT_TRUE(mgr2.getStopCount() == 10);

    // Append 5 more stops up to 15
    for (uint32_t i = 13; i <= 17; ++i) {
        char g[9];
        snprintf(g, sizeof(g), "CM88a%c11", (char)('a' + (i - 13)));
        RoverStop s(1000 + i, 38.0 + (i - 12) * 0.1, -122.0, g, (float)(i * 5.0), true);
        ASSERT_TRUE(mgr2.appendStop(s));
    }
    ASSERT_TRUE(mgr2.getStopCount() == 15);
    ASSERT_TRUE(mgr2.getStop(0)->timestamp == 1003);
    ASSERT_TRUE(mgr2.getLastStop()->timestamp == 1017);

    // Now reduce capacity from 15 down to 10 (valid clamped range 10-500) -> 5 oldest dropped
    mgr2.setMaxStops(10, true);
    ASSERT_TRUE(mgr2.getMaxStops() == 10);
    ASSERT_TRUE(mgr2.getStopCount() == 10);
    ASSERT_TRUE(mgr2.getStop(0)->timestamp == 1008);
    ASSERT_TRUE(mgr2.getLastStop()->timestamp == 1017);

    // Another instance loads truncated state
    RoverLogManager mgr3;
    mgr3.begin();
    ASSERT_TRUE(mgr3.getMaxStops() == 10);
    ASSERT_TRUE(mgr3.getStopCount() == 10);
    ASSERT_TRUE(mgr3.getStop(0)->timestamp == 1008);
    ASSERT_TRUE(mgr3.getLastStop()->timestamp == 1017);

    // 5. Clear history resets stops but preserves max_stops capacity
    mgr3.clearHistory();
    ASSERT_TRUE(mgr3.isEmpty());
    ASSERT_TRUE(mgr3.getStopCount() == 0);
    ASSERT_TRUE(mgr3.getMaxStops() == 10);

    RoverLogManager mgr4;
    mgr4.begin();
    ASSERT_TRUE(mgr4.isEmpty());
    ASSERT_TRUE(mgr4.getStopCount() == 0);
    ASSERT_TRUE(mgr4.getMaxStops() == 10);

    PASS();
}

void test_rover_card_evaluator() {
    TEST("RoverCard 4-state qualification evaluator and backtrack reversibility");

    // State A: In-Transit Under 16 km (Displacement < 16.0 km, GPS fresh)
    ASSERT_TRUE(evaluateRoverState(0.0, false, true) == RoverState::InTransitUnder16k);
    ASSERT_TRUE(evaluateRoverState(5.5, false, true) == RoverState::InTransitUnder16k);
    ASSERT_TRUE(evaluateRoverState(15.9, false, true) == RoverState::InTransitUnder16k);
    ASSERT_TRUE(evaluateRoverState(15.99, true, true) == RoverState::InTransitUnder16k); // revisit under 16km is still State A

    // State B: Qualified New Location (Displacement >= 16.0 km, unvisited, GPS fresh)
    ASSERT_TRUE(evaluateRoverState(16.0, false, true) == RoverState::QualifiedNewGrid);
    ASSERT_TRUE(evaluateRoverState(18.2, false, true) == RoverState::QualifiedNewGrid);
    ASSERT_TRUE(evaluateRoverState(45.0, false, true) == RoverState::QualifiedNewGrid);

    // State C: Qualified Revisited Grid (Displacement >= 16.0 km, visited earlier, GPS fresh)
    ASSERT_TRUE(evaluateRoverState(16.0, true, true) == RoverState::QualifiedRevisitedGrid);
    ASSERT_TRUE(evaluateRoverState(22.4, true, true) == RoverState::QualifiedRevisitedGrid);
    ASSERT_TRUE(evaluateRoverState(60.0, true, true) == RoverState::QualifiedRevisitedGrid);

    // State D: GPS Signal Lost / Stale (GPS not fresh, holds last valid value)
    ASSERT_TRUE(evaluateRoverState(5.0, false, false) == RoverState::GpsLostStale);
    ASSERT_TRUE(evaluateRoverState(18.2, false, false) == RoverState::GpsLostStale);
    ASSERT_TRUE(evaluateRoverState(22.4, true, false) == RoverState::GpsLostStale);

    // Dynamic Backtrack: Instantaneous, hysteresis-free reversibility
    // Forward drive
    ASSERT_TRUE(evaluateRoverState(15.9, false, true) == RoverState::InTransitUnder16k);
    ASSERT_TRUE(evaluateRoverState(16.0, false, true) == RoverState::QualifiedNewGrid);
    ASSERT_TRUE(evaluateRoverState(16.2, false, true) == RoverState::QualifiedNewGrid);

    // Canyon switchback retreat: instantaneous drop from Green (State B) to Red (State A)
    ASSERT_TRUE(evaluateRoverState(15.8, false, true) == RoverState::InTransitUnder16k);
    ASSERT_TRUE(evaluateRoverState(14.2, false, true) == RoverState::InTransitUnder16k);

    PASS();
}

void test_rover_card_formatting_and_colors() {
    TEST("RoverCard exact 16-char formatting, buffer safety, and theme colors");

    // Colors
    ASSERT_TRUE(getRoverStateTextColor(RoverState::InTransitUnder16k) == 0xF800);
    ASSERT_TRUE(getRoverStateTextColor(RoverState::QualifiedNewGrid) == 0x03E0);
    ASSERT_TRUE(getRoverStateTextColor(RoverState::QualifiedRevisitedGrid) == 0x011C);
    ASSERT_TRUE(getRoverStateTextColor(RoverState::GpsLostStale) == 0xDC00);

    // Distance Field Colors: calculated directly from displacement and revisit status
    ASSERT_TRUE(calculateRoverDistanceColor(0.0, false) == COLOR_ROVER_TRANSIT_RED);
    ASSERT_TRUE(calculateRoverDistanceColor(6.4, false) == COLOR_ROVER_TRANSIT_RED);
    ASSERT_TRUE(calculateRoverDistanceColor(15.9, false) == COLOR_ROVER_TRANSIT_RED);
    ASSERT_TRUE(calculateRoverDistanceColor(15.99, true) == COLOR_ROVER_TRANSIT_RED); // Revisit under 16km is still Transit Red
    ASSERT_TRUE(calculateRoverDistanceColor(16.0, false) == COLOR_ROVER_QUALIFIED_GREEN);
    ASSERT_TRUE(calculateRoverDistanceColor(18.2, false) == COLOR_ROVER_QUALIFIED_GREEN);
    ASSERT_TRUE(calculateRoverDistanceColor(16.0, true) == COLOR_ROVER_REVISIT_BLUE);
    ASSERT_TRUE(calculateRoverDistanceColor(22.4, true) == COLOR_ROVER_REVISIT_BLUE);

    // Status Words (9 characters)
    ASSERT_STR_EQ(getRoverStateStatusWord(RoverState::InTransitUnder16k), "TRANSIT  ");
    ASSERT_STR_EQ(getRoverStateStatusWord(RoverState::QualifiedNewGrid), "QUALIFIED");
    ASSERT_STR_EQ(getRoverStateStatusWord(RoverState::QualifiedRevisitedGrid), "REVISIT  ");
    ASSERT_STR_EQ(getRoverStateStatusWord(RoverState::GpsLostStale), "NO GPS   ");

    char buf[32];

    // State A: "TRANSIT    6.4 k"
    ASSERT_TRUE(formatRoverCard(RoverState::InTransitUnder16k, 6.4, buf, sizeof(buf)));
    ASSERT_TRUE(std::strlen(buf) == 16);
    ASSERT_STR_EQ(buf, "TRANSIT    6.4 k");

    // State B: "QUALIFIED 18.2 k"
    ASSERT_TRUE(formatRoverCard(RoverState::QualifiedNewGrid, 18.2, buf, sizeof(buf)));
    ASSERT_TRUE(std::strlen(buf) == 16);
    ASSERT_STR_EQ(buf, "QUALIFIED 18.2 k");

    // State C: "REVISIT   22.4 k"
    ASSERT_TRUE(formatRoverCard(RoverState::QualifiedRevisitedGrid, 22.4, buf, sizeof(buf)));
    ASSERT_TRUE(std::strlen(buf) == 16);
    ASSERT_STR_EQ(buf, "REVISIT   22.4 k");

    // State D: "NO GPS    11.2 k"
    ASSERT_TRUE(formatRoverCard(RoverState::GpsLostStale, 11.2, buf, sizeof(buf)));
    ASSERT_TRUE(std::strlen(buf) == 16);
    ASSERT_STR_EQ(buf, "NO GPS    11.2 k");

    // Boundary cases: 0.0 km
    ASSERT_TRUE(formatRoverCard(RoverState::InTransitUnder16k, 0.0, buf, sizeof(buf)));
    ASSERT_TRUE(std::strlen(buf) == 16);
    ASSERT_STR_EQ(buf, "TRANSIT    0.0 k");

    // Negative clamping to 0.0 km
    ASSERT_TRUE(formatRoverCard(RoverState::InTransitUnder16k, -5.0, buf, sizeof(buf)));
    ASSERT_TRUE(std::strlen(buf) == 16);
    ASSERT_STR_EQ(buf, "TRANSIT    0.0 k");

    // Max 3-digit distance (999.9 km)
    ASSERT_TRUE(formatRoverCard(RoverState::QualifiedNewGrid, 999.9, buf, sizeof(buf)));
    ASSERT_TRUE(std::strlen(buf) == 16);
    ASSERT_STR_EQ(buf, "QUALIFIED999.9 k");

    // Overflow clamping to 999.9 km
    ASSERT_TRUE(formatRoverCard(RoverState::QualifiedNewGrid, 1250.0, buf, sizeof(buf)));
    ASSERT_TRUE(std::strlen(buf) == 16);
    ASSERT_STR_EQ(buf, "QUALIFIED999.9 k");

    // Boundary floor-truncation assertions:
    // 15.96 km must truncate to 15.9 k (never round up to 16.0 k while still under 16 km)
    ASSERT_TRUE(formatRoverCard(RoverState::InTransitUnder16k, 15.96, buf, sizeof(buf)));
    ASSERT_TRUE(std::strlen(buf) == 16);
    ASSERT_STR_EQ(buf, "TRANSIT   15.9 k");

    ASSERT_TRUE(formatRoverCard(RoverState::InTransitUnder16k, 15.999, buf, sizeof(buf)));
    ASSERT_TRUE(std::strlen(buf) == 16);
    ASSERT_STR_EQ(buf, "TRANSIT   15.9 k");

    // Exactly 16.0 km renders 16.0 k
    ASSERT_TRUE(formatRoverCard(RoverState::QualifiedNewGrid, 16.0, buf, sizeof(buf)));
    ASSERT_TRUE(std::strlen(buf) == 16);
    ASSERT_STR_EQ(buf, "QUALIFIED 16.0 k");

    // Buffer safety checks
    char smallBuf[16]; // Too small (needs 17 for 16 chars + null terminator)
    ASSERT_TRUE(!formatRoverCard(RoverState::InTransitUnder16k, 6.4, smallBuf, sizeof(smallBuf)));
    ASSERT_TRUE(!formatRoverCard(RoverState::InTransitUnder16k, 6.4, nullptr, 32));

    PASS();
}

void test_rover_history_modal_formatters() {
    TEST("RoverHistoryModal string formatters and buffer safety");

    char buf[48];

    // Null / empty stop
    RoverHistoryModal::formatLastStop(0, nullptr, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Last Stop: None");

    RoverHistoryModal::formatDisplacementStatus(nullptr, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Displacement: 0.0 km (NONE)");

    RoverHistoryModal::formatTotalStops(0, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Total Logged Stops: 0");

    // Origin stop (Stop 1, 0.0 km, not qualified)
    // 14:15 UTC = 14 * 3600 + 15 * 60 = 50400 + 900 = 51300 s
    RoverStop stop1(51300, 37.421998, -122.084000, "CM87wa22", 0.0f, false);
    RoverHistoryModal::formatLastStop(1, &stop1, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Last: #1 - CM87wa22 (14:15Z)");

    RoverHistoryModal::formatDisplacementStatus(&stop1, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Disp:   0.0 km (ORIGIN)");

    // Qualified move (Stop 2, 24.2 km)
    // 16:32 UTC = 16 * 3600 + 32 * 60 = 57600 + 1920 = 59520 s
    RoverStop stop2(59520, 37.581204, -122.215401, "CM87wb44", 24.2f, true);
    RoverHistoryModal::formatLastStop(2, &stop2, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Last: #2 - CM87wb44 (16:32Z)");

    RoverHistoryModal::formatDisplacementStatus(&stop2, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Disp:  24.2 km (QUALIFIED)");

    RoverHistoryModal::formatTotalStops(4, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Total Logged Stops: 4");

    // Under 16k uncompleted / partial stop
    RoverStop stopUnder(60000, 37.5, -122.1, "CM87wb11", 12.5f, false);
    RoverHistoryModal::formatDisplacementStatus(&stopUnder, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Disp:  12.5 km (UNDER 16k)");

    // Null buffer safety
    RoverHistoryModal::formatLastStop(1, &stop1, nullptr, 0);
    RoverHistoryModal::formatDisplacementStatus(&stop1, nullptr, 0);
    RoverHistoryModal::formatTotalStops(1, nullptr, 0);

    PASS();
}

void test_rover_input_gestures_and_hit_testing() {
    TEST("InputManager Rover touch hit-testing, Row 1 long-press, and history modal events");

    InputManager im;
    im.begin();

    // Hit-testing in Rover History Modal
    ASSERT_TRUE(InputManager::getRoverModalButtonFromTouch(ROVER_BTN_DISCARD_X + 10, ROVER_BTN_DISCARD_Y + 10) == ModalButtonId::Discard);
    ASSERT_TRUE(InputManager::getRoverModalButtonFromTouch(ROVER_BTN_CANCEL_X + 10, ROVER_BTN_CANCEL_Y + 10) == ModalButtonId::Cancel);
    ASSERT_TRUE(InputManager::getRoverModalButtonFromTouch(10, 10) == ModalButtonId::None);

    // Row 1 Short Tap (< 1500 ms) in Normal mode -> TouchLocalGrid
    im.injectTouch(true, 200, 35, 1000); // Touch down on Row 1
    im.injectTouch(false, 0, 0, 1300);   // Release after 300 ms (< 1500 ms)
    UserEvent ev;
    ASSERT_TRUE(im.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::TouchLocalGrid);
    ASSERT_TRUE(!im.pollEvent(ev));

    // Row 1 Long Press (>= 1500 ms) in Normal mode -> LongPressLocalGridTriggered
    im.injectTouch(true, 200, 35, 2000); // Touch down
    im.injectTouch(true, 200, 35, 3000); // Held for 1000 ms -> no event yet
    ASSERT_TRUE(!im.pollEvent(ev));
    im.injectTouch(true, 200, 35, 3500); // Held for 1500 ms -> triggers long-press!
    ASSERT_TRUE(im.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::LongPressLocalGridTriggered);

    // Release after long-press does NOT trigger short tap
    im.injectTouch(false, 0, 0, 3600);
    ASSERT_TRUE(!im.pollEvent(ev));

    // RoverHistory mode button touch and release
    im.setUiMode(UiMode::RoverHistory);

    // Press Discard button (short press does NOT discard, reports hold progress)
    im.injectTouch(true, ROVER_BTN_DISCARD_X + 20, ROVER_BTN_DISCARD_Y + 10, 4000);
    im.injectTouch(true, ROVER_BTN_DISCARD_X + 20, ROVER_BTN_DISCARD_Y + 10, 4600); // 600 ms / 1500 ms = 0.4f progress
    ASSERT_TRUE(im.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::HoldDiscardButtonProgress);
    ASSERT_NEAR(ev.progress, 0.4f, 0.05f);

    // Released early -> cancels hold, progress 0.0, NO discard!
    im.injectTouch(false, 0, 0, 4700);
    ASSERT_TRUE(im.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::HoldDiscardButtonProgress && ev.progress == 0.0f);
    ASSERT_TRUE(im.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::ModalButtonUp);

    // Hold Discard for full LONG_PRESS_MS (1500 ms) -> DiscardLastStopTriggered committed
    im.injectTouch(true, ROVER_BTN_DISCARD_X + 20, ROVER_BTN_DISCARD_Y + 10, 4800);
    im.injectTouch(true, ROVER_BTN_DISCARD_X + 20, ROVER_BTN_DISCARD_Y + 10, 6400); // 1600 ms >= 1500 ms
    bool gotDiscard = false;
    while (im.pollEvent(ev)) {
        if (ev.type == UserEventType::DiscardLastStopTriggered) gotDiscard = true;
    }
    ASSERT_TRUE(gotDiscard);

    // Release finger after discard
    im.injectTouch(false, 0, 0, 6450);
    while (im.pollEvent(ev)) {}

    // Press Cancel button
    im.injectTouch(true, ROVER_BTN_CANCEL_X + 20, ROVER_BTN_CANCEL_Y + 10, 6600);
    ASSERT_TRUE(im.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::ModalButtonDown && ev.buttonId == ModalButtonId::Cancel);

    // Release Cancel button -> CancelModalTriggered
    im.injectTouch(false, 0, 0, 6700);
    ASSERT_TRUE(im.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::CancelModalTriggered);

    PASS();
}

void test_rover_app_controller_transitions_and_natural_exit() {
    TEST("AppController Rover Mode transitions, 2-step natural exit, and inactivity timeout");

    RoverLogManager::resetHostStorage();

    Board board;
    DisplayUi displayUi;
    InputManager inputManager;
    GpsManager gpsManager;
    Calibration calibration;
    GpsSimulator gpsSimulator;
    SerialCli serialCli(gpsManager, calibration, gpsSimulator);

    AppController app(board, displayUi, inputManager, gpsManager, calibration, gpsSimulator, serialCli);
    app.begin();

    // 0. Arming Rover Mode without GPS location fix must be rejected!
    UserEvent evTapMyGrid;
    evTapMyGrid.type = UserEventType::TouchLocalGrid;
    app.handleUserEvent(evTapMyGrid, 500);
    ASSERT_TRUE(!app.isRoverMode());
    ASSERT_TRUE(app.getRoverLogManager().isEmpty());

    // Set starting position at Mount Diablo (CM87wa) and set remote target grid
    GeoPoint startPos(37.421998, -122.084000, true);
    app.setCurrentPosition(startPos);
    app.setTargetGrid("CM97BE");
    ASSERT_STR_EQ(app.getMyGrid(), "CM87WK91");
    ASSERT_STR_EQ(app.getTargetGrid(), "CM97BE");
    ASSERT_TRUE(app.getOperationalMode() == OperationalMode::Bearing);
    ASSERT_TRUE(!app.isRoverMode());
    ASSERT_TRUE(app.getRoverLogManager().isEmpty());

    // 1. One-Tap Origin Capture: Tap Row 1 (My Grid)
    app.handleUserEvent(evTapMyGrid, 1000);

    // Rover Mode engaged
    ASSERT_TRUE(app.getOperationalMode() == OperationalMode::Rover);
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_TRUE(!app.getGridEditor().isEditing()); // Bezel locked out

    // Origin grid is captured into target grid slot (disarmed)
    ASSERT_STR_EQ(app.getTargetGrid(), "CM87WK");

    // History stack has Stop #1 (ORIGIN, 0.0 km)
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 1);
    const RoverStop *stop1 = app.getRoverLogManager().getStop(0);
    ASSERT_TRUE(stop1 != nullptr);
    ASSERT_NEAR(stop1->displacement_km, 0.0f, 1e-4);
    ASSERT_TRUE(!stop1->qualified_16km);
    ASSERT_NEAR(app.getOriginPoint().latitude, startPos.latitude, 1e-6);
    ASSERT_NEAR(app.getOriginPoint().longitude, startPos.longitude, 1e-6);
    ASSERT_STR_EQ(app.getOriginGrid(), "CM87WK91");

    // Knob press while driving in Rover Mode: locked out to enforce 2-step natural exit
    UserEvent evKnobPress;
    evKnobPress.type = UserEventType::EncoderButtonPressed;
    app.handleUserEvent(evKnobPress, 1050);
    ASSERT_TRUE(!app.getGridEditor().isEditing());
    ASSERT_TRUE(app.isRoverMode());

    // Road vibration bezel bumps while driving: no character rolling and does NOT exit Rover Mode
    UserEvent evBump;
    evBump.type = UserEventType::RotateClockwise;
    app.handleUserEvent(evBump, 1100);
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_STR_EQ(app.getTargetGrid(), "CM87WK");

    // 2. Continuous Displacement: Drive 10.0 km (State A: InTransitUnder16k)
    GeoPoint pos10km = GpsSimulator::calculateRoverDisplacement(startPos, 10.0, 45.0);
    app.setCurrentPosition(pos10km);
    app.update(2000);
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_NEAR(app.getDistance() / 1000.0, 10.0, 0.1);
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::InTransitUnder16k);

    // 3. Drive to 24.2 km into new grid (State B: QualifiedNewGrid)
    GeoPoint pos24km = GpsSimulator::calculateRoverDisplacement(startPos, 24.2, 45.0);
    app.setCurrentPosition(pos24km);
    app.update(3000);
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_NEAR(app.getDistance() / 1000.0, 24.2, 0.1);
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::QualifiedNewGrid);

    // 4. Dynamic Backtrack: Switchback turn drops displacement to 15.2 km (< 16 km)
    // Assert instantaneous drop back to State A (no hysteresis latching)
    GeoPoint pos15km = GpsSimulator::calculateRoverDisplacement(startPos, 15.2, 45.0);
    app.setCurrentPosition(pos15km);
    app.update(4000);
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::InTransitUnder16k);

    // 4B. Accidental MyGrid Tap in Rover Mode: Block restart and trigger 3-second warning
    app.handleUserEvent(evTapMyGrid, 4500);
    ASSERT_TRUE(app.isRoverMode()); // Still in Rover Mode
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 1); // Origin stop not duplicated
    ASSERT_NEAR(app.getOriginPoint().latitude, startPos.latitude, 1e-6); // Origin NOT overwritten
    ASSERT_NEAR(app.getOriginPoint().longitude, startPos.longitude, 1e-6);
    ASSERT_TRUE(app.isRoverWarningActive(4500)); // Warning is active

    // 1.5 seconds later (timestamp 6000): GPS updates continue, warning remains active
    GeoPoint pos15_5km = GpsSimulator::calculateRoverDisplacement(startPos, 15.5, 45.0);
    app.setCurrentPosition(pos15_5km);
    app.update(6000);
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_TRUE(app.isRoverWarningActive(6000));

    // 3.0 seconds after tap (timestamp 7500): Warning automatically expires without user input
    app.update(7500);
    ASSERT_TRUE(!app.isRoverWarningActive(7500));
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_NEAR(app.getDistance() / 1000.0, 15.5, 0.1);

    // Resume forward driving to 25.0 km -> immediately recovers to State B
    GeoPoint pos25km = GpsSimulator::calculateRoverDisplacement(startPos, 25.0, 45.0);
    app.setCurrentPosition(pos25km);
    app.update(8500);
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::QualifiedNewGrid);

    // 5. Two-Step Natural Target Exit Protection
    // Step 1: Accidental touch on Target Grid character (Row 2)
    UserEvent evTouchChar;
    evTouchChar.type = UserEventType::TouchGridCharacter;
    evTouchChar.gridIndex = 2;
    app.handleUserEvent(evTouchChar, 9000);

    // Character selected and editing armed, BUT Rover Mode is NOT exited!
    ASSERT_TRUE(app.getGridEditor().isEditing());
    ASSERT_TRUE(app.getGridEditor().getCursorColumn() == 2);
    ASSERT_TRUE(app.isRoverMode()); // Still in Rover Mode!

    // Inactivity timeout (5 seconds = EDIT_TIMEOUT_MS): driver didn't turn knob
    app.update(14050); // 9000 + 5050 ms
    ASSERT_TRUE(!app.getGridEditor().isEditing()); // Cursor hidden, edit auto-locked
    ASSERT_TRUE(app.isRoverMode()); // Still in Rover Mode!

    // Step 1 again: Driver intentionally touches character to tune distant station
    app.handleUserEvent(evTouchChar, 15000);
    ASSERT_TRUE(app.getGridEditor().isEditing());
    ASSERT_TRUE(app.isRoverMode());

    // Step 2: Driver turns knob to roll character
    UserEvent evRollKnob;
    evRollKnob.type = UserEventType::RotateClockwise;
    app.handleUserEvent(evRollKnob, 15200);

    // Commit Transition:
    // Rover Mode cleanly exited, stop committed to history, now in stationary Bearing Mode
    ASSERT_TRUE(!app.isRoverMode());
    ASSERT_TRUE(app.getOperationalMode() == OperationalMode::Bearing);
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 2);

    const RoverStop *stop2 = app.getRoverLogManager().getStop(1);
    ASSERT_TRUE(stop2 != nullptr);
    ASSERT_NEAR(stop2->displacement_km, 25.0f, 0.2f);
    ASSERT_TRUE(stop2->qualified_16km);

    PASS();
}

void test_rover_history_undo_modal_and_autorearm() {
    TEST("Rover History & Undo modal, Discard Last Stop, and auto-rearm");

    RoverLogManager::resetHostStorage();

    Board board;
    DisplayUi displayUi;
    InputManager inputManager;
    GpsManager gpsManager;
    Calibration calibration;
    GpsSimulator gpsSimulator;
    SerialCli serialCli(gpsManager, calibration, gpsSimulator);

    AppController app(board, displayUi, inputManager, gpsManager, calibration, gpsSimulator, serialCli);
    app.begin();

    // Start at Site 1 (CM87wa)
    GeoPoint site1(37.421998, -122.084000, true);
    app.setCurrentPosition(site1);

    // Arm Rover Mode (creates Stop 1: CM87wa, 0.0 km)
    UserEvent evTapMyGrid;
    evTapMyGrid.type = UserEventType::TouchLocalGrid;
    app.handleUserEvent(evTapMyGrid, 1000);
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 1);

    // Drive 24.0 km to Site 2 (CM87wb)
    GeoPoint site2 = GpsSimulator::calculateRoverDisplacement(site1, 24.0, 45.0);
    app.setCurrentPosition(site2);
    app.update(2000);

    // Natural exit to stationary mode by editing target (creates Stop 2: CM87wb, 24.0 km)
    UserEvent evTouchChar;
    evTouchChar.type = UserEventType::TouchGridCharacter;
    evTouchChar.gridIndex = 2;
    app.handleUserEvent(evTouchChar, 2500);

    UserEvent evRoll;
    evRoll.type = UserEventType::RotateClockwise;
    app.handleUserEvent(evRoll, 2600);

    ASSERT_TRUE(app.getOperationalMode() == OperationalMode::Bearing);
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 2);

    // Operator discovers Site 2 has severe RF noise / locked gate -> unviable!
    // Open Rover History Modal via 1.5s long-press on Row 1
    UserEvent evLongPress;
    evLongPress.type = UserEventType::LongPressLocalGridTriggered;
    app.handleUserEvent(evLongPress, 3000);
    ASSERT_TRUE(app.getUiMode() == UiMode::RoverHistory);

    // Bezel rotation while Rover History modal is open: must be ignored and not roll target grid
    UserEvent evTurn;
    evTurn.type = UserEventType::RotateClockwise;
    app.handleUserEvent(evTurn, 3060);
    ASSERT_TRUE(!app.getGridEditor().isEditing());
    ASSERT_TRUE(app.getUiMode() == UiMode::RoverHistory);

    // Test Cancel button: modal closes, no change to history or mode
    UserEvent evCancel;
    evCancel.type = UserEventType::CancelModalTriggered;
    app.handleUserEvent(evCancel, 3100);
    app.update(3300); // 200 ms later, modal button release clears
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(app.getOperationalMode() == OperationalMode::Bearing);
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 2);

    // Reopen modal and test bezel press when NOT holding discard: closes modal without modifying history
    app.handleUserEvent(evLongPress, 3400);
    ASSERT_TRUE(app.getUiMode() == UiMode::RoverHistory);
    UserEvent evBezel;
    evBezel.type = UserEventType::EncoderButtonPressed;
    app.handleUserEvent(evBezel, 3450);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(!app.getGridEditor().isEditing());
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 2);

    // Reopen modal, hold DISCARD LAST STOP, and press bezel mid-hold:
    // modal must stay open and hold clock must continue until LONG_PRESS_MS triggers discard
    app.handleUserEvent(evLongPress, 3600);
    ASSERT_TRUE(app.getUiMode() == UiMode::RoverHistory);
    inputManager.injectTouch(true, 240, 280, 3700);
    app.update(3700);
    ASSERT_TRUE(inputManager.isHoldingDiscard());
    inputManager.injectTouch(true, 240, 280, 4200);
    app.update(4200);
    inputManager.injectEncoderButton(true);
    app.update(4250);
    ASSERT_TRUE(app.getUiMode() == UiMode::RoverHistory);
    ASSERT_TRUE(inputManager.isHoldingDiscard());
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 2);
    inputManager.injectTouch(true, 240, 280, 3700 + LONG_PRESS_MS);
    app.update(3700 + LONG_PRESS_MS);
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 1);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    inputManager.injectTouch(false, 0, 0, 3700 + LONG_PRESS_MS + 50);
    app.update(3700 + LONG_PRESS_MS + 50);

    // Discard executed via completed hold:

    // Discard executed:
    // 1. Topmost stop (Site 2) popped from stack -> now 1 stop (Site 1)
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 1);
    ASSERT_TRUE(*app.getRoverLogManager().getLastStop() == *app.getRoverLogManager().getStop(0));

    // 2. Active origin restored to Site 1
    ASSERT_NEAR(app.getOriginPoint().latitude, site1.latitude, 1e-6);
    ASSERT_NEAR(app.getOriginPoint().longitude, site1.longitude, 1e-6);

    // 3. Auto-closes dialog and AUTO-RE-ARMS Rover Mode relative to Site 1!
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(app.getOperationalMode() == OperationalMode::Rover);
    ASSERT_TRUE(!app.getGridEditor().isEditing());

    // Live displacement is immediately 24.0 km relative to Site 1!
    ASSERT_NEAR(app.getDistance() / 1000.0, 24.0, 0.2);

    // 4. GPS Loss in foliage / mountain canyon (State D: GpsLostStale)
    // In Rover Mode, advance time by 3.5 seconds without GPS update
    app.update(7700); // 4100 + 3600 ms (> 3000 ms)
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::GpsLostStale);
    ASSERT_NEAR(app.getLastValidDisplacementKm(), 24.0, 0.2); // Holds last known distance!

    // GPS Signal Recovered: new location received -> immediately returns to State B
    GeoPoint site3 = GpsSimulator::calculateRoverDisplacement(site1, 28.0, 45.0);
    app.setCurrentPosition(site3);
    app.update(8000);
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::QualifiedNewGrid);
    ASSERT_NEAR(app.getDistance() / 1000.0, 28.0, 0.2);

    // 5. Verify discard when GPS fix is stale (>3000 ms) or absent
    // Natural exit to stationary mode at Site 3
    app.handleUserEvent(evTouchChar, 8500);
    app.handleUserEvent(evRoll, 8600);
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 2);

    // Open history modal at 12000 ms (last GPS position was at 8000 ms, 4.0s ago -> stale)
    app.handleUserEvent(evLongPress, 12000);
    ASSERT_TRUE(app.getUiMode() == UiMode::RoverHistory);

    // Trigger Discard at 12500 ms (stale GPS fix)
    UserEvent evDiscard;
    evDiscard.type = UserEventType::DiscardLastStopTriggered;
    app.handleUserEvent(evDiscard, 12500);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(app.getOperationalMode() == OperationalMode::Rover);
    // Because GPS is stale (> 3000 ms old), Rover Card must immediately be GpsLostStale ("NO GPS")
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::GpsLostStale);
    ASSERT_NEAR(app.getLastValidDisplacementKm(), 28.0, 0.2);
    char cardBuf[32];
    formatRoverCard(app.getCurrentRoverState(), app.getLastValidDisplacementKm(), cardBuf, sizeof(cardBuf));
    ASSERT_STR_EQ(cardBuf, "NO GPS    28.0 k");
    ASSERT_TRUE(getRoverStateTextColor(app.getCurrentRoverState()) == COLOR_ROVER_NOGPS_AMBER);
    bool isRevisit28 = app.getRoverLogManager().hasVisitedGrid(app.getMyGrid());
    ASSERT_TRUE(calculateRoverDistanceColor(app.getLastValidDisplacementKm(), isRevisit28) == COLOR_ROVER_QUALIFIED_GREEN);

    PASS();
}

void test_serial_cli_rover_commands() {
    TEST("SerialCli extended rover commands: status, history, undo, max, clear, help");

    RoverLogManager::resetHostStorage();

    GpsManager gm;
    Calibration cal;
    GpsSimulator sim;
    RoverLogManager logMgr;
    logMgr.begin();

    SerialCli cli(gm, cal, sim, &logMgr);

    static std::string cliOut;
    cliOut.clear();
    cli.setOutputHandler([](const char *str, void *ctx) {
        auto *out = static_cast<std::string*>(ctx);
        if (out) *out += str;
    }, &cliOut);

    // 1. Rover Help
    cli.executeCommand("rover help");
    ASSERT_TRUE(cliOut.find("Rover Mode Serial Commands") != std::string::npos);
    ASSERT_TRUE(cliOut.find("rover [status]") != std::string::npos);
    ASSERT_TRUE(cliOut.find("rover start") != std::string::npos);
    ASSERT_TRUE(cliOut.find("rover stop") != std::string::npos);
    ASSERT_TRUE(cliOut.find("rover history") != std::string::npos);
    ASSERT_TRUE(cliOut.find("rover undo") != std::string::npos);
    ASSERT_TRUE(cliOut.find("rover max") != std::string::npos);
    ASSERT_TRUE(cliOut.find("rover clear") != std::string::npos);
    cliOut.clear();

    // 2. Initial Rover Status (Inactive, No Origin)
    cli.executeCommand("rover status");
    ASSERT_TRUE(cliOut.find("Rover Transit Status") != std::string::npos);
    ASSERT_TRUE(cliOut.find("INACTIVE (Bearing Mode)") != std::string::npos);
    ASSERT_TRUE(cliOut.find("Not set") != std::string::npos);
    cliOut.clear();

    // 3. Rover History (Empty) + list/show aliases
    cli.executeCommand("rover history");
    ASSERT_TRUE(cliOut.find("ROVER LOCATION HISTORY (0 stops / max 100)") != std::string::npos);
    ASSERT_TRUE(cliOut.find("(No stops recorded)") != std::string::npos);
    cliOut.clear();

    cli.executeCommand("rover list");
    ASSERT_TRUE(cliOut.find("ROVER LOCATION HISTORY (0 stops / max 100)") != std::string::npos);
    cliOut.clear();

    cli.executeCommand("rover show");
    ASSERT_TRUE(cliOut.find("ROVER LOCATION HISTORY (0 stops / max 100)") != std::string::npos);
    cliOut.clear();

    // 4. Standalone Rover Start & Status (with simulated location)
    gm.setLocation(GeoPoint(37.421998, -122.084000, true));
    cli.executeCommand("rover start");
    ASSERT_TRUE(cliOut.find("Rover mode started at CM87WK91") != std::string::npos);
    ASSERT_TRUE(cli.isRoverMode());
    ASSERT_TRUE(logMgr.getStopCount() == 1); // Auto-logged Stop 1 (ORIGIN)
    cliOut.clear();

    // Set displacement to 8.5 km (State A: In-Transit < 16.0 km)
    cli.setRoverDistance(8500.0);
    cli.setRoverState(RoverState::InTransitUnder16k);
    cli.setCurrentGrid("CM87WK91");
    cli.setGpsFresh(true);

    cli.executeCommand("rover status");
    ASSERT_TRUE(cliOut.find("ACTIVE (Rover Mode)") != std::string::npos);
    ASSERT_TRUE(cliOut.find("37.421998, -122.084000") != std::string::npos);
    ASSERT_TRUE(cliOut.find("8.5 km") != std::string::npos);
    ASSERT_TRUE(cliOut.find("SAME GRID") != std::string::npos);
    ASSERT_TRUE(cliOut.find("STATE A: In-Transit") != std::string::npos);
    cliOut.clear();

    // Move to 24.5 km into new grid CM87wb (State B: QUALIFIED)
    cli.setRoverDistance(24500.0);
    cli.setRoverState(RoverState::QualifiedNewGrid);
    cli.setCurrentGrid("CM87WB02");
    cli.executeCommand("rover status");
    ASSERT_TRUE(cliOut.find("24.5 km") != std::string::npos);
    ASSERT_TRUE(cliOut.find("TRAVERSED GRID") != std::string::npos);
    ASSERT_TRUE(cliOut.find("STATE B: QUALIFIED") != std::string::npos);
    cliOut.clear();

    // 5. Standalone Rover Stop -> commits stop to history
    gm.setLocation(GeoPoint(37.581204, -122.215401, true));
    cli.executeCommand("rover stop");
    ASSERT_TRUE(cliOut.find("Rover mode stopped. Position committed to history.") != std::string::npos);
    ASSERT_TRUE(!cli.isRoverMode());
    ASSERT_TRUE(logMgr.getStopCount() == 2);
    cliOut.clear();

    // Stop again when already inactive -> warning
    cli.executeCommand("rover stop");
    ASSERT_TRUE(cliOut.find("not currently active") != std::string::npos);
    cliOut.clear();

    // 6. Rover History Formatted ASCII Table Dump
    cli.executeCommand("rover history");
    ASSERT_TRUE(cliOut.find("ROVER LOCATION HISTORY (2 stops / max 100)") != std::string::npos);
    ASSERT_TRUE(cliOut.find("# | UTC Timestamp       | Latitude   | Longitude    | Grid     | Disp (km) | Status") != std::string::npos);
    ASSERT_TRUE(cliOut.find("1 |") != std::string::npos);
    ASSERT_TRUE(cliOut.find("ORIGIN") != std::string::npos);
    ASSERT_TRUE(cliOut.find("2 |") != std::string::npos);
    ASSERT_TRUE(cliOut.find("24.5 k") != std::string::npos);
    ASSERT_TRUE(cliOut.find("QUALIFIED") != std::string::npos);
    cliOut.clear();

    // Also check alias 'rover log'
    cli.executeCommand("rover log");
    ASSERT_TRUE(cliOut.find("ROVER LOCATION HISTORY (2 stops / max 100)") != std::string::npos);
    cliOut.clear();

    // 7. Rover Undo -> pops top stop, auto-rearms
    cli.executeCommand("rover undo");
    ASSERT_TRUE(cliOut.find("Discarded last stop") != std::string::npos);
    ASSERT_TRUE(logMgr.getStopCount() == 1);
    ASSERT_TRUE(cli.isRoverMode());
    cliOut.clear();

    // Undo initial stop -> stack now empty
    cli.executeCommand("rover undo");
    ASSERT_TRUE(cliOut.find("Rover history is now empty") != std::string::npos);
    ASSERT_TRUE(logMgr.isEmpty());
    cliOut.clear();

    // Undo on empty stack -> protected
    cli.executeCommand("rover undo");
    ASSERT_TRUE(cliOut.find("No stops to undo (history is empty)") != std::string::npos);
    cliOut.clear();

    // 8. Rover Max Stops Configuration
    cli.executeCommand("rover max");
    ASSERT_TRUE(cliOut.find("Max stops capacity: 100") != std::string::npos);
    cliOut.clear();

    cli.executeCommand("rover max 50");
    ASSERT_TRUE(cliOut.find("Max stops capacity set to 50") != std::string::npos);
    ASSERT_TRUE(logMgr.getMaxStops() == 50);
    cliOut.clear();

    // Clamping to MIN_ROVER_STOPS (10)
    cli.executeCommand("rover max 5");
    ASSERT_TRUE(cliOut.find("Max stops capacity set to 10") != std::string::npos);
    ASSERT_TRUE(logMgr.getMaxStops() == 10);
    cliOut.clear();

    // Clamping to ABS_MAX_ROVER_STOPS (500)
    cli.executeCommand("rover max 999");
    ASSERT_TRUE(cliOut.find("Max stops capacity set to 500") != std::string::npos);
    ASSERT_TRUE(logMgr.getMaxStops() == 500);
    cliOut.clear();

    cli.executeCommand("rover max 100");
    cliOut.clear();

    // 9. Rover Clear with confirmation prompt and abort
    RoverStop dummy(1000, 37.0, -122.0, "CM87wa", 0.0f, false);
    logMgr.appendStop(dummy);
    ASSERT_TRUE(logMgr.getStopCount() == 1);

    // Unconfirmed 'rover clear' sets pendingClear_ and prompts warning
    cli.executeCommand("rover clear");
    ASSERT_TRUE(cliOut.find("WARNING: This will permanently erase") != std::string::npos);
    ASSERT_TRUE(logMgr.getStopCount() == 1); // Not cleared yet!
    cliOut.clear();

    // Abort with 'no'
    cli.executeCommand("no");
    ASSERT_TRUE(cliOut.find("Rover clear aborted") != std::string::npos);
    ASSERT_TRUE(logMgr.getStopCount() == 1);
    cliOut.clear();

    // Trigger clear again and confirm with 'yes'
    cli.executeCommand("rover clear");
    cliOut.clear();
    cli.executeCommand("yes");
    ASSERT_TRUE(cliOut.find("Rover location history cleared from NVS") != std::string::npos);
    ASSERT_TRUE(logMgr.isEmpty());
    cliOut.clear();

    // Verify non-sticky confirmation: typing an unrelated command aborts pending clear
    logMgr.appendStop(dummy);
    ASSERT_TRUE(logMgr.getStopCount() == 1);
    cli.executeCommand("rover clear");
    cliOut.clear();
    cli.executeCommand("rover"); // Unrelated command
    ASSERT_TRUE(cliOut.find("Rover clear aborted") != std::string::npos);
    cliOut.clear();
    // Subsequent 'yes' must NOT clear history
    cli.executeCommand("yes");
    ASSERT_TRUE(logMgr.getStopCount() == 1); // History safe!
    cliOut.clear();

    // Single-line 'rover clear confirm' and 'rover clear yes'
    cli.executeCommand("rover clear confirm");
    ASSERT_TRUE(cliOut.find("Rover location history cleared from NVS") != std::string::npos);
    ASSERT_TRUE(logMgr.isEmpty());
    cliOut.clear();

    PASS();
}

void test_rover_simulation_scenarios_e2e() {
    TEST("End-to-End Simulation: 16 km transit, backtrack, signal loss, and loop course revisit");

    RoverLogManager::resetHostStorage();

    Board board;
    DisplayUi displayUi;
    InputManager inputManager;
    GpsManager gpsManager;
    Calibration calibration;
    GpsSimulator gpsSimulator;
    SerialCli serialCli(gpsManager, calibration, gpsSimulator);

    AppController app(board, displayUi, inputManager, gpsManager, calibration, gpsSimulator, serialCli);
    app.begin();

    static std::string cliOut;
    cliOut.clear();
    serialCli.setOutputHandler([](const char *str, void *ctx) {
        auto *out = static_cast<std::string*>(ctx);
        if (out) *out += str;
    }, &cliOut);

    auto injectKsxt = [&](const GeoPoint &pt, float hdg, BearingQuality q, unsigned long nowMs) {
        char buf[256];
        GpsSimulator::generateKsxt(buf, sizeof(buf), "20261108160000.00",
                                  pt.latitude, pt.longitude, hdg, q);
        serialCli.executeCommand(buf, nowMs);
        app.update(nowMs);
    };

    // ==============================================================
    // Scenario 1: 16 km Transit Journey (State A -> State B)
    // ==============================================================
    GeoPoint originSite(37.421998, -122.084000, true); // CM87wa
    injectKsxt(originSite, 45.0f, BEARING_FIXED, 1000);

    // Emulate Row 1 tap via CLI command 'rover start'
    serialCli.executeCommand("rover start", 1000);
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_TRUE(cliOut.find("Rover mode started at CM87WK91") != std::string::npos);
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 1);
    ASSERT_TRUE(app.getRoverLogManager().getStop(0)->timestamp == utcCalendarToEpoch(2026, 11, 8, 16, 0, 0));
    cliOut.clear();

    // Status at origin: State A, SAME GRID, 0.0 km
    serialCli.executeCommand("rover status", 1100);
    ASSERT_TRUE(cliOut.find("ACTIVE (Rover Mode)") != std::string::npos);
    ASSERT_TRUE(cliOut.find("0.0 km") != std::string::npos);
    ASSERT_TRUE(cliOut.find("SAME GRID") != std::string::npos);
    ASSERT_TRUE(cliOut.find("STATE A: In-Transit") != std::string::npos);
    ASSERT_TRUE(cliOut.find("FIXED (High-Precision RTK)") != std::string::npos);
    cliOut.clear();

    // Drive 12.0 km (still under 16 km -> State A, Traversed Grid)
    GeoPoint pos12km = GpsSimulator::calculateRoverDisplacement(originSite, 12.0, 45.0);
    injectKsxt(pos12km, 45.0f, BEARING_FIXED, 2000);

    serialCli.executeCommand("rover status", 2000);
    ASSERT_TRUE(cliOut.find("12.0 km") != std::string::npos);
    ASSERT_TRUE(cliOut.find("STATE A: In-Transit") != std::string::npos);
    cliOut.clear();

    // Break past 16 km threshold to 24.2 km into CM87wb -> State B (QUALIFIED)
    GeoPoint site2 = GpsSimulator::calculateRoverDisplacement(originSite, 24.2, 45.0);
    injectKsxt(site2, 45.0f, BEARING_FIXED, 3000);

    serialCli.executeCommand("rover status", 3000);
    ASSERT_TRUE(cliOut.find("24.2 km") != std::string::npos);
    ASSERT_TRUE(cliOut.find("TRAVERSED GRID") != std::string::npos);
    ASSERT_TRUE(cliOut.find("STATE B: QUALIFIED") != std::string::npos);
    cliOut.clear();

    // Verify stationary vehicle fix: standing still at site2 for 5 seconds receiving identical KSXT
    // keeps GPS watchdog fresh and NEVER triggers false-positive State D (NO GPS)
    injectKsxt(site2, 45.0f, BEARING_FIXED, 4000);
    injectKsxt(site2, 45.0f, BEARING_FIXED, 5000);
    injectKsxt(site2, 45.0f, BEARING_FIXED, 6000);
    injectKsxt(site2, 45.0f, BEARING_FIXED, 7000);
    injectKsxt(site2, 45.0f, BEARING_FIXED, 8000);
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::QualifiedNewGrid);

    // Stop transit via CLI 'rover stop' -> commits Site 2 to contest history log
    serialCli.executeCommand("rover stop", 8100);
    ASSERT_TRUE(!app.isRoverMode());
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 2);
    const RoverStop *stop2 = app.getRoverLogManager().getLastStop();
    ASSERT_TRUE(stop2 != nullptr);
    ASSERT_NEAR(stop2->displacement_km, 24.2f, 0.2f);
    ASSERT_TRUE(stop2->qualified_16km);
    cliOut.clear();

    // ==============================================================
    // Scenario 2: Mountain Canyon Backtrack Retreat (State B -> State A -> State B)
    // ==============================================================
    // Depart Site 2 towards mountain ridge
    serialCli.executeCommand("rover start", 10000);
    ASSERT_TRUE(app.isRoverMode());
    cliOut.clear();

    // Climb ridge to 16.8 km -> State B (QUALIFIED)
    GeoPoint pos16_8km = GpsSimulator::calculateRoverDisplacement(site2, 16.8, 30.0);
    injectKsxt(pos16_8km, 30.0f, BEARING_FIXED, 11000);
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::QualifiedNewGrid);

    serialCli.executeCommand("rover status", 11000);
    ASSERT_TRUE(cliOut.find("16.8 km") != std::string::npos);
    ASSERT_TRUE(cliOut.find("STATE B: QUALIFIED") != std::string::npos);
    cliOut.clear();

    // Switchback turn down canyon: straight-line distance retreats to 15.1 km (< 16 km)
    // Assert instantaneous, hysteresis-free drop to State A
    GeoPoint pos15_1km = GpsSimulator::calculateRoverDisplacement(site2, 15.1, 30.0);
    injectKsxt(pos15_1km, 30.0f, BEARING_FIXED, 12000);
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::InTransitUnder16k);

    serialCli.executeCommand("rover status", 12000);
    ASSERT_TRUE(cliOut.find("15.1 km") != std::string::npos);
    ASSERT_TRUE(cliOut.find("STATE A: In-Transit") != std::string::npos);
    cliOut.clear();

    // Ridge breakout to 21.5 km -> recovers immediately to State B
    GeoPoint site3 = GpsSimulator::calculateRoverDisplacement(site2, 21.5, 30.0);
    injectKsxt(site3, 30.0f, BEARING_FIXED, 13000);
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::QualifiedNewGrid);

    // Commit Site 3
    serialCli.executeCommand("rover stop", 13100);
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 3);
    cliOut.clear();

    // ==============================================================
    // Scenario 3: GPS Signal Drop and Watchdog Recovery (State B -> State D -> State B)
    // ==============================================================
    serialCli.executeCommand("rover start", 14000);
    ASSERT_TRUE(app.isRoverMode());
    cliOut.clear();

    GeoPoint pos19km = GpsSimulator::calculateRoverDisplacement(site3, 19.0, 45.0);
    injectKsxt(pos19km, 45.0f, BEARING_FIXED, 15000);
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::QualifiedNewGrid);

    // Signal drop in dense canopy: advance time by 3.6 seconds (> 3000 ms watchdog) without GPS update
    app.update(18600);
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::GpsLostStale);
    ASSERT_TRUE(getRoverStateTextColor(app.getCurrentRoverState()) == COLOR_ROVER_NOGPS_AMBER);
    bool isRevisit19 = app.getRoverLogManager().hasVisitedGrid(app.getMyGrid());
    ASSERT_TRUE(calculateRoverDistanceColor(app.getLastValidDisplacementKm(), isRevisit19) == COLOR_ROVER_QUALIFIED_GREEN);

    serialCli.executeCommand("rover status", 18600);
    ASSERT_TRUE(cliOut.find("STATE D: NO GPS") != std::string::npos);
    ASSERT_TRUE(cliOut.find("19.0 km") != std::string::npos); // Holds last valid reading!
    ASSERT_TRUE(cliOut.find("Stale / Timeout") != std::string::npos);
    cliOut.clear();

    // GPS fix recovered -> returns to State B
    GeoPoint site4 = GpsSimulator::calculateRoverDisplacement(site3, 22.0, 45.0);
    injectKsxt(site4, 45.0f, BEARING_FIXED, 19000);
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::QualifiedNewGrid);

    serialCli.executeCommand("rover status", 19000);
    ASSERT_TRUE(cliOut.find("STATE B: QUALIFIED") != std::string::npos);
    ASSERT_TRUE(cliOut.find("Fresh") != std::string::npos);
    cliOut.clear();

    serialCli.executeCommand("rover stop", 19100);
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 4);
    cliOut.clear();

    // ==============================================================
    // Scenario 4: Loop Course Revisit (State C Assertion)
    // ==============================================================
    // Depart Site 4 and travel back to origin grid CM87wa (already activated at Stop 1)
    serialCli.executeCommand("rover start", 20000);
    ASSERT_TRUE(app.isRoverMode());
    cliOut.clear();

    // Drive back to originSite coordinates (CM87wa) >= 16 km displacement from Site 4
    injectKsxt(originSite, 45.0f, BEARING_FIXED, 21000);
    app.update(21000);

    // Assert State C (REVISITED)
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::QualifiedRevisitedGrid);

    // Signal drop during State C (REVISITED): "NO GPS" in Amber, distance retains Royal Blue
    app.update(24500); // 3500 ms (> 3000 ms watchdog) without GPS update
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::GpsLostStale);
    ASSERT_TRUE(getRoverStateTextColor(app.getCurrentRoverState()) == COLOR_ROVER_NOGPS_AMBER);
    bool isRevisitOrigin = app.getRoverLogManager().hasVisitedGrid(app.getMyGrid());
    ASSERT_TRUE(calculateRoverDistanceColor(app.getLastValidDisplacementKm(), isRevisitOrigin) == COLOR_ROVER_REVISIT_BLUE);

    // Re-acquire GPS fix: returns to State C
    injectKsxt(originSite, 45.0f, BEARING_FIXED, 24600);
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::QualifiedRevisitedGrid);

    serialCli.executeCommand("rover status", 24600);
    ASSERT_TRUE(cliOut.find("STATE C: REVISITED") != std::string::npos);
    ASSERT_TRUE(cliOut.find("Previously Visited") != std::string::npos);
    cliOut.clear();

    // Commit revisited stop
    serialCli.executeCommand("rover stop", 21100);
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 5);
    cliOut.clear();

    // Verify formatted ASCII contest history table has 5 stops with all details
    serialCli.executeCommand("rover history", 21200);
    ASSERT_TRUE(cliOut.find("ROVER LOCATION HISTORY (5 stops / max 100)") != std::string::npos);
    ASSERT_TRUE(cliOut.find("1 |") != std::string::npos);
    ASSERT_TRUE(cliOut.find("ORIGIN") != std::string::npos);
    ASSERT_TRUE(cliOut.find("2 |") != std::string::npos);
    ASSERT_TRUE(cliOut.find("3 |") != std::string::npos);
    ASSERT_TRUE(cliOut.find("4 |") != std::string::npos);
    ASSERT_TRUE(cliOut.find("5 |") != std::string::npos);
    cliOut.clear();

    // Verify CLI Undo pops Stop 5 and auto-rearms Rover Mode relative to Site 4
    serialCli.executeCommand("rover undo", 22000);
    ASSERT_TRUE(cliOut.find("Discarded last stop") != std::string::npos);
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 4);
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_NEAR(app.getOriginPoint().latitude, site4.latitude, 1e-5);
    ASSERT_NEAR(app.getOriginPoint().longitude, site4.longitude, 1e-5);
    cliOut.clear();

    // Verify CLI Max Stops adjustment
    serialCli.executeCommand("rover max 150", 22100);
    ASSERT_TRUE(cliOut.find("Max stops capacity set to 150") != std::string::npos);
    ASSERT_TRUE(app.getRoverLogManager().getMaxStops() == 150);
    cliOut.clear();

    // Verify CLI Clear
    serialCli.executeCommand("rover clear confirm", 22200);
    ASSERT_TRUE(cliOut.find("Rover location history cleared from NVS") != std::string::npos);
    ASSERT_TRUE(app.getRoverLogManager().isEmpty());
    cliOut.clear();

    PASS();
}

void test_legacy_nmea_end_to_end() {
    TEST("Legacy NMEA ($GPHDT + $GNGLL) end-to-end compatibility and Rover Mode");

    RoverLogManager::resetHostStorage();

    Board board;
    DisplayUi displayUi;
    InputManager inputManager;
    GpsManager gpsManager;
    Calibration calibration;
    GpsSimulator gpsSimulator;
    SerialCli serialCli(gpsManager, calibration, gpsSimulator);

    AppController app(board, displayUi, inputManager, gpsManager, calibration, gpsSimulator, serialCli);
    app.begin();

    // 1. Feed pure legacy $GPHDT (5 samples to fill filter window) and $GNGLL messages
    for (int i = 0; i < 5; i++) {
        gpsManager.feedSentence("$GPHDT,225.4,T*2B", 1000 + i * 200);
    }
    gpsManager.feedSentence("$GNGLL,3725.3199,N,12205.0400,W,164500.00,A,A*50", 1800);
    app.update(1800);

    // Assert Heading parsed with FIXED quality (white, with 270 deg perpendicular antenna offset), position parsed, time synced
    ASSERT_TRUE(gpsManager.hasHeading());
    ASSERT_NEAR(gpsManager.getHeading(), std::fmod(225.4 + 270.0, 360.0), 0.1);
    ASSERT_TRUE(gpsManager.getBearingQuality() == BEARING_FIXED);

    ASSERT_TRUE(gpsManager.hasLocation());
    ASSERT_NEAR(gpsManager.getLocation().latitude, 37.421998, 1e-4);
    ASSERT_NEAR(gpsManager.getLocation().longitude, -122.084000, 1e-4);
    ASSERT_STR_EQ(app.getMyGrid(), "CM87WK91");

    ASSERT_TRUE(gpsManager.hasTime());
    ASSERT_TRUE(gpsManager.getHours() == 16);
    ASSERT_TRUE(gpsManager.getMinutes() == 45);

    // Stream health evaluation: OK_FIXED
    ASSERT_TRUE(gpsManager.evaluateStreamHealth(1800) == GPS_LINK_OK_FIXED);

    // 2. Rover Mode with pure legacy messages
    UserEvent evTapMyGrid;
    evTapMyGrid.type = UserEventType::TouchLocalGrid;
    app.handleUserEvent(evTapMyGrid, 1100);
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 1);
    // Verified timestamp falls back to seconds-into-the-day (16*3600 + 45*60)
    ASSERT_TRUE(app.getRoverLogManager().getStop(0)->timestamp == 16 * 3600 + 45 * 60);

    // Drive 20 km North (lat moves from 37.4220 to ~37.6020)
    // 37 deg 36.1200' N = 37.6020 N
    gpsManager.feedSentence("$GPHDT,0.0,T*1F", 2000);
    gpsManager.feedSentence("$GNGLL,3736.1200,N,12205.0400,W,170500.00,A,A*57", 2000);
    app.update(2000);

    // Rover card must qualify State B (>= 16 km, new grid)
    ASSERT_TRUE(app.getCurrentRoverState() == RoverState::QualifiedNewGrid);

    // Natural exit via target edit
    UserEvent evTouchChar;
    evTouchChar.type = UserEventType::TouchGridCharacter;
    evTouchChar.gridIndex = 2;
    app.handleUserEvent(evTouchChar, 2500);

    UserEvent evRollKnob;
    evRollKnob.type = UserEventType::RotateClockwise;
    app.handleUserEvent(evRollKnob, 2600);

    ASSERT_TRUE(!app.isRoverMode());
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 2);
    const RoverStop *stop2 = app.getRoverLogManager().getStop(1);
    ASSERT_TRUE(stop2 != nullptr);
    ASSERT_TRUE(stop2->qualified_16km);
    ASSERT_NEAR(stop2->displacement_km, 20.0f, 0.5f);

    // 3. Lost signal on legacy stream: empty $GPHDT triggers BEARING_LOST
    gpsManager.feedSentence("$GPHDT,,T*2B", 3000);
    app.update(3000);
    ASSERT_TRUE(gpsManager.getBearingQuality() == BEARING_LOST);

    PASS();
}

void test_ble_serial_manager() {
    TEST("BleSerialManager lifecycle, callbacks, and TX buffering");

    BleSerialManager ble;
    ASSERT_TRUE(!ble.isConnected());
    ASSERT_TRUE(!ble.isSubscribed());
    ble.begin("Compass-Test");
    ASSERT_STR_EQ(ble.getDeviceName(), "Compass-Test");
    ASSERT_TRUE(ble.isAdvertising());

    bool connState = false;
    int connCalls = 0;
    struct ConnCapture { bool *state; int *calls; } capture{&connState, &connCalls};
    ble.setConnectionCallback([](bool connected, void *ctx) {
        auto *c = static_cast<ConnCapture*>(ctx);
        *c->state = connected;
        (*c->calls)++;
    }, &capture);

    ble.setConnected(true);
    ASSERT_TRUE(ble.isConnected());
    ASSERT_TRUE(!ble.isAdvertising());
    ASSERT_TRUE(connState == true);
    ASSERT_TRUE(connCalls == 1);

    // Connected but not yet subscribed (client still discovering services): output is dropped
    ASSERT_TRUE(!ble.isSubscribed());
    ble.println("too early");
    ble.update(0);
    ASSERT_TRUE(ble.getTxBuffer().empty());
    ASSERT_TRUE(ble.getTxQueued() == 0);

    ble.setSubscribed(true);
    ASSERT_TRUE(ble.isSubscribed());

    // Output is queued and only sent from update()
    ble.print("Hello ");
    ble.println("BLE");
    ASSERT_TRUE(ble.getTxBuffer().empty());
    ASSERT_TRUE(ble.getTxQueued() == 11);
    ble.update(0);
    ASSERT_STR_EQ(ble.getTxBuffer().c_str(), "Hello BLE\r\n");
    ASSERT_TRUE(ble.getTxQueued() == 0);

    ble.clearTxBuffer();
    ble.printFormat("Value: %d", 42);
    ble.update(0);
    ASSERT_STR_EQ(ble.getTxBuffer().c_str(), "Value: 42");

    // Long formatted output is not truncated
    ble.clearTxBuffer();
    std::string longArg(700, 'x');
    ble.printFormat("<%s>", longArg.c_str());
    ble.flushTx();  // 702 bytes at 20 bytes per notification takes several updates
    ASSERT_TRUE(ble.getTxBuffer() == "<" + longArg + ">");

    std::string receivedData;
    ble.setDataReceivedCallback([](const char *data, size_t len, void *ctx) {
        static_cast<std::string*>(ctx)->append(data, len);
    }, &receivedData);

    ble.simulateRx("status\n", 7);
    ASSERT_STR_EQ(receivedData.c_str(), "status\n");

    // RX bytes left over from a previous session are discarded on reconnect
    receivedData.clear();
    ble.setDataReceivedCallback(nullptr, nullptr);
    ble.handleRxData("stale", 5);          // arrives, but is not drained before the link drops
    ble.handleDisconnect();
    ble.handleConnect(1);
    ble.handleRxData("fresh\n", 6);
    ble.setDataReceivedCallback([](const char *data, size_t len, void *ctx) {
        static_cast<std::string*>(ctx)->append(data, len);
    }, &receivedData);
    connCalls = 0;
    ble.update(0);
    ASSERT_STR_EQ(receivedData.c_str(), "fresh\n");
    // Disconnect + reconnect between two updates yields one state-based callback
    ASSERT_TRUE(connCalls == 1);
    ASSERT_TRUE(connState == true);

    ble.setConnected(false);
    ASSERT_TRUE(!ble.isConnected());
    ASSERT_TRUE(!ble.isSubscribed());
    ASSERT_TRUE(connState == false);

    // disconnect() waits for queued output to be sent before dropping the link
    ble.setConnected(true);
    ble.setSubscribed(true);
    ble.clearTxBuffer();
    ble.println("bye");
    ble.disconnect();
    ble.print("after disconnect request");  // ignored once a disconnect is pending
    ble.update(1000);
    ASSERT_STR_EQ(ble.getTxBuffer().c_str(), "bye\r\n");
    ASSERT_TRUE(ble.isConnected());          // grace period for the last notification
    ble.update(1200);
    ASSERT_TRUE(!ble.isConnected());

    // Stalled unsubscribed connection is torn down automatically so advertising resumes
    ble.setConnected(true);  // sets connectMs_ = 0 via synchronous update(0)
    ble.update(9999);
    ASSERT_TRUE(ble.isConnected());
    ble.update(10000);
    ASSERT_TRUE(!ble.isConnected());
    ASSERT_TRUE(ble.isAdvertising());

    // RF diagnostics flag defaults off and toggles
    ASSERT_TRUE(!ble.isDiagEnabled());
    ble.setDiagEnabled(true);
    ASSERT_TRUE(ble.isDiagEnabled());
    ble.setDiagEnabled(false);
    ASSERT_TRUE(!ble.isDiagEnabled());

    // Suffix configuration & persistence
    BleSerialManager::resetHostStorage();
    BleSerialManager bleSuff;
    bleSuff.begin();
    ASSERT_STR_EQ(bleSuff.getDeviceName(), "GNSS-Compass-test");
    ASSERT_STR_EQ(bleSuff.getDeviceSuffix(), "test");
    ASSERT_TRUE(!bleSuff.isCustomSuffix());

    // Validation: too long (> 16 chars)
    ASSERT_TRUE(!bleSuff.setDeviceSuffix("12345678901234567"));
    // Validation: contains spaces
    ASSERT_TRUE(!bleSuff.setDeviceSuffix("bad suffix"));
    // Validation: empty
    ASSERT_TRUE(!bleSuff.setDeviceSuffix("   "));

    // Valid suffix
    ASSERT_TRUE(bleSuff.setDeviceSuffix("Rover-99"));
    ASSERT_STR_EQ(bleSuff.getDeviceName(), "GNSS-Compass-Rover-99");
    ASSERT_STR_EQ(bleSuff.getDeviceSuffix(), "Rover-99");
    ASSERT_TRUE(bleSuff.isCustomSuffix());

    // Persistence across instances
    BleSerialManager bleSuff2;
    bleSuff2.begin();
    ASSERT_STR_EQ(bleSuff2.getDeviceName(), "GNSS-Compass-Rover-99");
    ASSERT_STR_EQ(bleSuff2.getDeviceSuffix(), "Rover-99");
    ASSERT_TRUE(bleSuff2.isCustomSuffix());

    // Reset back to default
    ASSERT_TRUE(bleSuff2.resetDeviceSuffix());
    ASSERT_STR_EQ(bleSuff2.getDeviceName(), "GNSS-Compass-test");
    ASSERT_STR_EQ(bleSuff2.getDeviceSuffix(), "test");
    ASSERT_TRUE(!bleSuff2.isCustomSuffix());

    BleSerialManager::resetHostStorage();

    PASS();
}

void test_ble_tx_queue() {
    TEST("BleSerialManager TX queue: MTU chunking, backoff, congestion, overflow, disconnect");

    BleSerialManager ble;
    ble.begin("Queue-Test");
    ble.setConnected(true);
    ble.setSubscribed(true);

    // Default MTU 23 -> 20-byte notifications
    std::string payload;
    for (int i = 0; i < 100; ++i) payload += static_cast<char>('A' + (i % 26));
    ble.print(payload.c_str());
    ble.update(0);
    ASSERT_TRUE(ble.getTxBuffer() == payload);
    ASSERT_TRUE(ble.getNotifyCount() == 5);
    ASSERT_TRUE(ble.getMaxNotifySize() == 20);

    // Negotiated MTU is reported right away and caps notifications at 244 bytes
    ble.setMtu(512);
    ASSERT_TRUE(ble.getMtu() == 512);
    ble.clearTxBuffer();
    std::string big(1000, 'm');
    ble.print(big.c_str());
    ble.update(0);
    ASSERT_TRUE(ble.getTxBuffer() == big);
    ASSERT_TRUE(ble.getMaxNotifySize() == 244);

    // A rejected send backs off and retries the same chunk later, without losing data
    ble.clearTxBuffer();
    ble.failNextSends(1);
    ble.print("retry me");
    ble.update(100);
    ASSERT_TRUE(ble.getTxBuffer().empty());
    ASSERT_TRUE(ble.getTxRetries() == 1);
    ble.update(105);                         // still inside the backoff window
    ASSERT_TRUE(ble.getTxBuffer().empty());
    ble.update(130);
    ASSERT_STR_EQ(ble.getTxBuffer().c_str(), "retry me");

    // Congestion pauses sending until the stack clears it
    ble.clearTxBuffer();
    ble.setCongested(true);
    ble.print("held");
    ble.update(200);
    ASSERT_TRUE(ble.getTxBuffer().empty());
    ble.setCongested(false);
    ble.update(210);
    ASSERT_STR_EQ(ble.getTxBuffer().c_str(), "held");

    // A ~100-line dump fits in the queue and drains over several updates
    ble.clearTxBuffer();
    std::string dump;
    char line[96];
    for (int i = 0; i < 100; ++i) {
        std::snprintf(line, sizeof(line), "%3d | FN31pr | 2026-11-10 12:00 | 123.4 km | qualified stop", i);
        ble.println(line);
        dump += line;
        dump += "\r\n";
    }
    ASSERT_TRUE(dump.size() > 6000);
    ASSERT_TRUE(ble.getTxDroppedBytes() == 0);
    ASSERT_TRUE(ble.getTxQueued() == dump.size());
    for (int i = 0; i < 20 && ble.getTxQueued() > 0; ++i) ble.update(300 + i);
    ASSERT_TRUE(ble.getTxBuffer() == dump);

    // Overflow: writes are dropped until the queue drains, then one notice is sent
    ble.clearTxBuffer();
    std::string block(5000, 'q');
    ble.print(block.c_str());
    ble.print(block.c_str());
    ble.print(block.c_str());   // does not fit (15000 > 12288)
    ble.print("x");             // dropped too: queue has not drained yet
    ASSERT_TRUE(ble.getTxDroppedBytes() == 5001);
    for (int i = 0; i < 30; ++i) ble.update(400 + i);
    ASSERT_TRUE(ble.getTxBuffer().find(block + block) == 0);
    ASSERT_TRUE(ble.getTxBuffer().find("5001 bytes of output dropped") != std::string::npos);
    ASSERT_TRUE(ble.getTxQueued() == 0);
    ble.clearTxBuffer();
    ble.print("ok");
    ble.update(500);
    ASSERT_STR_EQ(ble.getTxBuffer().c_str(), "ok");

    // Queued output is discarded when the link drops
    ble.clearTxBuffer();
    ble.setCongested(true);
    ble.print("never sent");
    ble.setConnected(false);
    ASSERT_TRUE(ble.getTxQueued() == 0);
    ble.setConnected(true);
    ble.setSubscribed(true);
    ble.update(600);
    ASSERT_TRUE(ble.getTxBuffer().empty());

    PASS();
}

void test_ble_diagnostics_and_text_helpers() {
    TEST("BleDiagnostics event log policy, LineBuffer editing, and textout helpers");

    BleDiagnostics diag;
    std::string log;
    diag.setLogSink([](const char *line, void *ctx) {
        static_cast<std::string*>(ctx)->append(line);
    }, &log);

    // Disconnects are always logged; MTU only with diagnostics enabled
    const uint8_t bda[6] = {0xaa, 0xbb, 0xcc, 0x01, 0x02, 0x03};
    diag.push(BleDiagnostics::EVT_DISCONNECT, 0, 0, 0x13, 0, 0, bda);
    diag.push(BleDiagnostics::EVT_MTU, 0, 0, 247);
    diag.update(1000, nullptr);
    ASSERT_TRUE(log.find("DISCONNECT") != std::string::npos);
    ASSERT_TRUE(log.find("reason=0x13 (remote user terminated (clean))") != std::string::npos);
    ASSERT_TRUE(log.find("aa:bb:cc:01:02:03") != std::string::npos);
    ASSERT_TRUE(log.find("MTU") == std::string::npos);

    log.clear();
    diag.setEnabled(true);
    diag.push(BleDiagnostics::EVT_MTU, 0, 0, 247);
    diag.update(2000, nullptr);
    ASSERT_TRUE(log.find("mtu=247") != std::string::npos);

    // Queue overflow is counted and reported, never blocks
    log.clear();
    for (int i = 0; i < 30; ++i) diag.push(BleDiagnostics::EVT_ADV_REQUEST, 0);
    diag.update(2100, nullptr);
    ASSERT_TRUE(log.find("diagnostic events dropped") != std::string::npos);

    // LineBuffer: printable filter, backspace, line completion
    LineBuffer lb;
    ASSERT_TRUE(lb.feed('\n') == LineBuffer::Ignored);
    ASSERT_TRUE(lb.feed('a') == LineBuffer::Appended);
    ASSERT_TRUE(lb.feed('x') == LineBuffer::Appended);
    ASSERT_TRUE(lb.feed('\b') == LineBuffer::Erased);
    ASSERT_TRUE(lb.feed('\x01') == LineBuffer::Ignored);
    ASSERT_TRUE(lb.feed('b') == LineBuffer::Appended);
    ASSERT_TRUE(lb.feed('\r') == LineBuffer::LineReady);
    ASSERT_STR_EQ(lb.c_str(), "ab");
    lb.clear();
    ASSERT_TRUE(lb.empty());
    // Bare Enter (\r) on empty buffer returns LineReady, and trailing \n is ignored
    ASSERT_TRUE(lb.feed('\r') == LineBuffer::LineReady);
    ASSERT_STR_EQ(lb.c_str(), "");
    lb.clear();
    ASSERT_TRUE(lb.feed('\n') == LineBuffer::Ignored);

    for (int i = 0; i < 300; ++i) lb.feed('z');
    ASSERT_TRUE(lb.length() == LineBuffer::kCapacity - 1);

    // Ctrl+C (3) and Ctrl+U (21) clear the line
    lb.reset();
    lb.feed('r');
    lb.feed('e');
    lb.feed('t');
    ASSERT_TRUE(lb.feed(3) == LineBuffer::Cleared); // Ctrl+C
    ASSERT_TRUE(lb.empty());
    lb.feed('r');
    lb.feed('e');
    ASSERT_TRUE(lb.feed(21) == LineBuffer::Cleared); // Ctrl+U
    ASSERT_TRUE(lb.empty());

    // textout::println delivers text and CRLF in one sink call, even for long lines
    struct Capture { std::string text; int calls = 0; } cap;
    auto sink = [](const char *s, void *ctx) {
        auto *c = static_cast<Capture*>(ctx);
        c->text += s;
        c->calls++;
    };
    textout::println(sink, &cap, "hello");
    ASSERT_STR_EQ(cap.text.c_str(), "hello\r\n");
    ASSERT_TRUE(cap.calls == 1);
    cap = Capture();
    std::string longLine(1000, 'L');
    textout::println(sink, &cap, longLine.c_str());
    ASSERT_TRUE(cap.text == longLine + "\r\n");
    ASSERT_TRUE(cap.calls == 1);

    PASS();
}

void test_serial_cli_dual_transport() {
    TEST("SerialCli dual-transport isolation, BLE command routing, and broadcast");

    GpsManager gps;
    Calibration cal;
    GpsSimulator sim;
    RoverLogManager mgr;
    BleSerialManager ble;
    SerialCli cli(gps, cal, sim, &mgr, &ble);

    cli.begin();
    ble.setConnected(true);
    ble.setSubscribed(true);

    // 1. Verify BLE execution of 'status'
    ble.clearTxBuffer();
    ble.simulateRx("status\r\n", 8);
    ASSERT_TRUE(cli.getActiveSource() == CLI_SOURCE_BLE);
    ASSERT_TRUE(ble.getTxBuffer().find("GNSS Receiver Stream Diagnosis") != std::string::npos);

    // 1b. Verify bare Enter over BLE emits prompt
    ble.clearTxBuffer();
    ble.simulateRx("\r\n", 2);
    ASSERT_STR_EQ(ble.getTxBuffer().c_str(), "> ");

    // 2. Verify independent line buffering: partial keystrokes on BLE and USB do not collide
    ble.clearTxBuffer();
    cli.handleBleInput("ro", 2); // Partial command on BLE
    // Meanwhile, execute a command from USB directly
    std::string usbOutput;
    cli.setOutputHandler([](const char *s, void *ctx) {
        static_cast<std::string*>(ctx)->append(s);
    }, &usbOutput);
    cli.executeCommand("cal", 0, CLI_SOURCE_USB);
    ASSERT_TRUE(cli.getActiveSource() == CLI_SOURCE_USB);
    ASSERT_TRUE(usbOutput.find("Antenna Calibration Status") != std::string::npos);

    // Now complete the BLE command "ver status\r\n"
    cli.setOutputHandler(nullptr); // restore default output routing
    cli.handleBleInput("ver status\r\n", 12);
    ASSERT_TRUE(cli.getActiveSource() == CLI_SOURCE_BLE);
    ble.flushTx();
    ASSERT_TRUE(ble.getTxBuffer().find("Rover Transit Status") != std::string::npos);

    // 3. Verify broadcast reaches both USB and BLE
    ble.clearTxBuffer();
    std::string broadcastCapture;
    cli.setOutputHandler([](const char *s, void *ctx) {
        static_cast<std::string*>(ctx)->append(s);
    }, &broadcastCapture);
    cli.broadcastln("SYSTEM BOOT COMPLETED");
    ASSERT_TRUE(broadcastCapture.find("SYSTEM BOOT COMPLETED\r\n") != std::string::npos);
    ble.flushTx();
    ASSERT_TRUE(ble.getTxBuffer().find("SYSTEM BOOT COMPLETED\r\n") != std::string::npos);

    // 4. Verify 'disconnect' command terminates BLE connection
    cli.setOutputHandler(nullptr);
    ble.clearTxBuffer();
    cli.executeCommand("disconnect", 0, CLI_SOURCE_BLE);
    ble.update(1000);  // sends the reply, then waits briefly before dropping the link
    ASSERT_TRUE(ble.getTxBuffer().find("Disconnecting BLE connection...") != std::string::npos);
    ble.update(1200);
    ASSERT_TRUE(!ble.isConnected());

    // 5. Output handler replaces the USB console for replies too, while BLE still gets them
    ble.setConnected(true);
    ble.setSubscribed(true);
    ble.clearTxBuffer();
    std::string mirror;
    cli.setOutputHandler([](const char *s, void *ctx) {
        static_cast<std::string*>(ctx)->append(s);
    }, &mirror);
    ble.simulateRx("cal\r\n", 5);
    ASSERT_TRUE(ble.getTxBuffer().find("Antenna Calibration Status") != std::string::npos);
    ASSERT_TRUE(mirror.find("Antenna Calibration Status") != std::string::npos);
    cli.setOutputHandler(nullptr);

    PASS();
}

void test_app_controller_ble_integration() {
    TEST("AppController BLE lifecycle and UI connection state");

    Board board;
    DisplayUi display;
    InputManager input;
    GpsManager gps;
    Calibration cal;
    GpsSimulator sim;
    BleSerialManager ble;
    SerialCli cli(gps, cal, sim, nullptr, &ble);
    AppController app(board, display, input, gps, cal, sim, cli, nullptr, &ble);

    app.begin();
    ASSERT_TRUE(app.getBleManager() == &ble);

    // Verify initial disconnected state
    ASSERT_TRUE(!ble.isConnected());
    ASSERT_TRUE(!app.isBleConnected());

    // Connect BLE
    ble.setConnected(true);
    ASSERT_TRUE(ble.isConnected());
    ASSERT_TRUE(app.isBleConnected());

    // A BLE command makes BLE the reply target; a partial line is left pending
    ble.setSubscribed(true);
    ble.simulateRx("cal\r\nro", 7);
    ASSERT_TRUE(cli.getActiveSource() == CLI_SOURCE_BLE);

    // Disconnect BLE: replies go back to USB and the partial line is discarded
    ble.setConnected(false);
    ASSERT_TRUE(!ble.isConnected());
    ASSERT_TRUE(!app.isBleConnected());
    ASSERT_TRUE(cli.getActiveSource() == CLI_SOURCE_USB);

    ble.setConnected(true);
    ble.setSubscribed(true);
    ble.clearTxBuffer();
    ble.simulateRx("ver status\r\n", 12);  // would be "rover status" if "ro" had survived
    ASSERT_TRUE(ble.getTxBuffer().find("Unknown command: 'ver status'") != std::string::npos);

    PASS();
}

void test_voice_qso_parser() {
    TEST("VoiceQsoParser phonetics, homophones, band deduction, and QSO decoding");

    // 1. Punctuation stripping
    std::string s1 = VoiceQsoParser::stripPunctuation("log, k6mg, 10.");
    ASSERT_TRUE(s1.find(',') == std::string::npos);
    ASSERT_TRUE(s1.find('.') == std::string::npos);

    // Internal decimal points must be preserved
    std::string s2 = VoiceQsoParser::stripPunctuation("log k6mg 10368.1. w6op 5.7, 77.5!");
    ASSERT_TRUE(s2.find("10368.1") != std::string::npos);
    ASSERT_TRUE(s2.find("5.7") != std::string::npos);
    ASSERT_TRUE(s2.find("77.5") != std::string::npos);
    ASSERT_TRUE(s2.find('!') == std::string::npos);

    // 2. NATO phonetics and spoken numbers normalization
    ASSERT_STR_EQ(VoiceQsoParser::normalizeVoiceInput("kilo six mike golf").c_str(), "K6MG");
    ASSERT_STR_EQ(VoiceQsoParser::normalizeVoiceInput("kilo six mic golf").c_str(), "K6MG");
    ASSERT_STR_EQ(VoiceQsoParser::normalizeVoiceInput("kilo 6 mike golf").c_str(), "K6MG");
    ASSERT_STR_EQ(VoiceQsoParser::normalizeVoiceInput("kilo six mike golf stroke rover").c_str(), "K6MG/R");
    ASSERT_STR_EQ(VoiceQsoParser::normalizeVoiceInput("whiskey six oscar papa stroke rover").c_str(), "W6OP/R");
    ASSERT_STR_EQ(VoiceQsoParser::normalizeVoiceInput("w6op slash rover").c_str(), "W6OP/R");
    ASSERT_STR_EQ(VoiceQsoParser::normalizeVoiceInput("w6op rover").c_str(), "W6OP/R");
    ASSERT_STR_EQ(VoiceQsoParser::normalizeVoiceInput("w6op portable").c_str(), "W6OP/P");
    ASSERT_STR_EQ(VoiceQsoParser::normalizeVoiceInput("w6op slash portable").c_str(), "W6OP/P");
    ASSERT_STR_EQ(VoiceQsoParser::normalizeVoiceInput("kilo six echo mike echo").c_str(), "K6EME");
    ASSERT_STR_EQ(VoiceQsoParser::normalizeVoiceInput("zero won to three for five six seven ate niner").c_str(), "0123456789");
    ASSERT_STR_EQ(VoiceQsoParser::normalizeVoiceInput("one two too four eight nine").c_str(), "122489");

    // 3. Band and frequency deduction without requiring "GHz"
    std::string band, cabrillo, adif;
    uint32_t freq_khz = 0;

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("10", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "10 GHz");
    ASSERT_TRUE(freq_khz == 0);
    ASSERT_STR_EQ(cabrillo.c_str(), "10G");
    ASSERT_STR_EQ(adif.c_str(), "3cm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("24", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "24 GHz");
    ASSERT_TRUE(freq_khz == 0);
    ASSERT_STR_EQ(cabrillo.c_str(), "24G");
    ASSERT_STR_EQ(adif.c_str(), "1.2cm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("47", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "47 GHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "47G");
    ASSERT_STR_EQ(adif.c_str(), "6mm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("76", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "76 GHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "76G");
    ASSERT_STR_EQ(adif.c_str(), "4mm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("77.5", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "76 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("122", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "122 GHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "122G");
    ASSERT_STR_EQ(adif.c_str(), "2.5mm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("134", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "134 GHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "134G");
    ASSERT_STR_EQ(adif.c_str(), "2mm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("241", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "241 GHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "241G");
    ASSERT_STR_EQ(adif.c_str(), "1mm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("light", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "LIGHT");
    ASSERT_STR_EQ(cabrillo.c_str(), "LIGHT");
    ASSERT_STR_EQ(adif.c_str(), "submm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("laser", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "LIGHT");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("5.7", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "5.7 GHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "5.7G");
    ASSERT_STR_EQ(adif.c_str(), "6cm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("3.4", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "3.4 GHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "3.4G");
    ASSERT_STR_EQ(adif.c_str(), "9cm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("2.3", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "2.3 GHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "2.3G");
    ASSERT_STR_EQ(adif.c_str(), "13cm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("1.2", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "1.2 GHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "1.2G");
    ASSERT_STR_EQ(adif.c_str(), "23cm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("902", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "902 MHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "902");
    ASSERT_STR_EQ(adif.c_str(), "33cm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("432", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "432 MHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "432");
    ASSERT_STR_EQ(adif.c_str(), "70cm");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("222", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "222 MHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "222");
    ASSERT_STR_EQ(adif.c_str(), "1.25m");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("144", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "144 MHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "144");
    ASSERT_STR_EQ(adif.c_str(), "2m");

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("50", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "50 MHz");
    ASSERT_STR_EQ(cabrillo.c_str(), "50");
    ASSERT_STR_EQ(adif.c_str(), "6m");

    // Exact frequency mapping
    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("10368.1", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "10 GHz");
    ASSERT_TRUE(freq_khz == 10368100);

    ASSERT_TRUE(VoiceQsoParser::parseBandOrFreq("24192.100", band, freq_khz, cabrillo, adif));
    ASSERT_STR_EQ(band.c_str(), "24 GHz");
    ASSERT_TRUE(freq_khz == 24192100);

    // 4. Full QSO parser
    ParsedQso q;
    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6mg 10", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "K6MG");
    ASSERT_STR_EQ(q.band.c_str(), "10 GHz");
    ASSERT_TRUE(q.freq_khz == 0);

    // Flexible order (band first)
    ASSERT_TRUE(VoiceQsoParser::parseQso("log 24 k6mg", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "K6MG");
    ASSERT_STR_EQ(q.band.c_str(), "24 GHz");

    // Exact frequency in QSO
    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6mg 10368.1", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "K6MG");
    ASSERT_STR_EQ(q.band.c_str(), "10 GHz");
    ASSERT_TRUE(q.freq_khz == 10368100);

    // Default band (10 GHz) when no band provided
    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6mg", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "K6MG");
    ASSERT_STR_EQ(q.band.c_str(), "10 GHz");
    ASSERT_TRUE(q.freq_khz == 0);

    // Direct without "log" prefix
    ASSERT_TRUE(VoiceQsoParser::parseQso("k6mg", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "K6MG");
    ASSERT_STR_EQ(q.band.c_str(), "10 GHz");

    // Phonetic callsign + suffix + band
    ASSERT_TRUE(VoiceQsoParser::parseQso("log kilo six mike golf stroke rover 47", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "K6MG/R");
    ASSERT_STR_EQ(q.band.c_str(), "47 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseQso("log w6op / r 122", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "W6OP/R");
    ASSERT_STR_EQ(q.band.c_str(), "122 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseQso("log w6op portable 24", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "W6OP/P");
    ASSERT_STR_EQ(q.band.c_str(), "24 GHz");

    // Gboard & speech recognition glued token edge cases:
    // Speech engine separating callsign and attaching band to suffix (e.g. "k6 ml24" or "k6ml24")
    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6 ml24", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "K6ML");
    ASSERT_STR_EQ(q.band.c_str(), "24 GHz");

    // Other call areas: "k5 ml24", "k1 ml24", "w0 op10", "n7 mg47"
    ASSERT_TRUE(VoiceQsoParser::parseQso("log k5 ml24", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "K5ML");
    ASSERT_STR_EQ(q.band.c_str(), "24 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseQso("log k1 ml24", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "K1ML");
    ASSERT_STR_EQ(q.band.c_str(), "24 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseQso("log w0 op10", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "W0OP");
    ASSERT_STR_EQ(q.band.c_str(), "10 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseQso("log n7 mg47", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "N7MG");
    ASSERT_STR_EQ(q.band.c_str(), "47 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6ml24", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "K6ML");
    ASSERT_STR_EQ(q.band.c_str(), "24 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseQso("log w6 op10", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "W6OP");
    ASSERT_STR_EQ(q.band.c_str(), "10 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6 mg10368.1", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "K6MG");
    ASSERT_STR_EQ(q.band.c_str(), "10 GHz");
    ASSERT_TRUE(q.freq_khz == 10368100);

    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6ml/r24", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "K6ML/R");
    ASSERT_STR_EQ(q.band.c_str(), "24 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseQso("log af9s47.199 GHz", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "AF9S");
    ASSERT_STR_EQ(q.band.c_str(), "47 GHz");
    ASSERT_TRUE(q.freq_khz == 47199000);

    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6mg10.368 GHz", q));
    ASSERT_STR_EQ(q.callsign.c_str(), "K6MG");
    ASSERT_STR_EQ(q.band.c_str(), "10 GHz");
    ASSERT_TRUE(q.freq_khz == 10368000);

    // Invalid & incomplete inputs
    ASSERT_TRUE(!VoiceQsoParser::parseQso("log", q));
    ASSERT_STR_EQ(q.error_message.c_str(), "Missing callsign");

    ASSERT_TRUE(!VoiceQsoParser::parseQso("log 10", q));
    ASSERT_STR_EQ(q.error_message.c_str(), "Missing callsign");

    ASSERT_TRUE(!VoiceQsoParser::parseQso("", q));
    ASSERT_TRUE(!VoiceQsoParser::parseQso("log 12345 10", q)); // No letters
    ASSERT_TRUE(!VoiceQsoParser::parseQso("log ABCDEF 10", q)); // No digits
    ASSERT_TRUE(!VoiceQsoParser::parseQso("log af9s 47381.1", q)); // Out-of-band frequency must not glue onto callsign
    ASSERT_TRUE(q.error_message.find("frequency") != std::string::npos);
    ASSERT_TRUE(!VoiceQsoParser::parseQso("log N9 10", q));     // Too short

    PASS();
}

void test_voice_maidenhead_grid_parser() {
    TEST("VoiceQsoParser Maidenhead grid parsing (plain and NATO phonetics)");

    std::string grid;
    // Plain text
    ASSERT_TRUE(VoiceQsoParser::parseGrid("CM88qk", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM88qk");

    ASSERT_TRUE(VoiceQsoParser::parseGrid("cm88qk", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM88qk");

    ASSERT_TRUE(VoiceQsoParser::parseGrid("CM88", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM88");

    // NATO phonetics
    ASSERT_TRUE(VoiceQsoParser::parseGrid("charlie mike 88 quebec kilo", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM88qk");

    ASSERT_TRUE(VoiceQsoParser::parseGrid("charlie mike eight eight quebec kilo", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM88qk");

    ASSERT_TRUE(VoiceQsoParser::parseGrid("c m 8 8 q k", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM88qk");

    // Gboard voice dictation variants: compound digits, tens/teens, "beta" for B
    ASSERT_TRUE(VoiceQsoParser::parseGrid("Target Charlie Mike 87 alpha beta", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM87ab");

    ASSERT_TRUE(VoiceQsoParser::parseGrid("Target Charlie Mike eighty seven alpha beta", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM87ab");

    ASSERT_TRUE(VoiceQsoParser::parseGrid("Target Charlie Mike eighty-seven alpha beta", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM87ab");

    ASSERT_TRUE(VoiceQsoParser::parseGrid("Target Charlie Mike eighty alpha bravo", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM80ab");

    ASSERT_TRUE(VoiceQsoParser::parseGrid("target charlie mike twelve alpha beta", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM12ab");

    ASSERT_TRUE(VoiceQsoParser::parseGrid("target CM 87 ab", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM87ab");

    // With leading "target" keyword
    ASSERT_TRUE(VoiceQsoParser::parseGrid("target CM88qk", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM88qk");

    ASSERT_TRUE(VoiceQsoParser::parseGrid("target charlie mike 88 quebec kilo", grid));
    ASSERT_STR_EQ(grid.c_str(), "CM88qk");

    // Invalid grids
    ASSERT_TRUE(!VoiceQsoParser::parseGrid("ZZ99", grid)); // Out of bounds field
    ASSERT_TRUE(!VoiceQsoParser::parseGrid("foo", grid));
    ASSERT_TRUE(!VoiceQsoParser::parseGrid("1234", grid));
    ASSERT_TRUE(!VoiceQsoParser::parseGrid("", grid));

    PASS();
}

void test_qso_entry_and_log_manager() {
    TEST("QsoEntry struct packing, QsoLogManager ring buffer, delete-by-index, and NVS");

    // Struct packing validation
    ASSERT_TRUE(sizeof(QsoEntry) == 62);

    QsoEntry q1(1789853640, "K6MG/R", "10 GHz", 10368100, "CM87wa", "CM88qk", 118.2f, 342.3f);
    ASSERT_TRUE(q1.timestamp == 1789853640);
    ASSERT_STR_EQ(q1.callsign, "K6MG/R");
    ASSERT_STR_EQ(q1.band, "10 GHz");
    ASSERT_TRUE(q1.freq_khz == 10368100);
    ASSERT_STR_EQ(q1.my_grid, "CM87wa");
    ASSERT_STR_EQ(q1.his_grid, "CM88qk");
    ASSERT_NEAR(q1.distance_km, 118.2f, 0.01f);
    ASSERT_NEAR(q1.bearing_deg, 342.3f, 0.01f);

    QsoEntry q1_copy = q1;
    ASSERT_TRUE(q1 == q1_copy);
    q1_copy.distance_km += 1.0f;
    ASSERT_TRUE(q1 != q1_copy);

    // QsoLogManager basic stack operations
    QsoLogManager::resetHostStorage();
    QsoLogManager mgr;
    mgr.begin();
    ASSERT_TRUE(mgr.isEmpty());
    ASSERT_TRUE(mgr.getQsoCount() == 0);
    ASSERT_TRUE(mgr.getMaxQsos() == 200);
    ASSERT_TRUE(QsoLogManager::clampMaxQsos(5000) == 1000);
    ASSERT_TRUE(QsoLogManager::clampMaxQsos(5) == 10);

    QsoEntry q2(1789853700, "W6OP/R", "24 GHz", 24192100, "CM87wa", "CM88qk", 118.2f, 342.3f);
    QsoEntry q3(1789853760, "K6EME", "47 GHz", 47088100, "CM87wa", "CM97aa", 85.5f, 85.0f);

    mgr.appendQso(q1);
    mgr.appendQso(q2);
    mgr.appendQso(q3);
    ASSERT_TRUE(mgr.getQsoCount() == 3);
    ASSERT_TRUE(!mgr.isEmpty());

    QsoEntry lastQ;
    ASSERT_TRUE(mgr.getLastQso(lastQ));
    ASSERT_STR_EQ(lastQ.callsign, "K6EME");

    // 1-based delete by index with re-indexing: delete #2 (W6OP/R)
    ASSERT_TRUE(mgr.deleteQsoByIndex(2));
    ASSERT_TRUE(mgr.getQsoCount() == 2);

    // Verify re-indexing: index 0 is K6MG/R, index 1 is now K6EME
    const QsoEntry *e0 = mgr.getQso(0);
    const QsoEntry *e1 = mgr.getQso(1);
    ASSERT_TRUE(e0 != nullptr);
    ASSERT_TRUE(e1 != nullptr);
    ASSERT_STR_EQ(e0->callsign, "K6MG/R");
    ASSERT_STR_EQ(e1->callsign, "K6EME");

    // Invalid delete indices
    ASSERT_TRUE(!mgr.deleteQsoByIndex(0));
    ASSERT_TRUE(!mgr.deleteQsoByIndex(3));

    // Undo (popLastQso): removes K6EME
    ASSERT_TRUE(mgr.popLastQso());
    ASSERT_TRUE(mgr.getQsoCount() == 1);
    ASSERT_STR_EQ(mgr.getQso(0)->callsign, "K6MG/R");

    // Persistence across manager instances
    QsoLogManager mgr2;
    mgr2.begin();
    ASSERT_TRUE(mgr2.getQsoCount() == 1);
    ASSERT_STR_EQ(mgr2.getQso(0)->callsign, "K6MG/R");

    // Clear log
    mgr2.clearLog();
    ASSERT_TRUE(mgr2.isEmpty());
    ASSERT_TRUE(mgr2.getQsoCount() == 0);

    // Re-check persistence after clear
    QsoLogManager mgr3;
    mgr3.begin();
    ASSERT_TRUE(mgr3.isEmpty());

    // Capacity clamping and FIFO rollover
    mgr3.setMaxQsos(10);
    ASSERT_TRUE(mgr3.getMaxQsos() == 10);
    for (int i = 0; i < 15; ++i) {
        char cbuf[12];
        snprintf(cbuf, sizeof(cbuf), "W%dAW", i);
        QsoEntry q(1000 + i, cbuf, "10 GHz", 10368100, "CM87wa", "CM88qk", 10.0f + i, 100.0f);
        mgr3.appendQso(q);
    }
    ASSERT_TRUE(mgr3.getQsoCount() == 10);
    // Oldest entries 0..4 discarded; first entry should be W5AW, last W14AW
    ASSERT_STR_EQ(mgr3.getQso(0)->callsign, "W5AW");
    ASSERT_STR_EQ(mgr3.getQso(9)->callsign, "W14AW");

    PASS();
}

void test_qso_export_formatters() {
    TEST("QsoLogManager Cabrillo, ADIF, CSV, and contest statistics formatters");

    QsoLogManager::resetHostStorage();
    QsoLogManager mgr;
    mgr.begin();

    QsoEntry q1(1789853640, "K6MG/R", "10 GHz", 10368100, "CM87wa", "CM88qk", 118.2f, 342.3f);
    QsoEntry q2(1789853700, "W6OP/R", "24 GHz", 24192100, "CM87wa", "CM88qk", 118.2f, 342.3f);
    QsoEntry q3(1789853760, "K6EME", "10 GHz", 10368100, "CM87wa", "CM97aa", 85.5f, 85.0f);

    mgr.appendQso(q1);
    mgr.appendQso(q2);
    mgr.appendQso(q3);

    // 1. Cabrillo 3.0 export
    std::string cab = mgr.formatCabrillo("W6YX");
    ASSERT_TRUE(cab.find("START-OF-LOG: 3.0") != std::string::npos);
    ASSERT_TRUE(cab.find("CONTEST: ARRL-10-GHZ") != std::string::npos);
    ASSERT_TRUE(cab.find("CALLSIGN: W6YX") != std::string::npos);
    ASSERT_TRUE(cab.find("10G   PH") != std::string::npos);
    ASSERT_TRUE(cab.find("24G   PH") != std::string::npos);
    ASSERT_TRUE(cab.find("K6MG/R") != std::string::npos);
    ASSERT_TRUE(cab.find("W6OP/R") != std::string::npos);
    ASSERT_TRUE(cab.find("K6EME") != std::string::npos);
    ASSERT_TRUE(cab.find("END-OF-LOG:") != std::string::npos);

    // 2. ADIF export
    std::string adif = mgr.formatAdif();
    ASSERT_TRUE(adif.find("ADIF Export from GNSS Compass") != std::string::npos);
    ASSERT_TRUE(adif.find("<ADIF_VER:5>3.1.4") != std::string::npos);
    ASSERT_TRUE(adif.find("<EOH>") != std::string::npos);
    ASSERT_TRUE(adif.find("<CALL:6>K6MG/R") != std::string::npos);
    ASSERT_TRUE(adif.find("<BAND:3>3cm") != std::string::npos);
    ASSERT_TRUE(adif.find("<FREQ:9>10368.100") != std::string::npos);
    ASSERT_TRUE(adif.find("<BAND:5>1.2cm") != std::string::npos);
    ASSERT_TRUE(adif.find("<FREQ:9>24192.100") != std::string::npos);
    ASSERT_TRUE(adif.find("<MODE:3>SSB") != std::string::npos);
    ASSERT_TRUE(adif.find("<MY_GRIDSQUARE:6>CM87wa") != std::string::npos);
    ASSERT_TRUE(adif.find("<GRIDSQUARE:6>CM88qk") != std::string::npos);
    ASSERT_TRUE(adif.find("<DISTANCE:5>118.2") != std::string::npos);
    ASSERT_TRUE(adif.find("<EOR>") != std::string::npos);

    // 3. CSV export
    std::string csv = mgr.formatCsv();
    ASSERT_TRUE(csv.find("Timestamp,Date,Time,Callsign,Band,Frequency_kHz,MyGrid,HisGrid,Distance_km,Bearing_deg") != std::string::npos);
    ASSERT_TRUE(csv.find("K6MG/R,10 GHz,10368100,CM87wa,CM88qk,118.2,342.3") != std::string::npos);
    ASSERT_TRUE(csv.find("W6OP/R,24 GHz,24192100,CM87wa,CM88qk,118.2,342.3") != std::string::npos);

    // 4. Contest statistics calculation
    std::string stats = mgr.formatStats();
    ASSERT_TRUE(stats.find("Contest QSO Statistics") != std::string::npos);
    ASSERT_TRUE(stats.find("Total QSOs:        3") != std::string::npos);
    ASSERT_TRUE(stats.find("Unique Callsigns:  3") != std::string::npos);
    ASSERT_TRUE(stats.find("Unique Grids:      2") != std::string::npos);
    ASSERT_TRUE(stats.find("Total Distance:    321.9 km") != std::string::npos);
    ASSERT_TRUE(stats.find("Average Distance:  107.3 km") != std::string::npos);
    ASSERT_TRUE(stats.find("Best DX:           118.2 km") != std::string::npos);
    ASSERT_TRUE(stats.find("10 GHz") != std::string::npos);
    ASSERT_TRUE(stats.find("24 GHz") != std::string::npos);

    // 5. List / table formatting
    std::string listStr = mgr.formatList();
    ASSERT_TRUE(listStr.find("K6MG/R") != std::string::npos);
    ASSERT_TRUE(listStr.find("10368.100 MHz") != std::string::npos);
    ASSERT_TRUE(listStr.find("W6OP/R") != std::string::npos);

    // 6. Test 8-digit precision Maidenhead grid (e.g. CM87wa92 from high-precision GNSS)
    QsoEntry q8(1789853820, "W6YX", "47 GHz", 47088100, "CM87wa92", "CM88qk", 118.2f, 342.3f);
    mgr.appendQso(q8);

    // Cabrillo reduces 8-char to 6-char
    std::string cab8 = mgr.formatCabrillo("W6YX");
    ASSERT_TRUE(cab8.find("W6YX       CM87wa") != std::string::npos);
    ASSERT_TRUE(cab8.find("CM87wa92") == std::string::npos); // Ensure 8-digit is reduced for Cabrillo

    // ADIF preserves full 8-digit precision in MY_GRIDSQUARE
    std::string adif8 = mgr.formatAdif();
    ASSERT_TRUE(adif8.find("<MY_GRIDSQUARE:8>CM87wa92") != std::string::npos);

    // CSV preserves full 8-digit precision
    std::string csv8 = mgr.formatCsv();
    ASSERT_TRUE(csv8.find("CM87wa92,CM88qk") != std::string::npos);

    // List table displays full 8-digit grid
    std::string list8 = mgr.formatList();
    ASSERT_TRUE(list8.find("CM87wa92") != std::string::npos);

    // 7. Test 10- and 12-digit precision Maidenhead grids
    QsoEntry q10(1789853880, "K6MG", "10 GHz", 10368100, "CM97ak23jf", "CM97bl59ln", 12.2f, 51.8f);
    QsoEntry q12(1789853940, "W6OP", "24 GHz", 24192100, "CM97ak23jf47", "CM97bl59ln89", 12.2f, 51.8f);
    mgr.appendQso(q10);
    mgr.appendQso(q12);

    // Cabrillo stays strictly 6-char for ARRL contest rules
    std::string cab10 = mgr.formatCabrillo("W6YX");
    ASSERT_TRUE(cab10.find("CM97ak K6MG       CM97bl") != std::string::npos);
    ASSERT_TRUE(cab10.find("CM97ak23") == std::string::npos);
    ASSERT_TRUE(cab10.find("CM97bl59") == std::string::npos);

    // ADIF 3.1.4 splits >8 chars into MY_GRIDSQUARE_EXT and GRIDSQUARE_EXT
    std::string adif10 = mgr.formatAdif();
    ASSERT_TRUE(adif10.find("<MY_GRIDSQUARE:8>CM97ak23 <MY_GRIDSQUARE_EXT:2>jf") != std::string::npos);
    ASSERT_TRUE(adif10.find("<GRIDSQUARE:8>CM97bl59 <GRIDSQUARE_EXT:2>ln") != std::string::npos);
    ASSERT_TRUE(adif10.find("<MY_GRIDSQUARE:8>CM97ak23 <MY_GRIDSQUARE_EXT:4>jf47") != std::string::npos);
    ASSERT_TRUE(adif10.find("<GRIDSQUARE:8>CM97bl59 <GRIDSQUARE_EXT:4>ln89") != std::string::npos);

    // CSV and list preserve all 10 and 12 characters
    std::string csv10 = mgr.formatCsv();
    ASSERT_TRUE(csv10.find("CM97ak23jf,CM97bl59ln") != std::string::npos);
    ASSERT_TRUE(csv10.find("CM97ak23jf47,CM97bl59ln89") != std::string::npos);
    std::string list10 = mgr.formatList();
    ASSERT_TRUE(list10.find("CM97ak23jf") != std::string::npos);
    ASSERT_TRUE(list10.find("CM97bl59ln89") != std::string::npos);

    // Verify exact pipe-column alignment between header, band-only row, and frequency row
    QsoEntry qNoFreq(1789853890, "AF9S", "10 GHz", 0, "CM97AK23LM", "CM97bl59jw", 12.2f, 51.3f);
    std::string hdr = QsoLogManager::formatListHeader();
    size_t hLineStart = hdr.find('\n') + 1;
    size_t hLineEnd = hdr.find('\r', hLineStart);
    std::string hCols = hdr.substr(hLineStart, hLineEnd - hLineStart);
    std::string rNoFreq = QsoLogManager::formatListRow(1, qNoFreq);
    std::string rWithFreq = QsoLogManager::formatListRow(2, q10);
    ASSERT_TRUE(hLineStart - 2 == hCols.size()); // "====" border matches header width
    for (size_t pos = 0; pos < hCols.size(); ++pos) {
        if (hCols[pos] == '|') {
            ASSERT_TRUE(rNoFreq[pos] == '|');
            ASSERT_TRUE(rWithFreq[pos] == '|');
        }
    }

    PASS();
}

void test_serial_cli_target_command() {
    TEST("SerialCli 'target <grid>' command parsing, phonetics, and AppController sync");

    GpsManager gps;
    Calibration cal;
    GpsSimulator sim;
    SerialCli cli(gps, cal, sim);
    cli.begin();

    std::string cliOutput;
    cli.setOutputHandler([](const char *str, void *ctx) {
        auto *out = static_cast<std::string*>(ctx);
        if (out && str) out->append(str);
    }, &cliOutput);

    // Fallback context: my current grid
    cli.setCurrentGrid("CM87wa");

    // 1. Plain grid target command
    cliOutput.clear();
    cli.executeCommand("target CM88qk");
    ASSERT_TRUE(cliOutput.find("[TARGET] Target set to CM88qk") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Bearing:") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Distance:") != std::string::npos);

    // 2. Phonetic grid target command
    cliOutput.clear();
    cli.executeCommand("target charlie mike 88 quebec kilo");
    ASSERT_TRUE(cliOutput.find("[TARGET] Target set to CM88qk") != std::string::npos);

    // 3. Spoken numbers in phonetic grid
    cliOutput.clear();
    cli.executeCommand("target charlie mike eight eight quebec kilo");
    ASSERT_TRUE(cliOutput.find("[TARGET] Target set to CM88qk") != std::string::npos);

    // 3b. Gboard voice dictation with "beta" and "87"
    cliOutput.clear();
    cli.executeCommand("target Charlie Mike 87 alpha beta");
    ASSERT_TRUE(cliOutput.find("[TARGET] Target set to CM87ab") != std::string::npos);

    // 4. Error handling: missing grid
    cliOutput.clear();
    cli.executeCommand("target");
    ASSERT_TRUE(cliOutput.find("[TARGET ERROR] Missing grid square") != std::string::npos);

    // 5. Error handling: invalid grid
    cliOutput.clear();
    cli.executeCommand("target invalidgrid");
    ASSERT_TRUE(cliOutput.find("[TARGET ERROR] Invalid Maidenhead grid") != std::string::npos);

    // 6. Full AppController integration
    Board board;
    DisplayUi display;
    InputManager input;
    RoverLogManager roverLog;
    AppController app(board, display, input, gps, cal, sim, cli, &roverLog);
    app.begin();

    // Set my location to CM87wa
    app.setMyGrid("CM87wa");
    cli.executeCommand("target CM88qk");
    ASSERT_STR_EQ(app.getTargetGrid(), "CM88qk");
    ASSERT_TRUE(app.getDistance() > 100000.0); // ~118 km
    ASSERT_TRUE(app.getBearing() > 300.0 && app.getBearing() < 360.0);

    // Update target grid with phonetics through CLI
    cli.executeCommand("target charlie mike eight eight quebec kilo");
    ASSERT_STR_EQ(app.getTargetGrid(), "CM88qk");

    // 7. Rover Mode natural exit: target command acts as remote alternative to tap-turnbezel
    roverLog.clearHistory();
    GeoPoint startPos(37.8816, -121.9142, true);
    app.setCurrentPosition(startPos);
    UserEvent evTapMyGrid;
    evTapMyGrid.type = UserEventType::TouchLocalGrid;
    app.handleUserEvent(evTapMyGrid, 1000); // Engage Rover Mode
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 1); // Stop 1 = origin

    // Simulate driving 25 km
    GeoPoint pos25km = GpsSimulator::calculateRoverDisplacement(app.getOriginPoint(), 25.0, 45.0);
    app.setCurrentPosition(pos25km);
    app.update(2000);
    ASSERT_TRUE(app.isRoverMode());

    // Operator speaks remote target command
    cli.executeCommand("target CM97aa", 2500);
    ASSERT_TRUE(!app.isRoverMode()); // Dropped out of Rover Mode cleanly!
    ASSERT_TRUE(app.getOperationalMode() == OperationalMode::Bearing);
    ASSERT_STR_EQ(app.getTargetGrid(), "CM97aa");
    ASSERT_TRUE(app.getRoverLogManager().getStopCount() == 2); // Stop 2 committed!
    const RoverStop *stop2 = app.getRoverLogManager().getStop(1);
    ASSERT_TRUE(stop2 != nullptr);
    ASSERT_NEAR(stop2->displacement_km, 25.0f, 0.2f);
    ASSERT_TRUE(stop2->qualified_16km);

    PASS();
}

void test_qso_card_formatters_and_modal_state() {
    TEST("QsoCard formatters, button hit testing, active card state, and timeout");

    // 1. Static text formatters
    char buf[64];
    QsoCard::formatHeader(0, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "*** QSO LOGGED ***");

    QsoCard::formatHeader(15, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "*** QSO LOGGED #15 ***");

    QsoCard::formatCallsign("K6MG/R", buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "K6MG/R");

    QsoCard::formatCallsign(nullptr, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "");

    QsoCard::formatBandFreq("10 GHz", 10368100, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "10 GHz (10368.100 MHz)");

    QsoCard::formatBandFreq("LIGHT", 0, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "LIGHT");

    QsoCard::formatBandFreq(nullptr, 0, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "10 GHz");

    QsoCard::formatGrids("CM87wa", "CM88qk", buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "CM87wa -> CM88qk");

    QsoCard::formatGrids(nullptr, nullptr, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "------ -> ------");

    QsoCard::formatDistanceBearing(118.2f, 342.3f, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "118.2 km @ 342 deg");

    QsoCard::formatTime(1789853640, buf, sizeof(buf)); // 21:34:00 UTC
    ASSERT_STR_EQ(buf, "Time: 21:34 UTC");

    QsoCard::formatTime(0, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "Time: --:-- UTC");

    // 2. Button hit-testing
    ASSERT_TRUE(QsoCard::isOkButtonTouched(240, 350));
    ASSERT_TRUE(QsoCard::isOkButtonTouched(150, 330));
    ASSERT_TRUE(!QsoCard::isOkButtonTouched(10, 10));
    ASSERT_TRUE(!QsoCard::isOkButtonTouched(400, 400));

    // 3. Active card state & default 5s auto-dismiss timer
    QsoCard card;
    ASSERT_TRUE(!card.isVisible());

    QsoEntry q(1789853640, "K6MG", "10 GHz", 10368100, "CM87wa", "CM88qk", 118.2f, 342.0f);
    card.show(q, 1, 1000);
    ASSERT_TRUE(card.isVisible());
    ASSERT_TRUE(card.getOpenedMs() == 1000);
    ASSERT_TRUE(card.getActiveQsoIndex() == 1);
    ASSERT_STR_EQ(card.getActiveQso().callsign, "K6MG");

    // Check timeout before 5 seconds
    ASSERT_TRUE(!card.checkTimeout(4000));
    ASSERT_TRUE(card.isVisible());
    ASSERT_TRUE(!card.checkTimeout(5999));
    ASSERT_TRUE(card.isVisible());

    // Check timeout at 5 seconds
    ASSERT_TRUE(card.checkTimeout(6000));
    ASSERT_TRUE(!card.isVisible());

    // Check custom 10-second timeout
    card.show(q, 1, 1000);
    ASSERT_TRUE(!card.checkTimeout(6000, 10000));
    ASSERT_TRUE(card.isVisible());
    ASSERT_TRUE(card.checkTimeout(11000, 10000));
    ASSERT_TRUE(!card.isVisible());

    // Explicit dismiss
    card.show(q, 2, 20000);
    ASSERT_TRUE(card.isVisible());
    card.dismiss();
    ASSERT_TRUE(!card.isVisible());

    PASS();
}

void test_app_controller_qso_card_interaction() {
    TEST("AppController QSO card UI mode, configurable auto-dismiss (default 5s), and touch/encoder dismiss");

    Board board;
    DisplayUi display;
    InputManager input;
    GpsManager gps;
    Calibration cal;
    GpsSimulator sim;
    RoverLogManager roverLog;
    QsoLogManager qsoLog;
    SerialCli cli(gps, cal, sim, &roverLog, nullptr, &qsoLog);
    AppController app(board, display, input, gps, cal, sim, cli, &roverLog, nullptr, &qsoLog);
    app.begin();

    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);

    QsoEntry q(1789853640, "K6MG", "10 GHz", 10368100, "CM87wa", "CM88qk", 118.2f, 342.0f);

    // 1. Show card -> enters UiMode::QsoCard
    app.showQsoCard(q, 1, 1000);
    ASSERT_TRUE(app.getUiMode() == UiMode::QsoCard);
    ASSERT_TRUE(display.getQsoCard().isVisible());
    ASSERT_TRUE(app.getQsoCardOpenedMs() == 1000);
    ASSERT_TRUE(display.getQsoCard().getTimeoutSec() == DEFAULT_QSO_CARD_TIMEOUT_S);
    char okLbl[24];
    QsoCard::formatOkButtonLabel(display.getQsoCard().getTimeoutSec(), okLbl, sizeof(okLbl));
    ASSERT_STR_EQ(okLbl, "OK (Auto 5s)");

    // 2. Default 5-second non-blocking auto-dismiss
    app.update(5000);
    ASSERT_TRUE(app.getUiMode() == UiMode::QsoCard);
    ASSERT_TRUE(display.getQsoCard().isVisible());

    app.update(6000);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(!display.getQsoCard().isVisible());

    // 2b. Configurable 10-second auto-dismiss via QsoLogManager
    qsoLog.setCardTimeoutSec(10);
    app.showQsoCard(q, 1, 7000);
    ASSERT_TRUE(display.getQsoCard().getTimeoutSec() == 10);
    QsoCard::formatOkButtonLabel(display.getQsoCard().getTimeoutSec(), okLbl, sizeof(okLbl));
    ASSERT_STR_EQ(okLbl, "OK (Auto 10s)");
    app.update(12000); // 5s elapsed: still visible
    ASSERT_TRUE(app.getUiMode() == UiMode::QsoCard);
    app.update(17000); // 10s elapsed: dismissed
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    qsoLog.setCardTimeoutSec(DEFAULT_QSO_CARD_TIMEOUT_S);

    // 3. Manual dismiss via screen touch [ OK ] button
    app.showQsoCard(q, 2, 20000);
    ASSERT_TRUE(app.getUiMode() == UiMode::QsoCard);

    input.injectTouch(true, 240, 350, 20500);
    input.injectTouch(false, 240, 350, 20600);
    app.update(20650);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(!display.getQsoCard().isVisible());

    // 4. Manual dismiss via screen tap anywhere
    app.showQsoCard(q, 3, 30000);
    ASSERT_TRUE(app.getUiMode() == UiMode::QsoCard);

    input.injectTouch(true, 100, 100, 30100);
    input.injectTouch(false, 100, 100, 30200);
    app.update(30250);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(!display.getQsoCard().isVisible());

    // 5. Manual dismiss via rotary encoder push (bezel press)
    app.showQsoCard(q, 4, 40000);
    ASSERT_TRUE(app.getUiMode() == UiMode::QsoCard);

    input.injectEncoderButton(true);
    app.update(40100);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(!display.getQsoCard().isVisible());

    // 6. Manual dismiss via rotary knob rotation
    app.showQsoCard(q, 5, 50000);
    ASSERT_TRUE(app.getUiMode() == UiMode::QsoCard);

    input.injectEncoderStep(+1);
    app.update(50100);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(!display.getQsoCard().isVisible());

    PASS();
}

void test_serial_cli_log_commands() {
    TEST("SerialCli 'log' commands: log, undo, delete, clear, list, stats, export, default, max");

    QsoLogManager::resetHostStorage();
    GpsManager gps;
    Calibration cal;
    GpsSimulator sim;
    RoverLogManager roverLog;
    QsoLogManager qsoLog;
    SerialCli cli(gps, cal, sim, &roverLog, nullptr, &qsoLog);
    cli.begin();
    qsoLog.begin();

    std::string cliOutput;
    cli.setOutputHandler([](const char *str, void *ctx) {
        auto *out = static_cast<std::string*>(ctx);
        if (out && str) out->append(str);
    }, &cliOutput);

    // Setup active GPS location & target context
    cli.setCurrentGrid("CM87wa");
    cli.setTargetGrid("CM88qk");
    gps.setTime(21, 34);
    gps.setEpochTime(1789853640);

    // Track QSO logged pop-up callback
    bool qsoCardTriggered = false;
    cli.setQsoLoggedCallback([](const QsoEntry & /* entry */, size_t /* qsoIndex */, unsigned long /* nowMs */, void *ctx) {
        auto *flag = static_cast<bool*>(ctx);
        if (flag) *flag = true;
    }, &qsoCardTriggered);

    // 1. Direct-to-save fast path: log <call> <band>
    cliOutput.clear();
    qsoCardTriggered = false;
    cli.executeCommand("log k6mg 10", 1000);
    ASSERT_TRUE(qsoCardTriggered);
    ASSERT_TRUE(qsoLog.getQsoCount() == 1);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #1] K6MG | 10 GHz | 21:34z | CM87wa -> CM88qk (163.7 km @ 345 deg)") != std::string::npos);

    const QsoEntry *e1 = qsoLog.getQso(0);
    ASSERT_TRUE(e1 != nullptr);
    ASSERT_STR_EQ(e1->callsign, "K6MG");
    ASSERT_STR_EQ(e1->band, "10 GHz");
    ASSERT_TRUE(e1->freq_khz == 0);
    ASSERT_STR_EQ(e1->my_grid, "CM87wa");
    ASSERT_STR_EQ(e1->his_grid, "CM88qk");
    ASSERT_NEAR(e1->distance_km, 163.7f, 0.5f);
    ASSERT_NEAR(e1->bearing_deg, 345.0f, 1.0f);

    // 2. Band without "GHz": log <call> 24
    cliOutput.clear();
    cli.executeCommand("log w6op/r 24", 2000);
    ASSERT_TRUE(qsoLog.getQsoCount() == 2);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #2] W6OP/R | 24 GHz |") != std::string::npos);

    // 3. Exact frequency in digits: log <call> 10368.1
    cliOutput.clear();
    cli.executeCommand("log k6eme 10368.1", 3000);
    ASSERT_TRUE(qsoLog.getQsoCount() == 3);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #3] K6EME | 10 GHz (10368.100 MHz)") != std::string::npos);

    // 4. NATO phonetics dictation: log kilo six mike golf 47
    cliOutput.clear();
    cli.executeCommand("log kilo six mike golf 47", 4000);
    ASSERT_TRUE(qsoLog.getQsoCount() == 4);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #4] K6MG | 47 GHz |") != std::string::npos);

    // 5. Default band applied when band omitted: log n6jv
    cliOutput.clear();
    cli.executeCommand("log n6jv", 5000);
    ASSERT_TRUE(qsoLog.getQsoCount() == 5);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #5] N6JV | 10 GHz |") != std::string::npos);

    // 6. Incomplete input prompt and hotword "cancel"
    cliOutput.clear();
    cli.executeCommand("log", 6000);
    ASSERT_TRUE(cliOutput.find("[QSO] Callsign? (e.g. 'K6MG' or 'Kilo Six Mike Golf', or 'cancel')") != std::string::npos);
    ASSERT_TRUE(qsoLog.getQsoCount() == 5); // Nothing logged yet

    cliOutput.clear();
    cli.executeCommand("cancel", 6100);
    ASSERT_TRUE(cliOutput.find("[QSO] Cancelled.") != std::string::npos);
    ASSERT_TRUE(qsoLog.getQsoCount() == 5);

    // 7. Incomplete input prompt and successful resolution
    cliOutput.clear();
    cli.executeCommand("log", 7000);
    ASSERT_TRUE(cliOutput.find("[QSO] Callsign?") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("w6yx", 7100);
    ASSERT_TRUE(qsoLog.getQsoCount() == 6);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #6] W6YX | 10 GHz |") != std::string::npos);

    // 8. log undo
    cliOutput.clear();
    cli.executeCommand("log undo", 8000);
    ASSERT_TRUE(qsoLog.getQsoCount() == 5);
    ASSERT_TRUE(cliOutput.find("[QSO LOG] Removed last entry #6 (W6YX on 10 GHz). Log contains 5 contacts.") != std::string::npos);

    // 9. log delete <#> / log del <#>
    cliOutput.clear();
    cli.executeCommand("log delete 2", 9000); // Remove W6OP/R on 24 GHz
    ASSERT_TRUE(qsoLog.getQsoCount() == 4);
    ASSERT_TRUE(cliOutput.find("[QSO LOG] Deleted QSO #2 (W6OP/R on 24 GHz). Entries re-indexed (4 contacts remain).") != std::string::npos);

    // Out of bounds delete error handling
    cliOutput.clear();
    cli.executeCommand("log delete 99", 9100);
    ASSERT_TRUE(cliOutput.find("[QSO ERROR] Invalid QSO index '99'") != std::string::npos);
    ASSERT_TRUE(qsoLog.getQsoCount() == 4);

    // 10. log list / show / history
    cliOutput.clear();
    cli.executeCommand("log list", 10000);
    ASSERT_TRUE(cliOutput.find("K6MG") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("10368.100 MHz") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("47 GHz") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log show", 10100);
    ASSERT_TRUE(cliOutput.find("K6MG") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log history", 10200);
    ASSERT_TRUE(cliOutput.find("K6MG") != std::string::npos);

    // 11. log stats
    cliOutput.clear();
    cli.executeCommand("log stats", 11000);
    ASSERT_TRUE(cliOutput.find("Contest QSO Statistics") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Total QSOs:        4") != std::string::npos);

    // 12. log export <cabrillo|adif|csv>
    cliOutput.clear();
    cli.executeCommand("log export cabrillo", 12000);
    ASSERT_TRUE(cliOutput.find("START-OF-LOG: 3.0") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("10G   PH") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log export adif", 12100);
    ASSERT_TRUE(cliOutput.find("<ADIF_VER:5>3.1.4") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("<CALL:4>K6MG") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log export csv", 12200);
    ASSERT_TRUE(cliOutput.find("Timestamp,Date,Time,Callsign,Band") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("K6MG,10 GHz") != std::string::npos);

    // Invalid export format error handling
    cliOutput.clear();
    cli.executeCommand("log export json", 12300);
    ASSERT_TRUE(cliOutput.find("[QSO ERROR] Unknown export format 'json'") != std::string::npos);

    // 13. log default band <band>
    cliOutput.clear();
    cli.executeCommand("log default band 24", 13000);
    ASSERT_TRUE(cliOutput.find("[QSO LOG] Default band set to 24 GHz.") != std::string::npos);
    ASSERT_STR_EQ(qsoLog.getDefaultBand().c_str(), "24 GHz");

    // Next log without band uses new default
    cliOutput.clear();
    cli.executeCommand("log k6mg", 13100);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #5] K6MG | 24 GHz |") != std::string::npos);

    // Reset default band to 10 GHz
    cli.executeCommand("log default band 10 GHz", 13200);
    ASSERT_STR_EQ(qsoLog.getDefaultBand().c_str(), "10 GHz");

    // 14. log max <#>
    cliOutput.clear();
    cli.executeCommand("log max 500", 14000);
    ASSERT_TRUE(cliOutput.find("Maximum capacity set to 500 QSOs") != std::string::npos);
    ASSERT_TRUE(qsoLog.getMaxQsos() == 500);

    // 15. log clear: prompt, abort, and confirm
    cliOutput.clear();
    cli.executeCommand("log clear", 15000);
    ASSERT_TRUE(cliOutput.find("WARNING: This will permanently erase all contest QSO history!") != std::string::npos);
    ASSERT_TRUE(qsoLog.getQsoCount() == 5); // Intact

    cliOutput.clear();
    cli.executeCommand("no", 15100);
    ASSERT_TRUE(cliOutput.find("QSO clear aborted.") != std::string::npos);
    ASSERT_TRUE(qsoLog.getQsoCount() == 5);

    cliOutput.clear();
    cli.executeCommand("log clear", 15200);
    cli.executeCommand("yes", 15300);
    ASSERT_TRUE(cliOutput.find("Contest QSO log cleared (0 contacts).") != std::string::npos);
    ASSERT_TRUE(qsoLog.getQsoCount() == 0);

    // Direct clear confirm
    cli.executeCommand("log k6mg 10", 15400);
    ASSERT_TRUE(qsoLog.getQsoCount() == 1);
    cliOutput.clear();
    cli.executeCommand("log clear confirm", 15500);
    ASSERT_TRUE(cliOutput.find("Contest QSO log cleared (0 contacts).") != std::string::npos);
    ASSERT_TRUE(qsoLog.getQsoCount() == 0);

    // 16. Gboard speech-to-text punctuation resilience
    cliOutput.clear();
    cli.executeCommand("log!", 16000);
    ASSERT_TRUE(cliOutput.find("[QSO] Callsign?") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("k6mg 10368.1!", 16100);
    ASSERT_TRUE(qsoLog.getQsoCount() == 1);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #1] K6MG | 10 GHz (10368.100 MHz)") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log list!", 16200);
    ASSERT_TRUE(cliOutput.find("K6MG") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log stats?", 16300);
    ASSERT_TRUE(cliOutput.find("Contest QSO Statistics") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log export. cabrillo", 16400);
    ASSERT_TRUE(cliOutput.find("START-OF-LOG: 3.0") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("10G   PH") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log export. cabrillo!", 16450);
    ASSERT_TRUE(cliOutput.find("START-OF-LOG: 3.0") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log ?", 16500);
    ASSERT_TRUE(cliOutput.find("Contest QSO Logging Commands") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("?", 16550);
    ASSERT_TRUE(cliOutput.find("GNSS Compass Serial Commands") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log undo.", 16600);
    ASSERT_TRUE(qsoLog.getQsoCount() == 0);
    ASSERT_TRUE(cliOutput.find("Removed last entry #1") != std::string::npos);

    // Stray trailing "send" / "sent" from Gboard voice submission
    cliOutput.clear();
    cli.executeCommand("log k6mg send", 16700);
    ASSERT_TRUE(qsoLog.getQsoCount() == 1);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #1] K6MG") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log export. cabrillo. Send!", 16750);
    ASSERT_TRUE(cliOutput.find("START-OF-LOG: 3.0") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("10G   PH") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log list send.", 16800);
    ASSERT_TRUE(cliOutput.find("K6MG") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log undo send", 16850);
    ASSERT_TRUE(qsoLog.getQsoCount() == 0);

    cliOutput.clear();
    cli.executeCommand("log w6op sent", 16860);
    ASSERT_TRUE(qsoLog.getQsoCount() == 1);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #1] W6OP") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log list Sent.", 16870);
    ASSERT_TRUE(cliOutput.find("W6OP") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log undo sent", 16880);
    ASSERT_TRUE(qsoLog.getQsoCount() == 0);

    // Ensure "gps send" is not stripped
    cliOutput.clear();
    cli.executeCommand("gps send", 16900);
    ASSERT_TRUE(cliOutput.find("[GPS] Cannot send") != std::string::npos);

    // 17. log mycall [<call>|reset] & voice variants (my call, callsign)
    cliOutput.clear();
    cli.executeCommand("log mycall", 17000);
    ASSERT_TRUE(cliOutput.find("Current station callsign: N0CALL") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log my call whiskey six oscar papa stroke rover", 17100);
    ASSERT_TRUE(cliOutput.find("Station callsign set to W6OP/R") != std::string::npos);
    ASSERT_STR_EQ(qsoLog.getMyCall().c_str(), "W6OP/R");
    ASSERT_STR_EQ(QsoLogManager::getHostStorageMyCall().c_str(), "W6OP/R");

    // Also verify "log callsign" voice variant
    cliOutput.clear();
    cli.executeCommand("log callsign k6mg", 17150);
    ASSERT_TRUE(cliOutput.find("Station callsign set to K6MG") != std::string::npos);
    cli.executeCommand("log my callsign W6OP/R", 17175);
    ASSERT_STR_EQ(qsoLog.getMyCall().c_str(), "W6OP/R");

    // Verify Cabrillo export uses configured station callsign
    cli.executeCommand("log k6mg 10", 17200);
    cliOutput.clear();
    cli.executeCommand("log export cabrillo", 17300);
    ASSERT_TRUE(cliOutput.find("CALLSIGN: W6OP/R") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("W6OP/R") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("N0CALL") == std::string::npos);

    // Verify NVS reload restores station callsign
    QsoLogManager reloadedLog;
    reloadedLog.begin();
    ASSERT_STR_EQ(reloadedLog.getMyCall().c_str(), "W6OP/R");

    // Reset station callsign
    cliOutput.clear();
    cli.executeCommand("log mycall reset", 17400);
    ASSERT_TRUE(cliOutput.find("Station callsign reset to N0CALL") != std::string::npos);
    ASSERT_STR_EQ(qsoLog.getMyCall().c_str(), "N0CALL");

    // 18. log timeout [<sec>|reset]
    cliOutput.clear();
    cli.executeCommand("log timeout", 17500);
    ASSERT_TRUE(cliOutput.find("Current pop-up card timeout: 5 s") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log timeout 10", 17550);
    ASSERT_TRUE(cliOutput.find("Pop-up card timeout set to 10 s") != std::string::npos);
    ASSERT_TRUE(qsoLog.getCardTimeoutSec() == 10);
    ASSERT_TRUE(qsoLog.getCardTimeoutMs() == 10000);
    ASSERT_TRUE(QsoLogManager::getHostStorageCardTimeoutSec() == 10);

    // Verify NVS reload restores card timeout
    QsoLogManager reloadedTimeoutLog;
    reloadedTimeoutLog.begin();
    ASSERT_TRUE(reloadedTimeoutLog.getCardTimeoutSec() == 10);

    // Clamping upper bound
    cliOutput.clear();
    cli.executeCommand("log timeout 120", 17600);
    ASSERT_TRUE(cliOutput.find("Pop-up card timeout set to 60 s") != std::string::npos);
    ASSERT_TRUE(qsoLog.getCardTimeoutSec() == 60);

    // Invalid input
    cliOutput.clear();
    cli.executeCommand("log timeout abc", 17650);
    ASSERT_TRUE(cliOutput.find("[QSO ERROR] Invalid timeout") != std::string::npos);

    // Reset back to default 5s
    cliOutput.clear();
    cli.executeCommand("log timeout reset", 17700);
    ASSERT_TRUE(cliOutput.find("Pop-up card timeout reset to 5 s") != std::string::npos);
    ASSERT_TRUE(qsoLog.getCardTimeoutSec() == 5);

    // Gboard voice split: "log time out" and "log time out 10"
    cliOutput.clear();
    cli.executeCommand("log time out", 17750);
    ASSERT_TRUE(cliOutput.find("Current pop-up card timeout: 5 s") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("log time out 10", 17800);
    ASSERT_TRUE(cliOutput.find("Pop-up card timeout set to 10 s") != std::string::npos);
    ASSERT_TRUE(qsoLog.getCardTimeoutSec() == 10);

    cli.executeCommand("log time out reset", 17850);
    ASSERT_TRUE(qsoLog.getCardTimeoutSec() == 5);

    PASS();
}

void test_voice_logging_contest_session_e2e() {
    TEST("End-to-End multi-band contest voice logging session simulation");

    QsoLogManager::resetHostStorage();
    Board board;
    DisplayUi display;
    InputManager input;
    GpsManager gps;
    Calibration cal;
    GpsSimulator sim;
    RoverLogManager roverLog;
    QsoLogManager qsoLog;
    SerialCli cli(gps, cal, sim, &roverLog, nullptr, &qsoLog);
    AppController app(board, display, input, gps, cal, sim, cli, &roverLog, nullptr, &qsoLog);
    app.begin();

    std::string cliOutput;
    cli.setOutputHandler([](const char *str, void *ctx) {
        auto *out = static_cast<std::string*>(ctx);
        if (out && str) out->append(str);
    }, &cliOutput);

    // Operator deploys to Mt. Diablo (CM87wa)
    app.setMyGrid("CM87wa");
    gps.setTime(18, 0);
    gps.setEpochTime(1789840800);

    // 1. Operator sets remote target grid: CM88qk
    cliOutput.clear();
    cli.executeCommand("target charlie mike 88 quebec kilo", 1000);
    ASSERT_STR_EQ(app.getTargetGrid(), "CM88qk");
    ASSERT_TRUE(cliOutput.find("[TARGET] Target set to CM88qk") != std::string::npos);

    // 2. QSO 1: 10 GHz contact with K6MG/R
    cliOutput.clear();
    cli.executeCommand("log k6mg/r 10", 2000);
    app.update(2000);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #1] K6MG/R | 10 GHz |") != std::string::npos);
    ASSERT_TRUE(app.getUiMode() == UiMode::QsoCard);
    ASSERT_TRUE(display.getQsoCard().isVisible());
    ASSERT_STR_EQ(display.getQsoCard().getActiveQso().callsign, "K6MG/R");

    // Operator taps screen [ OK ] button to dismiss modal
    input.injectTouch(true, 240, 350, 3000);
    input.injectTouch(false, 240, 350, 3100);
    app.update(3150);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(!display.getQsoCard().isVisible());

    // 3. QSO 2: Band escalation to 24 GHz
    cliOutput.clear();
    cli.executeCommand("log 24 k6mg/r", 4000);
    app.update(4000);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #2] K6MG/R | 24 GHz |") != std::string::npos);
    ASSERT_TRUE(app.getUiMode() == UiMode::QsoCard);

    // Let 10s auto-dismiss timer expire
    app.update(14001);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);

    // 4. QSO 3: Band escalation to 47 GHz
    cliOutput.clear();
    cli.executeCommand("log k6mg/r 47", 15000);
    app.update(15000);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #3] K6MG/R | 47 GHz |") != std::string::npos);
    // Dismiss via rotary knob press (bezel press)
    input.injectEncoderButton(true);
    app.update(15100);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);

    // 5. QSO 4: Band escalation to 122 GHz
    cliOutput.clear();
    cli.executeCommand("log k6mg/r 122", 16000);
    app.update(16000);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #4] K6MG/R | 122 GHz |") != std::string::npos);
    app.update(26001); // 10s auto-dismiss

    // 6. QSO 5: Band escalation to Laser / Light
    cliOutput.clear();
    cli.executeCommand("log k6mg/r laser", 27000);
    app.update(27000);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #5] K6MG/R | LIGHT") != std::string::npos);
    app.update(37001); // 10s auto-dismiss

    // 7. Re-point antenna to new station in Sierra Foothills: target CM97aa
    cliOutput.clear();
    cli.executeCommand("target CM97aa", 40000);
    ASSERT_STR_EQ(app.getTargetGrid(), "CM97aa");

    // 8. QSO 6: Log K6EME using NATO phonetics on 10 GHz
    cliOutput.clear();
    cli.executeCommand("log kilo six echo mike echo 10", 41000);
    app.update(41000);
    ASSERT_TRUE(cliOutput.find("[QSO LOGGED #6] K6EME | 10 GHz |") != std::string::npos);
    app.update(51001); // 10s auto-dismiss

    // 9. Accidental entry & undo verification
    cliOutput.clear();
    cli.executeCommand("log w1xyz 10", 52000);
    ASSERT_TRUE(qsoLog.getQsoCount() == 7);
    cli.executeCommand("log undo", 53000);
    ASSERT_TRUE(qsoLog.getQsoCount() == 6);
    ASSERT_STR_EQ(qsoLog.getLastQso()->callsign, "K6EME");

    // 10. Verify contest totals and exports
    cliOutput.clear();
    cli.executeCommand("log stats", 60000);
    ASSERT_TRUE(cliOutput.find("Total QSOs:        6") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Unique Callsigns:  2") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("Unique Grids:      2") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("10 GHz") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("24 GHz") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("47 GHz") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("122 GHz") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("LIGHT") != std::string::npos);

    // Cabrillo log export
    cliOutput.clear();
    cli.executeCommand("log export cabrillo", 61000);
    ASSERT_TRUE(cliOutput.find("START-OF-LOG: 3.0") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("CONTEST: ARRL-10-GHZ") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("10G   PH") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("24G   PH") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("47G   PH") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("122G  PH") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("LIGHT PH") != std::string::npos);
    ASSERT_TRUE(cliOutput.find("END-OF-LOG:") != std::string::npos);

    PASS();
}

void test_qso_critical_fixes_regression() {
    TEST("Critical fixes: BLE streaming export, spoken bands, invalid callsigns, prompt isolation");

    // 1. VoiceQsoParser spoken band numbers & validation
    ParsedQso p;
    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6mg ten", p));
    ASSERT_STR_EQ(p.callsign.c_str(), "K6MG");
    ASSERT_STR_EQ(p.band.c_str(), "10 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6mg twenty four", p));
    ASSERT_STR_EQ(p.callsign.c_str(), "K6MG");
    ASSERT_STR_EQ(p.band.c_str(), "24 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6mg forty seven", p));
    ASSERT_STR_EQ(p.callsign.c_str(), "K6MG");
    ASSERT_STR_EQ(p.band.c_str(), "47 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6mg ten gigahertz", p));
    ASSERT_STR_EQ(p.callsign.c_str(), "K6MG");
    ASSERT_STR_EQ(p.band.c_str(), "10 GHz");

    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6mg 6 meters", p));
    ASSERT_STR_EQ(p.callsign.c_str(), "K6MG");
    ASSERT_STR_EQ(p.band.c_str(), "50 MHz");

    // Reject ambiguous multiple bands instead of leaking into callsign
    ASSERT_TRUE(!VoiceQsoParser::parseQso("log k6mg 10 24", p));
    // Reject invalid single-letter callsigns
    ASSERT_TRUE(!VoiceQsoParser::parseQso("log 12a", p));

    // 2. BLE streaming export > 12 KB TX queue with zero dropped bytes
    QsoLogManager::resetHostStorage();
    QsoLogManager qsoLog;
    qsoLog.begin();
    qsoLog.setMaxQsos(300, false);
    for (int i = 0; i < 250; ++i) {
        char call[12];
        std::snprintf(call, sizeof(call), "K6M%03d", i);
        qsoLog.appendQso(QsoEntry(1762904040 + i, call, "10 GHz", 10368100, "CM87wa", "CM88qk", 118.2f, 342.0f));
    }

    GpsManager gm;
    Calibration cal;
    GpsSimulator sim;
    RoverLogManager rlm;
    BleSerialManager ble;
    ble.begin("GNSS-Compass-test");
    ble.handleConnect(1);
    ble.handleMtu(247);
    ble.handleSubscribe(true);
    ble.update(100);

    SerialCli cli(gm, cal, sim, &rlm, &ble, &qsoLog);
    cli.begin();
    std::string usbOut;
    cli.setOutputHandler([](const char *s, void *ctx) {
        if (s) *static_cast<std::string*>(ctx) += s;
    }, &usbOut);

    // Trigger ADIF export (> 40 KB) over BLE
    const char *cmd = "log export adif\n";
    ble.handleRxData(cmd, std::strlen(cmd));
    for (unsigned long t = 200; t < 10000; t += 10) {
        cli.update(t);
    }
    ASSERT_TRUE(ble.getTxDroppedBytes() == 0);
    ASSERT_TRUE(ble.getTxQueued() == 0);
    ASSERT_TRUE(usbOut.find("<CALL:6>K6M249") != std::string::npos);

    // 3. Cross-transport prompt isolation
    usbOut.clear();
    const char *promptCmd = "log\n";
    ble.handleRxData(promptCmd, std::strlen(promptCmd));
    cli.update(10100);
    ASSERT_TRUE(usbOut.find("[QSO] Callsign?") != std::string::npos);

    // USB command must NOT be swallowed by BLE's pendingQsoInput_
    usbOut.clear();
    cli.executeCommand("k6mg 10", 10200, CLI_SOURCE_USB);
    ASSERT_TRUE(qsoLog.getQsoCount() == 250); // Not logged by USB

    // BLE disconnect clears pendingQsoInput_
    ble.handleDisconnect();
    cli.update(10300);
    cli.handleBleConnectionChanged(false);

    // 4. Without GPS time, timestamp is 0 and displays '--:--z' rather than uptime
    usbOut.clear();
    cli.executeCommand("log k6mg 10", 120000, CLI_SOURCE_USB);
    ASSERT_TRUE(qsoLog.getLastQso()->timestamp == 0);
    ASSERT_TRUE(usbOut.find("--:--z") != std::string::npos);

    // 5. GHz decimal frequencies & strict integer validation for log max / log delete
    ASSERT_TRUE(VoiceQsoParser::parseQso("log k6mg 10.368GHz", p));
    ASSERT_STR_EQ(p.band.c_str(), "10 GHz");
    ASSERT_TRUE(p.freq_khz == 10368000);

    size_t prevMax = qsoLog.getMaxQsos();
    usbOut.clear();
    cli.executeCommand("log max -5", 121000, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[QSO ERROR]") != std::string::npos);
    ASSERT_TRUE(qsoLog.getMaxQsos() == prevMax);

    usbOut.clear();
    cli.executeCommand("log max abc", 122000, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[QSO ERROR]") != std::string::npos);
    ASSERT_TRUE(qsoLog.getMaxQsos() == prevMax);

    size_t prevCount = qsoLog.getQsoCount();
    usbOut.clear();
    cli.executeCommand("log delete 1abc", 123000, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[QSO ERROR]") != std::string::npos);
    ASSERT_TRUE(qsoLog.getQsoCount() == prevCount);

    PASS();
}

void test_target_preset_validation_and_summits() {
    TEST("TargetPresetManager Maidenhead validation, normalization, and regional summits");
    TargetPresetManager::resetHostStorage();

    ASSERT_TRUE(TargetPresetManager::isValidGrid6("CM87vu"));
    ASSERT_TRUE(TargetPresetManager::isValidGrid6("cm87VU"));
    ASSERT_TRUE(TargetPresetManager::isValidGrid6("AA00aa"));
    ASSERT_TRUE(TargetPresetManager::isValidGrid6("RR99xx"));

    ASSERT_TRUE(!TargetPresetManager::isValidGrid6(nullptr));
    ASSERT_TRUE(!TargetPresetManager::isValidGrid6(""));
    ASSERT_TRUE(!TargetPresetManager::isValidGrid6("CM87"));
    ASSERT_TRUE(!TargetPresetManager::isValidGrid6("CM87vu12"));
    ASSERT_TRUE(!TargetPresetManager::isValidGrid6("ZA00AA"));
    ASSERT_TRUE(!TargetPresetManager::isValidGrid6("SS00aa"));
    ASSERT_TRUE(!TargetPresetManager::isValidGrid6("CM87yz"));
    ASSERT_TRUE(!TargetPresetManager::isValidGrid6("CMabvu"));

    char norm[MAX_TARGET_GRID_LEN] = {0};
    ASSERT_TRUE(TargetPresetManager::normalizeGrid("cm87VU", norm, sizeof(norm)));
    ASSERT_STR_EQ(norm, "CM87vu");
    ASSERT_TRUE(!TargetPresetManager::normalizeGrid("ZA00AA", norm, sizeof(norm)));

    ASSERT_STR_EQ(TargetPresetManager::lookupRegionalSummit("cm87VU"), "DIABLO");
    ASSERT_STR_EQ(TargetPresetManager::lookupRegionalSummit("CM97be"), "UMUNHUM");
    ASSERT_TRUE(TargetPresetManager::lookupRegionalSummit("CM98aa") == nullptr);

    TargetPresetManager mgr;
    mgr.begin();
    ASSERT_TRUE(!mgr.addOrUpdatePreset("INVALID", "BAD"));
    ASSERT_TRUE(!mgr.addOrUpdatePreset("CM87", "SHORT"));
    ASSERT_TRUE(mgr.isEmpty());

    // Regional summit auto-label when no label provided
    ASSERT_TRUE(mgr.addOrUpdatePreset("cm87VU"));
    ASSERT_TRUE(mgr.getCount() == 1);
    ASSERT_STR_EQ(mgr.getPreset(0)->grid, "CM87vu");
    ASSERT_STR_EQ(mgr.getPreset(0)->label, "DIABLO");

    // Unknown grid without label leaves label empty
    ASSERT_TRUE(mgr.addOrUpdatePreset("CM98aa"));
    ASSERT_TRUE(mgr.getCount() == 2);
    ASSERT_STR_EQ(mgr.findByGrid("CM98AA")->label, "");

    PASS();
}

void test_target_preset_dedup_and_labels() {
    TEST("TargetPresetManager deduplication and labels with spaces");
    TargetPresetManager::resetHostStorage();

    TargetPresetManager mgr;
    mgr.begin();

    // Label with spaces up to MAX_TARGET_LABEL_LEN - 1 (16 chars)
    ASSERT_TRUE(mgr.addOrUpdatePreset("CM97bb", "LOMA PRIETA", 100));
    ASSERT_TRUE(mgr.getCount() == 1);
    ASSERT_STR_EQ(mgr.getPreset(0)->grid, "CM97bb");
    ASSERT_STR_EQ(mgr.getPreset(0)->label, "LOMA PRIETA");

    // Duplicate grid (different case) updates timestamp without duplicating, preserves label & useCount
    ASSERT_TRUE(mgr.recordUse(0, 150));
    ASSERT_TRUE(mgr.addOrUpdatePreset("cm97BB", nullptr, 200));
    ASSERT_TRUE(mgr.getCount() == 1);
    ASSERT_STR_EQ(mgr.getPreset(0)->label, "LOMA PRIETA");
    ASSERT_TRUE(mgr.getPreset(0)->useCount == 1);
    ASSERT_TRUE(mgr.getPreset(0)->lastUsedTime == 200);

    // Explicit new label updates label and truncates safely at 16 chars
    ASSERT_TRUE(mgr.addOrUpdatePreset("CM97bb", "VERY LONG SUMMIT NAME", 250));
    ASSERT_TRUE(mgr.getCount() == 1);
    ASSERT_TRUE(std::strlen(mgr.getPreset(0)->label) == MAX_TARGET_LABEL_LEN - 1);
    ASSERT_STR_EQ(mgr.getPreset(0)->label, "VERY LONG SUMMIT");
    ASSERT_TRUE(mgr.getPreset(0)->useCount == 1);

    PASS();
}

void test_target_preset_sorting_and_usage() {
    TEST("TargetPresetManager frequency-first sorting and lastUsedTime tie-breaker");
    TargetPresetManager::resetHostStorage();

    TargetPresetManager mgr;
    mgr.begin();

    ASSERT_TRUE(mgr.addOrUpdatePreset("CM87vu", "DIABLO", 100));
    ASSERT_TRUE(mgr.addOrUpdatePreset("CM97be", "UMUNHUM", 200));
    ASSERT_TRUE(mgr.addOrUpdatePreset("CM88no", "ST HELN", 150));

    // All useCount == 0 -> sorted by lastUsedTime descending: UMUNHUM (200), ST HELN (150), DIABLO (100)
    ASSERT_STR_EQ(mgr.getPreset(0)->grid, "CM97be");
    ASSERT_STR_EQ(mgr.getPreset(1)->grid, "CM88no");
    ASSERT_STR_EQ(mgr.getPreset(2)->grid, "CM87vu");

    // Record use on DIABLO (index 2) -> useCount becomes 1, moves to top
    ASSERT_TRUE(mgr.recordUse(2, 300));
    ASSERT_STR_EQ(mgr.getPreset(0)->grid, "CM87vu");
    ASSERT_TRUE(mgr.getPreset(0)->useCount == 1);
    ASSERT_TRUE(mgr.getPreset(0)->lastUsedTime == 300);

    // Record use twice on ST HELN (now index 2) -> useCount 2, moves to top
    int stIdx = mgr.findIndexByGrid("CM88no");
    ASSERT_TRUE(stIdx == 2);
    ASSERT_TRUE(mgr.recordUse(static_cast<size_t>(stIdx), 400));
    stIdx = mgr.findIndexByGrid("CM88no");
    ASSERT_TRUE(mgr.recordUse(static_cast<size_t>(stIdx), 500));
    ASSERT_STR_EQ(mgr.getPreset(0)->grid, "CM88no");
    ASSERT_STR_EQ(mgr.getPreset(1)->grid, "CM87vu");
    ASSERT_STR_EQ(mgr.getPreset(2)->grid, "CM97be");

    // Out-of-bounds recordUse returns false
    ASSERT_TRUE(!mgr.recordUse(99, 600));

    PASS();
}

void test_target_preset_capacity_eviction_and_nvs() {
    TEST("TargetPresetManager capacity clamping (10-500), eviction, and NVS round-trip");
    TargetPresetManager::resetHostStorage();

    ASSERT_TRUE(TargetPresetManager::clampMaxTargets(0) == MIN_TARGET_PRESETS);
    ASSERT_TRUE(TargetPresetManager::clampMaxTargets(5) == MIN_TARGET_PRESETS);
    ASSERT_TRUE(TargetPresetManager::clampMaxTargets(10) == 10);
    ASSERT_TRUE(TargetPresetManager::clampMaxTargets(250) == 250);
    ASSERT_TRUE(TargetPresetManager::clampMaxTargets(999) == ABS_MAX_TARGET_PRESETS);

    TargetPresetManager mgr;
    mgr.begin();
    ASSERT_TRUE(mgr.getMaxTargets() == DEFAULT_MAX_TARGET_PRESETS);

    mgr.setMaxTargets(3); // Clamped to MIN_TARGET_PRESETS (10)
    ASSERT_TRUE(mgr.getMaxTargets() == 10);
    ASSERT_TRUE(mgr.getHostStorageMaxTargets() == 10);

    // Fill 10 presets with distinct timestamps
    for (int i = 0; i < 10; ++i) {
        char grid[7];
        std::snprintf(grid, sizeof(grid), "CM8%dAA", i);
        ASSERT_TRUE(mgr.addOrUpdatePreset(grid, nullptr, static_cast<uint32_t>(100 + i)));
    }
    ASSERT_TRUE(mgr.getCount() == 10);

    // Bump usage of the oldest one (CM80aa, now at index 9) so CM81aa becomes least-used/oldest
    int idx0 = mgr.findIndexByGrid("CM80aa");
    ASSERT_TRUE(idx0 == 9);
    ASSERT_TRUE(mgr.recordUse(static_cast<size_t>(idx0), 50));

    // Adding an 11th preset evicts CM81aa (useCount=0, oldest timestamp=101)
    ASSERT_TRUE(mgr.addOrUpdatePreset("DM04ms", "FRAZIER", 200));
    ASSERT_TRUE(mgr.getCount() == 10);
    ASSERT_TRUE(mgr.findByGrid("CM81aa") == nullptr);
    ASSERT_TRUE(mgr.findByGrid("CM80aa") != nullptr);
    ASSERT_TRUE(mgr.findByGrid("DM04ms") != nullptr);

    // Fresh manager instance loads persisted presets and maxTargets from NVS mock
    TargetPresetManager reloaded;
    reloaded.begin();
    ASSERT_TRUE(reloaded.getMaxTargets() == 10);
    ASSERT_TRUE(reloaded.getCount() == 10);
    ASSERT_STR_EQ(reloaded.getPreset(0)->grid, "CM80aa");
    ASSERT_TRUE(reloaded.getPreset(0)->useCount == 1);
    ASSERT_TRUE(reloaded.findByGrid("DM04ms") != nullptr);

    PASS();
}

void test_target_preset_deletion_and_clear() {
    TEST("TargetPresetManager item deletion, shift, and clearAll");
    TargetPresetManager::resetHostStorage();

    TargetPresetManager mgr;
    mgr.begin();

    ASSERT_TRUE(mgr.addOrUpdatePreset("CM87vu", "DIABLO", 300));
    ASSERT_TRUE(mgr.addOrUpdatePreset("CM97be", "UMUNHUM", 200));
    ASSERT_TRUE(mgr.addOrUpdatePreset("CM88no", "ST HELN", 100));
    ASSERT_TRUE(mgr.getCount() == 3);

    // Remove middle item by index
    ASSERT_TRUE(mgr.removePreset(1));
    ASSERT_TRUE(mgr.getCount() == 2);
    ASSERT_STR_EQ(mgr.getPreset(0)->grid, "CM87vu");
    ASSERT_STR_EQ(mgr.getPreset(1)->grid, "CM88no");
    ASSERT_TRUE(mgr.getHostStorageCount() == 2);

    // Remove by grid (case-insensitive)
    ASSERT_TRUE(mgr.removePresetByGrid("cm88NO"));
    ASSERT_TRUE(mgr.getCount() == 1);
    ASSERT_STR_EQ(mgr.getPreset(0)->grid, "CM87vu");

    // Non-existent removals return false
    ASSERT_TRUE(!mgr.removePreset(5));
    ASSERT_TRUE(!mgr.removePresetByGrid("DM99zz"));

    // resetCounts retains the list, clears useCount and lastUsedTime, and restarts learning
    ASSERT_TRUE(mgr.addOrUpdatePreset("CM97be", "UMUNHUM", 400));
    ASSERT_TRUE(mgr.recordUseByAddedOrder(1, 500)); // CM97be -> useCount 1, moves to GUI index 0
    ASSERT_STR_EQ(mgr.getPreset(0)->grid, "CM97be");
    ASSERT_TRUE(mgr.getPreset(0)->useCount == 1);

    mgr.resetCounts();
    ASSERT_TRUE(mgr.getCount() == 2);
    ASSERT_STR_EQ(mgr.getPreset(0)->grid, "CM87vu");
    ASSERT_STR_EQ(mgr.getPreset(1)->grid, "CM97be");
    ASSERT_TRUE(mgr.getPreset(0)->useCount == 0 && mgr.getPreset(0)->lastUsedTime == 0);
    ASSERT_TRUE(mgr.getPreset(1)->useCount == 0 && mgr.getPreset(1)->lastUsedTime == 0);

    TargetPresetManager reloadedAfterReset;
    reloadedAfterReset.begin();
    ASSERT_TRUE(reloadedAfterReset.getCount() == 2);
    ASSERT_STR_EQ(reloadedAfterReset.getPreset(0)->grid, "CM87vu");
    ASSERT_TRUE(reloadedAfterReset.getPreset(0)->useCount == 0 && reloadedAfterReset.getPreset(0)->lastUsedTime == 0);
    ASSERT_TRUE(reloadedAfterReset.getPreset(1)->useCount == 0 && reloadedAfterReset.getPreset(1)->lastUsedTime == 0);

    // clearAll wipes memory and NVS
    mgr.clearAll();
    ASSERT_TRUE(mgr.isEmpty());
    ASSERT_TRUE(mgr.getHostStorageCount() == 0);

    TargetPresetManager reloaded;
    reloaded.begin();
    ASSERT_TRUE(reloaded.isEmpty());

    PASS();
}

void test_serial_cli_target_presets_usb_and_ble() {
    TEST("SerialCli target preset subcommands over USB and BLE + AppController wiring");
    TargetPresetManager::resetHostStorage();

    Board board;
    DisplayUi display;
    InputManager input;
    GpsManager gps;
    Calibration cal;
    GpsSimulator sim;
    RoverLogManager roverLog;
    QsoLogManager qsoLog;
    TargetPresetManager presetMgr;
    BleSerialManager ble;
    SerialCli cli(gps, cal, sim, &roverLog, &ble, &qsoLog, &presetMgr);
    AppController app(board, display, input, gps, cal, sim, cli, &roverLog, &ble, &qsoLog, &presetMgr);

    app.begin();
    app.setMyGrid("CM87wa");

    std::string usbOut;
    cli.setOutputHandler([](const char *str, void *ctx) {
        auto *out = static_cast<std::string*>(ctx);
        if (out && str) out->append(str);
    }, &usbOut);

    // 1. USB: target list when empty
    usbOut.clear();
    cli.executeCommand("target list", 1000, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("Saved Target Presets (0/100)") != std::string::npos);
    ASSERT_TRUE(usbOut.find("(No saved target presets)") != std::string::npos);

    // 2. USB: target add with label containing spaces (and Gboard "ad" alias)
    usbOut.clear();
    cli.executeCommand("target ad CM97bb LOMA PRIETA", 2000, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET] Added #1: CM97bb (LOMA PRIETA)") != std::string::npos);
    ASSERT_TRUE(presetMgr.getCount() == 1);
    ASSERT_STR_EQ(presetMgr.getPreset(0)->grid, "CM97bb");
    ASSERT_STR_EQ(presetMgr.getPreset(0)->label, "LOMA PRIETA");

    // 3. USB: target add without label uses regional summit lookup (2nd item added -> #2)
    usbOut.clear();
    cli.executeCommand("target add cm87VU", 3000, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET] Added #2: CM87vu (DIABLO)") != std::string::npos);
    ASSERT_TRUE(presetMgr.getCount() == 2);

    // 4. USB: target add duplicate grid updates existing without duplicating
    usbOut.clear();
    cli.executeCommand("target add cm97BB MT LOMA", 4000, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET] Updated #") != std::string::npos);
    ASSERT_TRUE(usbOut.find("CM97bb (MT LOMA)") != std::string::npos);
    ASSERT_TRUE(presetMgr.getCount() == 2);

    // 5. USB: target add error cases (missing args, invalid grid)
    usbOut.clear();
    cli.executeCommand("target add", 4100, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET ERROR]") != std::string::npos);
    usbOut.clear();
    cli.executeCommand("target add BADGRID TEST", 4200, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET ERROR] Invalid Maidenhead grid") != std::string::npos);

    // 6. USB: target <grid> (plain & NATO phonetics) still sets active target directly
    usbOut.clear();
    cli.executeCommand("target CM88no", 5000, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET] Target set to CM88no") != std::string::npos);
    ASSERT_STR_EQ(app.getTargetGrid(), "CM88no");

    // 7. USB: target save [LABEL...] saves current active target grid (CM88no -> ST HELN or custom)
    usbOut.clear();
    cli.executeCommand("target save MT ST HELEN", 6000, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET] Saved #") != std::string::npos);
    ASSERT_TRUE(usbOut.find("CM88no (MT ST HELEN)") != std::string::npos);
    ASSERT_TRUE(presetMgr.getCount() == 3);

    // 8. USB: target list prints index, grid, label, use count, and NVS slot
    usbOut.clear();
    cli.executeCommand("target list", 7000, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("Saved Target Presets (3/100)") != std::string::npos);
    ASSERT_TRUE(usbOut.find("CM88no") != std::string::npos);
    ASSERT_TRUE(usbOut.find("MT ST HELEN") != std::string::npos);
    ASSERT_TRUE(usbOut.find("uses: 0, slot: t0") != std::string::npos);

    // 9. USB: target max [N] query, set, clamp, and invalid input rejection
    usbOut.clear();
    cli.executeCommand("target max", 7100, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("Max presets capacity: 100") != std::string::npos);

    usbOut.clear();
    cli.executeCommand("target max 25", 7200, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("Max presets capacity set to 25") != std::string::npos);
    ASSERT_TRUE(presetMgr.getMaxTargets() == 25);

    usbOut.clear();
    cli.executeCommand("target max -5", 7300, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET ERROR]") != std::string::npos);
    ASSERT_TRUE(presetMgr.getMaxTargets() == 25);

    usbOut.clear();
    cli.executeCommand("target max abc", 7400, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET ERROR]") != std::string::npos);
    ASSERT_TRUE(presetMgr.getMaxTargets() == 25);

    // 9b. USB: target <INDEX> and target select <INDEX> use static order-added indices (while GUI sorts by most used)
    // Order added: #1 CM97bb (MT LOMA), #2 CM87vu (DIABLO), #3 CM88no (MT ST HELEN)
    usbOut.clear();
    cli.executeCommand("target 2", 7450, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET] Selected #2: CM87vu") != std::string::npos);
    ASSERT_TRUE(usbOut.find("Bearing:") != std::string::npos);
    // In GUI (most-used), CM87vu moved to #1 (index 0) with useCount == 1
    const TargetPreset *selPreset = presetMgr.getPreset(0);
    ASSERT_TRUE(selPreset != nullptr);
    ASSERT_STR_EQ(selPreset->grid, "CM87vu");
    ASSERT_TRUE(selPreset->useCount == 1);

    // Selecting #2 again via 'target select two' still selects CM87vu (CLI index is static!)
    usbOut.clear();
    cli.executeCommand("target select two", 7460, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET] Selected #2: CM87vu") != std::string::npos);
    ASSERT_TRUE(presetMgr.getPreset(0) != nullptr && presetMgr.getPreset(0)->useCount == 2);
    ASSERT_TRUE(presetMgr.getPresetByAddedOrder(1) != nullptr &&
                std::strcmp(presetMgr.getPresetByAddedOrder(1)->grid, "CM87vu") == 0);

    // target list still prints #1 CM97bb, #2 CM87vu (uses: 2), #3 CM88no in order added
    usbOut.clear();
    cli.executeCommand("target list", 7465, CLI_SOURCE_USB);
    size_t pos1 = usbOut.find("#1: CM97bb");
    size_t pos2 = usbOut.find("#2: CM87vu");
    size_t pos3 = usbOut.find("#3: CM88no");
    ASSERT_TRUE(pos1 != std::string::npos && pos2 != std::string::npos && pos3 != std::string::npos);
    ASSERT_TRUE(pos1 < pos2 && pos2 < pos3);
    ASSERT_TRUE(usbOut.find("uses: 2, slot: t1") != std::string::npos);

    usbOut.clear();
    cli.executeCommand("target show", 7466, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("#1: CM97bb") != std::string::npos);
    usbOut.clear();
    cli.executeCommand("target history", 7467, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("#1: CM97bb") != std::string::npos);

    usbOut.clear();
    cli.executeCommand("target select", 7470, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET ERROR] Usage: target select <INDEX>") != std::string::npos);

    usbOut.clear();
    cli.executeCommand("target 99", 7480, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET ERROR] Preset #99 out of range") != std::string::npos);

    // 9c. USB: target zero clears all use counts while retaining the list (and bare target reset is rejected)
    usbOut.clear();
    cli.executeCommand("target reset", 7484, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET ERROR]") != std::string::npos);

    usbOut.clear();
    cli.executeCommand("target zero foo", 7485, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET ERROR] Usage: target zero") != std::string::npos);

    usbOut.clear();
    cli.executeCommand("target zero", 7490, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET] Zeroed use counts for 3 presets.") != std::string::npos);
    ASSERT_TRUE(presetMgr.getCount() == 3);
    ASSERT_STR_EQ(presetMgr.getPreset(0)->grid, "CM97bb");
    ASSERT_TRUE(presetMgr.getPreset(0)->useCount == 0 && presetMgr.getPreset(0)->lastUsedTime == 0);
    ASSERT_TRUE(presetMgr.getPreset(1)->useCount == 0 && presetMgr.getPreset(1)->lastUsedTime == 0);
    ASSERT_TRUE(presetMgr.getPreset(2)->useCount == 0 && presetMgr.getPreset(2)->lastUsedTime == 0);

    usbOut.clear();
    cli.executeCommand("target list", 7492, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("#2: CM87vu") != std::string::npos);
    ASSERT_TRUE(usbOut.find("uses: 2") == std::string::npos);

    // Selecting #3 after zeroing restarts "most used" learning with CM88no at GUI index 0
    usbOut.clear();
    cli.executeCommand("target 3", 7494, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET] Selected #3: CM88no") != std::string::npos);
    ASSERT_STR_EQ(presetMgr.getPreset(0)->grid, "CM88no");
    ASSERT_TRUE(presetMgr.getPreset(0)->useCount == 1);

    usbOut.clear();
    cli.executeCommand("target zero counts", 7496, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET] Zeroed use counts for 3 presets.") != std::string::npos);
    ASSERT_TRUE(presetMgr.getPreset(0)->useCount == 0);

    // 10. USB: target del by 1-based order-added index (#1 = CM97bb) and by grid
    usbOut.clear();
    cli.executeCommand("target del 1", 7500, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET] Deleted #1: CM97bb") != std::string::npos);
    ASSERT_TRUE(presetMgr.getCount() == 2);
    // Remaining CLI order: #1 CM87vu, #2 CM88no (preserved across NVS reload)
    TargetPresetManager reloadedCli;
    reloadedCli.begin();
    ASSERT_STR_EQ(reloadedCli.getPresetByAddedOrder(0)->grid, "CM87vu");
    ASSERT_STR_EQ(reloadedCli.getPresetByAddedOrder(1)->grid, "CM88no");

    usbOut.clear();
    cli.executeCommand("target del cm87vu", 7600, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET] Deleted #1: CM87vu") != std::string::npos);
    ASSERT_TRUE(presetMgr.getCount() == 1);

    usbOut.clear();
    cli.executeCommand("target del 99", 7700, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET ERROR]") != std::string::npos);

    usbOut.clear();
    cli.executeCommand("target del DM99zz", 7800, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET ERROR]") != std::string::npos);

    // 11. USB: target clear wipes immediately (batch provisioning friendly)
    usbOut.clear();
    cli.executeCommand("target clear", 7900, CLI_SOURCE_USB);
    ASSERT_TRUE(usbOut.find("[TARGET] Cleared all presets.") != std::string::npos);
    ASSERT_TRUE(presetMgr.isEmpty());

    // 12. BLE path: batch provisioning & subcommands over BLE UART
    ble.setConnected(true);
    ble.setSubscribed(true);
    ble.clearTxBuffer();

    const char *bleScript =
        "target clear\n"
        "target add CM87vu DIABLO\n"
        "target add CM97be UMUNHUM\n"
        "target add CM97bb LOMA PRIETA\n"
        "target charlie mike eight eight quebec kilo\n"
        "target save\n"
        "target max 30\n"
        "target list\n"
        "target del 2\n";
    ble.simulateRx(bleScript, std::strlen(bleScript));
    for (unsigned long t = 8000; t < 9000; t += 20) {
        cli.update(t);
    }

    const std::string &bleOut = ble.getTxBuffer();
    ASSERT_TRUE(bleOut.find("[TARGET] Cleared all presets.") != std::string::npos);
    ASSERT_TRUE(bleOut.find("[TARGET] Added #1: CM87vu (DIABLO)") != std::string::npos);
    ASSERT_TRUE(bleOut.find("[TARGET] Added #2: CM97be (UMUNHUM)") != std::string::npos);
    ASSERT_TRUE(bleOut.find("[TARGET] Added #3: CM97bb (LOMA PRIETA)") != std::string::npos);
    ASSERT_TRUE(bleOut.find("[TARGET] Target set to CM88qk") != std::string::npos);
    ASSERT_STR_EQ(app.getTargetGrid(), "CM88qk");
    ASSERT_TRUE(bleOut.find("[TARGET] Saved #") != std::string::npos);
    ASSERT_TRUE(bleOut.find("CM88qk") != std::string::npos);
    ASSERT_TRUE(bleOut.find("Max presets capacity set to 30") != std::string::npos);
    ASSERT_TRUE(bleOut.find("Saved Target Presets (4/30)") != std::string::npos);
    ASSERT_TRUE(bleOut.find("[TARGET] Deleted #2:") != std::string::npos);
    ASSERT_TRUE(presetMgr.getCount() == 3);
    ASSERT_TRUE(presetMgr.getMaxTargets() == 30);

    PASS();
}

void test_target_list_modal_formatters() {
    TEST("TargetListModal header and live geodetic row formatters");

    char buf[64];
    TargetListModal::formatHeader(3, 100, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "SAVED TARGET GRIDS (3/100)");

    TargetListModal::formatHeader(0, 50, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "SAVED TARGET GRIDS (0/50)");

    // Buffer safety
    TargetListModal::formatHeader(1, 10, nullptr, 10);
    TargetListModal::formatHeader(1, 10, buf, 0);

    GeoPoint here;
    ASSERT_TRUE(gridToGeoPoint("CM87wa", here));

    TargetPreset diablo("CM87vu", "DIABLO", 2, 100);
    TargetListModal::formatPresetRow(0, diablo, here, true, buf, sizeof(buf));
    ASSERT_TRUE(std::strncmp(buf, "1. CM87vu DIABLO ", 17) == 0);
    ASSERT_TRUE(std::strchr(buf, '\xf8') != nullptr);
    ASSERT_TRUE(std::strstr(buf, "---") == nullptr);
    ASSERT_TRUE(buf[std::strlen(buf) - 1] == 'k');

    // No GPS -> placeholder bearing and distance
    TargetListModal::formatPresetRow(0, diablo, here, false, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "1. CM87vu DIABLO  ---\xf8 ---k");

    // Empty label -> spaces keep columns aligned
    TargetPreset noLabel("CM97be", "", 0, 0);
    TargetListModal::formatPresetRow(3, noLabel, here, false, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "4. CM97be         ---\xf8 ---k");

    PASS();
}

void test_display_ui_row2_label_behavior() {
    TEST("DisplayUi Row 2 target label formatting, edit-mode clear, and Rover Mode clear");

    char buf[32];

    // Normal Bearing Mode, not editing -> shows label
    DisplayUi::formatTargetLabel("MT DIABLO", false, false, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "MT DIABLO");

    // Truncates to MAX_TARGET_LABEL_LEN - 1 (16 chars)
    DisplayUi::formatTargetLabel("LOMA PRIETA SUMMIT", false, false, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "LOMA PRIETA SUMM");

    // Editing mode -> cleared so '^' caret has full space
    DisplayUi::formatTargetLabel("MT DIABLO", true, false, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "");

    // Rover mode -> cleared
    DisplayUi::formatTargetLabel("MT DIABLO", false, true, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "");

    // Null / empty -> empty
    DisplayUi::formatTargetLabel(nullptr, false, false, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "");
    DisplayUi::formatTargetLabel("", false, false, buf, sizeof(buf));
    ASSERT_STR_EQ(buf, "");

    // Variable-length subtitle fallback: >6 chars with no matched label shows full grid
    bool isAuto = false;
    DisplayUi::formatTargetSubtitle("CM97bl", nullptr, false, false, buf, sizeof(buf), &isAuto);
    ASSERT_STR_EQ(buf, "");
    ASSERT_TRUE(!isAuto);

    DisplayUi::formatTargetSubtitle("CM97bl59ln", nullptr, false, false, buf, sizeof(buf), &isAuto);
    ASSERT_STR_EQ(buf, "CM97bl59ln");
    ASSERT_TRUE(isAuto);

    DisplayUi::formatTargetSubtitle("CM97bl59ln47", "", false, false, buf, sizeof(buf), &isAuto);
    ASSERT_STR_EQ(buf, "CM97bl59ln47");
    ASSERT_TRUE(isAuto);

    // Exact label match takes precedence over auto-grid fallback
    DisplayUi::formatTargetSubtitle("CM97bl59ln", "Allison", false, false, buf, sizeof(buf), &isAuto);
    ASSERT_STR_EQ(buf, "Allison");
    ASSERT_TRUE(!isAuto);

    // Editing or Rover Mode suppresses auto-grid fallback too
    DisplayUi::formatTargetSubtitle("CM97bl59ln", nullptr, true, false, buf, sizeof(buf), &isAuto);
    ASSERT_STR_EQ(buf, "");
    ASSERT_TRUE(!isAuto);
    DisplayUi::formatTargetSubtitle("CM97bl59ln", nullptr, false, true, buf, sizeof(buf), &isAuto);
    ASSERT_STR_EQ(buf, "");
    ASSERT_TRUE(!isAuto);

    // Host renderTargetGrid / MainScreenState smoke check
    DisplayUi ui;
    ui.renderTargetGrid("CM87vu", 0, false, "DIABLO");
    ui.renderTargetGrid("CM97bl59ln", 0, false, nullptr);
    ui.renderTargetGrid("CM87vu", 2, true, "DIABLO");
    MainScreenState st;
    st.myGrid = "CM87wa";
    st.targetGrid = "CM87vu";
    st.targetLabel = "DIABLO";
    ui.redrawMainScreen(st);

    PASS();
}

void test_input_manager_target_list_hit_testing_and_gestures() {
    TEST("InputManager Row 2 long-press, TargetList hit-testing, and 1.5s hold-to-clear");

    InputManager input;
    UserEvent ev;

    // 1. Preserve Row 2 character touch hitboxes on short tap (< 500 ms) in Normal mode
    input.setUiMode(UiMode::Normal);
    input.injectTouch(true, REMSTARTX + 2 * CHAR_W(REMSIZE) + 10, REMSTARTY + 20, 1000);
    input.injectTouch(false, 0, 0, 1100);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::TouchGridCharacter);
    ASSERT_TRUE(ev.gridIndex == 2);
    ASSERT_TRUE(!input.pollEvent(ev));

    // Preserve EncoderButtonPressed in Normal mode
    input.injectEncoderButton(true);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::EncoderButtonPressed);

    // 2. Row 2 long-press (> 500 ms) triggers LongPressTargetGridTriggered without TouchGridCharacter
    input.injectTouch(true, REMSTARTX + 10, REMSTARTY + 20, 2000);
    input.injectTouch(true, REMSTARTX + 10, REMSTARTY + 20, 2499);
    ASSERT_TRUE(!input.pollEvent(ev)); // Not yet at 500 ms
    input.injectTouch(true, REMSTARTX + 10, REMSTARTY + 20, 2500);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::LongPressTargetGridTriggered);
    input.injectTouch(false, 0, 0, 2600);
    ASSERT_TRUE(!input.pollEvent(ev)); // No TouchGridCharacter on release

    // 3. TargetList modal hit-testing helpers
    ASSERT_TRUE(InputManager::getTargetModalRowFromTouch(TARGET_LIST_X + 20, TARGET_LIST_Y + 20) == 0);
    ASSERT_TRUE(InputManager::getTargetModalRowFromTouch(TARGET_LIST_X + 20, TARGET_LIST_Y + TARGET_LIST_ROW_PITCH + 20) == 1);
    ASSERT_TRUE(InputManager::getTargetModalRowFromTouch(TARGET_LIST_X + 20, TARGET_LIST_Y + 2 * TARGET_LIST_ROW_PITCH + 20) == 2);
    ASSERT_TRUE(InputManager::getTargetModalRowFromTouch(TARGET_LIST_X - 5, TARGET_LIST_Y + 20) == -1);

    ASSERT_TRUE(InputManager::getTargetModalButtonFromTouch(TARGET_BTN_LOAD_X + 10, TARGET_BTN_LOAD_Y + 10) == ModalButtonId::TargetLoad);
    ASSERT_TRUE(InputManager::getTargetModalButtonFromTouch(TARGET_BTN_DEL_X + 10, TARGET_BTN_DEL_Y + 10) == ModalButtonId::TargetDelete);
    ASSERT_TRUE(InputManager::getTargetModalButtonFromTouch(TARGET_BTN_SAVE_X + 10, TARGET_BTN_SAVE_Y + 10) == ModalButtonId::TargetSave);
    ASSERT_TRUE(InputManager::getTargetModalButtonFromTouch(TARGET_BTN_CLEAR_X + 10, TARGET_BTN_CLEAR_Y + 10) == ModalButtonId::TargetClear);
    ASSERT_TRUE(InputManager::getTargetModalButtonFromTouch(TARGET_BTN_CANCEL_X + 10, TARGET_BTN_CANCEL_Y + 10) == ModalButtonId::Cancel);
    ASSERT_TRUE(InputManager::getTargetModalButtonFromTouch(10, 10) == ModalButtonId::None);

    // 4. TargetList row tap and action buttons
    input.setUiMode(UiMode::TargetList);
    input.injectTouch(true, TARGET_LIST_X + 30, TARGET_LIST_Y + TARGET_LIST_ROW_PITCH + 10, 3000);
    input.injectTouch(false, 0, 0, 3080);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::TargetRowTouched);
    ASSERT_TRUE(ev.gridIndex == 1);

    // [ LOAD ]
    input.injectTouch(true, TARGET_BTN_LOAD_X + 10, TARGET_BTN_LOAD_Y + 10, 3300);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::ModalButtonDown);
    ASSERT_TRUE(ev.buttonId == ModalButtonId::TargetLoad);
    input.injectTouch(false, 0, 0, 3380);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::LoadTargetTriggered);

    // [ DEL ]
    input.injectTouch(true, TARGET_BTN_DEL_X + 10, TARGET_BTN_DEL_Y + 10, 3600);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::ModalButtonDown);
    input.injectTouch(false, 0, 0, 3680);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::DeleteTargetTriggered);

    // [ + SAVE ]
    input.injectTouch(true, TARGET_BTN_SAVE_X + 10, TARGET_BTN_SAVE_Y + 10, 3900);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::ModalButtonDown);
    input.injectTouch(false, 0, 0, 3980);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::SaveTargetTriggered);

    // [ CANCEL ]
    input.injectTouch(true, TARGET_BTN_CANCEL_X + 10, TARGET_BTN_CANCEL_Y + 10, 4200);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::ModalButtonDown);
    input.injectTouch(false, 0, 0, 4280);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::CancelModalTriggered);

    // 5. Hold-to-Clear All: < 1500 ms aborts with no ClearButtonCommitted
    input.injectTouch(true, TARGET_BTN_CLEAR_X + 50, TARGET_BTN_CLEAR_Y + 20, 5000);
    input.injectTouch(true, TARGET_BTN_CLEAR_X + 50, TARGET_BTN_CLEAR_Y + 20, 6400); // 1400 ms
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::HoldClearButtonProgress);
    ASSERT_TRUE(ev.progress > 0.9f && ev.progress < 1.0f);
    input.injectTouch(false, 0, 0, 6450);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::HoldClearButtonProgress);
    ASSERT_NEAR(ev.progress, 0.0f, 0.001f);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::ModalButtonUp);
    ASSERT_TRUE(!input.pollEvent(ev));

    // 6. Hold-to-Clear All: >= 1500 ms commits ClearButtonCommitted
    input.injectTouch(true, TARGET_BTN_CLEAR_X + 50, TARGET_BTN_CLEAR_Y + 20, 7000);
    input.injectTouch(true, TARGET_BTN_CLEAR_X + 50, TARGET_BTN_CLEAR_Y + 20, 8500); // 1500 ms
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::HoldClearButtonProgress);
    ASSERT_NEAR(ev.progress, 1.0f, 0.001f);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::ClearButtonCommitted);
    input.injectTouch(false, 0, 0, 8600);
    ASSERT_TRUE(input.pollEvent(ev));
    ASSERT_TRUE(ev.type == UserEventType::ModalButtonUp);
    ASSERT_TRUE(!input.pollEvent(ev));

    PASS();
}

void test_app_controller_target_list_workflow_e2e() {
    TEST("AppController TargetList E2E: pre-load, Row 2 label, save, Rover cancel/timeout/load");

    TargetPresetManager::resetHostStorage();
    RoverLogManager::resetHostStorage();

    Board board;
    DisplayUi ui;
    InputManager input;
    GpsManager gps;
    Calibration cal;
    GpsSimulator sim;
    SerialCli cli(gps, cal, sim);
    RoverLogManager roverLog;
    QsoLogManager qsoLog;
    TargetPresetManager targetMgr;

    AppController app(board, ui, input, gps, cal, sim, cli, &roverLog, nullptr, &qsoLog, &targetMgr);
    app.begin();

    GeoPoint siteA(38.000, -122.100, true);
    app.setCurrentPosition(siteA);
    app.update(500);

    // 1. Pre-load presets via SerialCli
    cli.executeCommand("target add CM87vu DIABLO");
    cli.executeCommand("target add CM97be UMUNHUM");
    cli.executeCommand("target add CM97bb LOMA P");
    cli.executeCommand("target add CM88no ST HELN");
    ASSERT_TRUE(targetMgr.getCount() == 4);

    // 2. Active target label lookup (saved preset + regional summit fallback)
    cli.executeCommand("target CM87vu");
    ASSERT_STR_EQ(app.getTargetGrid(), "CM87vu");
    ASSERT_TRUE(app.resolveTargetLabel(app.getTargetGrid()) != nullptr);
    ASSERT_STR_EQ(app.resolveTargetLabel(app.getTargetGrid()), "DIABLO");

    // Regional summit fallback when not in saved list
    app.setTargetGrid("DM04ms", 600);
    ASSERT_TRUE(app.resolveTargetLabel(app.getTargetGrid()) != nullptr);
    ASSERT_STR_EQ(app.resolveTargetLabel(app.getTargetGrid()), "FRAZIER");

    // Unlisted ad-hoc grid has no label
    app.setTargetGrid("CM98aa", 700);
    ASSERT_TRUE(app.resolveTargetLabel(app.getTargetGrid()) == nullptr);

    // 3. Open TargetList modal via Row 2 long-press
    UserEvent evOpen;
    evOpen.type = UserEventType::LongPressTargetGridTriggered;
    app.handleUserEvent(evOpen, 1000);
    ASSERT_TRUE(app.getUiMode() == UiMode::TargetList);
    ASSERT_TRUE(app.getSelectedPresetIndex() == 0);
    ASSERT_TRUE(app.getPresetScrollOffset() == 0);

    // 4. [ + SAVE CURRENT ] saves CM98aa into presets (count becomes 5)
    UserEvent evSave;
    evSave.type = UserEventType::SaveTargetTriggered;
    app.handleUserEvent(evSave, 1200);
    ASSERT_TRUE(targetMgr.getCount() == 5);
    int savedIdx = targetMgr.findIndexByGrid("CM98aa");
    ASSERT_TRUE(savedIdx >= 0);
    ASSERT_TRUE(app.getSelectedPresetIndex() == static_cast<size_t>(savedIdx));

    // 5. Encoder rotation scrolls selection & scrollOffset across 5 items (3 visible rows)
    // Start from top
    UserEvent evCcw;
    evCcw.type = UserEventType::RotateCounterClockwise;
    for (int i = 0; i < 6; ++i) {
        app.handleUserEvent(evCcw, 1300 + i * 10);
    }
    ASSERT_TRUE(app.getSelectedPresetIndex() == 0);
    ASSERT_TRUE(app.getPresetScrollOffset() == 0);

    UserEvent evCw;
    evCw.type = UserEventType::RotateClockwise;
    for (int i = 0; i < 4; ++i) {
        app.handleUserEvent(evCw, 1400 + i * 10);
    }
    ASSERT_TRUE(app.getSelectedPresetIndex() == 4);
    ASSERT_TRUE(app.getPresetScrollOffset() == 2); // visible rows: 2, 3, 4

    // 6. Tap visible row 1 -> selects index (scrollOffset + 1) = 3
    UserEvent evRow;
    evRow.type = UserEventType::TargetRowTouched;
    evRow.gridIndex = 1;
    app.handleUserEvent(evRow, 1500);
    ASSERT_TRUE(app.getSelectedPresetIndex() == 3);

    // 7. Delete CM98aa via [ DELETE ITEM ]
    // Find CM98aa's index and select it via encoder
    int idxCm98 = targetMgr.findIndexByGrid("CM98aa");
    ASSERT_TRUE(idxCm98 >= 0);
    while (app.getSelectedPresetIndex() < static_cast<size_t>(idxCm98)) {
        app.handleUserEvent(evCw, 1550);
    }
    while (app.getSelectedPresetIndex() > static_cast<size_t>(idxCm98)) {
        app.handleUserEvent(evCcw, 1560);
    }
    UserEvent evDel;
    evDel.type = UserEventType::DeleteTargetTriggered;
    app.handleUserEvent(evDel, 1600);
    ASSERT_TRUE(targetMgr.getCount() == 4);
    ASSERT_TRUE(targetMgr.findIndexByGrid("CM98aa") < 0);

    // 8. Cancel modal returns to Normal
    UserEvent evCancel;
    evCancel.type = UserEventType::CancelModalTriggered;
    app.handleUserEvent(evCancel, 1700);
    app.update(1850);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);

    // 9. Enter Rover Mode -> Row 2 label is suppressed
    app.startRoverMode(2000);
    ASSERT_TRUE(app.isRoverMode());
    ASSERT_TRUE(app.resolveTargetLabel(app.getTargetGrid()) == nullptr);

    // 10. Open TargetList in Rover Mode -> [ CANCEL ] must preserve Rover Mode
    app.handleUserEvent(evOpen, 3000);
    ASSERT_TRUE(app.getUiMode() == UiMode::TargetList);
    app.handleUserEvent(evCancel, 3100);
    app.update(3250);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(app.isRoverMode());

    // 11. Open TargetList in Rover Mode -> 30s inactivity timeout must preserve Rover Mode
    app.handleUserEvent(evOpen, 4000);
    ASSERT_TRUE(app.getUiMode() == UiMode::TargetList);
    app.update(4000 + TARGET_MODAL_TIMEOUT_MS - 1);
    ASSERT_TRUE(app.getUiMode() == UiMode::TargetList);
    app.update(4000 + TARGET_MODAL_TIMEOUT_MS);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(app.isRoverMode());

    // 12. Open TargetList in Rover Mode -> [ LOAD / SELECT ] UMUNHUM (CM97be) stops Rover Mode & updates useCount
    app.handleUserEvent(evOpen, 40000);
    ASSERT_TRUE(app.getUiMode() == UiMode::TargetList);
    int umIdx = targetMgr.findIndexByGrid("CM97be");
    ASSERT_TRUE(umIdx >= 0);
    while (app.getSelectedPresetIndex() < static_cast<size_t>(umIdx)) {
        app.handleUserEvent(evCw, 40050);
    }
    UserEvent evLoad;
    evLoad.type = UserEventType::LoadTargetTriggered;
    app.handleUserEvent(evLoad, 40100);

    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(!app.isRoverMode());
    ASSERT_STR_EQ(app.getTargetGrid(), "CM97be");
    ASSERT_TRUE(app.resolveTargetLabel("CM97be") != nullptr);
    ASSERT_STR_EQ(app.resolveTargetLabel("CM97be"), "UMUNHUM");
    ASSERT_TRUE(targetMgr.getPreset(0) != nullptr);
    ASSERT_STR_EQ(targetMgr.getPreset(0)->grid, "CM97be");
    ASSERT_TRUE(targetMgr.getPreset(0)->useCount == 1);

    // 13. EncoderButtonPressed in Normal mode does nothing; in TargetList with touch does nothing;
    //     in TargetList with no touch loads selected preset ([ USE ])
    UserEvent evEncBtn;
    evEncBtn.type = UserEventType::EncoderButtonPressed;
    app.handleUserEvent(evEncBtn, 40900);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(!app.getGridEditor().isEditing());

    app.handleUserEvent(evOpen, 41000);
    int diaIdx = targetMgr.findIndexByGrid("CM87vu");
    ASSERT_TRUE(diaIdx >= 0);
    while (app.getSelectedPresetIndex() < static_cast<size_t>(diaIdx)) {
        app.handleUserEvent(evCw, 41050);
    }
    // Touching the screen while pressing the bezel must NOT execute [ USE ]
    input.injectTouch(true, 240, 240, 41080);
    ASSERT_TRUE(input.isTouching());
    app.handleUserEvent(evEncBtn, 41090);
    ASSERT_TRUE(app.getUiMode() == UiMode::TargetList);
    ASSERT_STR_EQ(app.getTargetGrid(), "CM97be");
    input.injectTouch(false, 0, 0, 41095);
    ASSERT_TRUE(!input.isTouching());

    // Pressing the bezel with no touch on the screen executes [ USE ]
    app.handleUserEvent(evEncBtn, 41100);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_STR_EQ(app.getTargetGrid(), "CM87vu");
    ASSERT_TRUE(targetMgr.findByGrid("CM87vu")->useCount == 1);

    // 14. [ HOLD TO CLEAR ALL ] wipes list
    app.handleUserEvent(evOpen, 42000);
    UserEvent evClear;
    evClear.type = UserEventType::ClearButtonCommitted;
    app.handleUserEvent(evClear, 43500);
    ASSERT_TRUE(targetMgr.isEmpty());
    ASSERT_TRUE(app.getUiMode() == UiMode::TargetList);

    // 15. Touch-driven [ + SAVE ] -> [ CANCEL ] (including padded Cancel hitbox) returns to Normal
    input.injectTouch(true, TARGET_BTN_SAVE_X + 10, TARGET_BTN_SAVE_Y + 10, 44000);
    app.update(44000);
    input.injectTouch(false, 0, 0, 44080);
    app.update(44080);
    ASSERT_TRUE(targetMgr.getCount() == 1);
    ASSERT_TRUE(app.getUiMode() == UiMode::TargetList);

    input.injectTouch(true, TARGET_BTN_CANCEL_X - 10, TARGET_BTN_CANCEL_Y + TARGET_BTN_CANCEL_H + 6, 44250);
    app.update(44250);
    input.injectTouch(false, 0, 0, 44330);
    app.update(44330);
    app.update(44460); // >= 120 ms pendingModalButtonRelease_
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);

    // 16. CLI 'target save <name>' updates preset label and refreshes active target label
    app.setTargetGrid("CM98bb", 45000);
    ASSERT_TRUE(app.resolveTargetLabel(app.getTargetGrid()) == nullptr);
    cli.executeCommand("target save MY SUMMIT");
    ASSERT_TRUE(app.resolveTargetLabel(app.getTargetGrid()) != nullptr);
    ASSERT_STR_EQ(app.resolveTargetLabel(app.getTargetGrid()), "MY SUMMIT");

    // 17. Voice-dictated target preset commands ('target add <phonetics> <label>', 'target del one', 'target del <phonetics>')
    cli.executeCommand("target clear");
    cli.executeCommand("target add charlie mike 87 victor uniform MT DIABLO");
    cli.executeCommand("target add charlie mike nine seven bravo echo UMUNHUM");
    ASSERT_TRUE(targetMgr.getCount() == 2);
    ASSERT_TRUE(targetMgr.findByGrid("CM87vu") != nullptr);
    ASSERT_STR_EQ(targetMgr.findByGrid("CM87vu")->label, "MT DIABLO");
    ASSERT_TRUE(targetMgr.findByGrid("CM97be") != nullptr);

    cli.executeCommand("target del one");
    ASSERT_TRUE(targetMgr.getCount() == 1);

    // 18. Delete remaining preset by phonetic grid
    if (targetMgr.findByGrid("CM87vu") != nullptr) {
        cli.executeCommand("target del charlie mike 87 victor uniform");
    } else {
        cli.executeCommand("target del charlie mike nine seven bravo echo");
    }
    ASSERT_TRUE(targetMgr.isEmpty());

    PASS();
}

void test_target_preset_review_fixes() {
    TEST("Target preset review fixes: BLE list streaming, modal guards, row width, punctuation, corrupt NVS");

    TargetPresetManager::resetHostStorage();
    Board board;
    DisplayUi ui;
    InputManager input;
    GpsManager gps;
    Calibration cal;
    GpsSimulator sim;
    RoverLogManager roverLog;
    QsoLogManager qsoLog;
    TargetPresetManager targetMgr;
    BleSerialManager ble;
    SerialCli cli(gps, cal, sim, &roverLog, &ble, &qsoLog, &targetMgr);
    AppController app(board, ui, input, gps, cal, sim, cli, &roverLog, &ble, &qsoLog, &targetMgr);

    app.begin();
    GeoPoint here;
    ASSERT_TRUE(gridToGeoPoint("CM87wa", here));
    app.setCurrentPosition(here);

    // 1. FormatPresetRow width <= 27 chars at index 499 and distKm >= 1000
    char rowBuf[48];
    GeoPoint farPt;
    ASSERT_TRUE(gridToGeoPoint("FN31pr", farPt)); // ~4000+ km from CM87wa
    TargetPreset farPreset("FN31pr", "LONG SUMMIT NAME", 10, 100);
    TargetListModal::formatPresetRow(499, farPreset, here, true, rowBuf, sizeof(rowBuf));
    ASSERT_TRUE(std::strlen(rowBuf) <= 27);
    ASSERT_TRUE(std::strncmp(rowBuf, "500. FN31pr ", 12) == 0);

    // 2. Voice punctuation variants: trailing periods & leading comma before label
    cli.executeCommand("target add charlie mike 87 victor uniform, mt diablo");
    ASSERT_TRUE(targetMgr.getCount() == 1);
    ASSERT_STR_EQ(targetMgr.findByGrid("CM87vu")->label, "mt diablo");
    cli.executeCommand("target list.");
    cli.executeCommand("target del 1.");
    ASSERT_TRUE(targetMgr.isEmpty());
    cli.executeCommand("target add CM97be UMUNHUM");
    cli.executeCommand("target clear.");
    ASSERT_TRUE(targetMgr.isEmpty());

    // 3. [ CLOSE ] followed by [ USE ] within 120 ms does not leave stale Cancel pending
    targetMgr.addOrUpdatePreset("CM87vu", "DIABLO", 100);
    UserEvent evOpen, evCancel, evLoad;
    evOpen.type = UserEventType::LongPressTargetGridTriggered;
    evCancel.type = UserEventType::CancelModalTriggered;
    evLoad.type = UserEventType::LoadTargetTriggered;

    app.handleUserEvent(evOpen, 1000);
    app.handleUserEvent(evCancel, 1020);
    app.handleUserEvent(evLoad, 1050); // Exits to Normal before 120 ms timer
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    // Re-open Calibration modal before 1140 ms and verify stale Cancel does NOT close it
    UserEvent evCal;
    evCal.type = UserEventType::TouchCalibrationPill;
    app.handleUserEvent(evCal, 1080);
    ASSERT_TRUE(app.getUiMode() == UiMode::Calibrating);
    app.update(1200);
    ASSERT_TRUE(app.getUiMode() == UiMode::Calibrating);
    app.handleUserEvent(evCancel, 1210);
    app.update(1350);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);

    // 4. CLI 'target <grid>' in Rover Mode while TargetList is open does not clobber UiMode
    app.startRoverMode(2000);
    ASSERT_TRUE(app.isRoverMode());
    app.handleUserEvent(evOpen, 2100);
    ASSERT_TRUE(app.getUiMode() == UiMode::TargetList);
    cli.executeCommand("target CM97be");
    ASSERT_TRUE(!app.isRoverMode());
    ASSERT_TRUE(app.getUiMode() == UiMode::TargetList); // Modal remains active

    // 5. CLI 'target max 10' / 'target del' while TargetList is open clamps selection
    for (int i = 0; i < 15; ++i) {
        char g[7];
        std::snprintf(g, sizeof(g), "CM8%duu", i % 10);
        if (i >= 10) std::snprintf(g, sizeof(g), "CM9%duu", i - 10);
        targetMgr.addOrUpdatePreset(g, "TEST", static_cast<uint32_t>(i + 1));
    }
    UserEvent evCw;
    evCw.type = UserEventType::RotateClockwise;
    for (int i = 0; i < 14; ++i) {
        app.handleUserEvent(evCw, 2200 + i);
    }
    ASSERT_TRUE(app.getSelectedPresetIndex() == 14);
    cli.executeCommand("target max 10");
    ASSERT_TRUE(targetMgr.getCount() == 10);
    ASSERT_TRUE(app.getSelectedPresetIndex() < 10);
    cli.executeCommand("target clear");
    ASSERT_TRUE(app.getSelectedPresetIndex() == 0);
    ASSERT_TRUE(app.getPresetScrollOffset() == 0);
    app.handleUserEvent(evCancel, 2300);
    app.update(2450);

    // 6. BLE 'target list' with 350 presets streams without dropping bytes
    targetMgr.setMaxTargets(350, true);
    for (int i = 0; i < 350; ++i) {
        char g[7];
        g[0] = 'C';
        g[1] = static_cast<char>('A' + (i / 200));
        g[2] = static_cast<char>('0' + ((i / 20) % 10));
        g[3] = static_cast<char>('0' + (i % 10));
        g[4] = 'a';
        g[5] = static_cast<char>('a' + ((i / 10) % 2));
        g[6] = '\0';
        targetMgr.addOrUpdatePreset(g, "BLE TEST", static_cast<uint32_t>(i + 1));
    }
    ASSERT_TRUE(targetMgr.getCount() == 350);

    ble.setConnected(true);
    ble.setSubscribed(true);
    ble.setMtu(128);
    ble.clearTxBuffer();

    ble.simulateRx("target list\n", 12);
    for (int tick = 0; tick < 400; ++tick) {
        cli.update(3000 + tick * 10);
    }
    const std::string &bleOut = ble.getTxBuffer();
    ASSERT_TRUE(ble.getTxDroppedBytes() == 0);
    ASSERT_TRUE(bleOut.find("=== Saved Target Presets (350/350) ===") != std::string::npos);
    ASSERT_TRUE(bleOut.find("#350:") != std::string::npos);
    ASSERT_TRUE(bleOut.find("===================================") != std::string::npos);

    // 7. Corrupt NVS entry recovery on loadFromNvs()
    NvsListStore<TargetPreset> rawStore(TARGET_LOG_NAMESPACE, TARGET_LOG_KEY_COUNT, 't');
    TargetPreset corrupt("ZZ99zz", "BAD", 5, 50); // Z > R, invalid Maidenhead
    rawStore.putSlot(0, corrupt);
    targetMgr.loadFromNvs();
    ASSERT_TRUE(targetMgr.getCount() == 349);
    ASSERT_TRUE(targetMgr.findByGrid("ZZ99zz") == nullptr);

    PASS();
}

void test_migrated_nvs_stores() {
    TEST("Migrated NvsConfig/NvsListStore paths for RoverLogManager and QsoLogManager");

    // 1. RoverLogManager explicit max_stops flag, truncation, popLastStop, and reload
    RoverLogManager::resetHostStorage();
    ASSERT_TRUE(!RoverLogManager::isHostStorageMaxStopsExplicit());
    ASSERT_TRUE(RoverLogManager::getHostStorageCount() == 0);

    RoverLogManager r1;
    r1.begin();
    r1.setMaxStops(12, true);
    ASSERT_TRUE(RoverLogManager::isHostStorageMaxStopsExplicit());
    ASSERT_TRUE(RoverLogManager::getHostStorageMaxStops() == 12);

    for (int i = 0; i < 14; ++i) {
        char grid[9];
        snprintf(grid, sizeof(grid), "CM87wa%02d", i);
        r1.appendStop(RoverStop(1000 + i, 37.0 + i * 0.01, -122.0, grid, 20.0f, true));
    }
    ASSERT_TRUE(r1.getStopCount() == 12);
    ASSERT_TRUE(RoverLogManager::getHostStorageCount() == 12);
    ASSERT_STR_EQ(r1.getStop(0)->grid, "CM87wa02");
    ASSERT_STR_EQ(r1.getLastStop()->grid, "CM87wa13");

    ASSERT_TRUE(r1.popLastStop());
    ASSERT_TRUE(RoverLogManager::getHostStorageCount() == 11);

    RoverLogManager r2;
    r2.begin();
    ASSERT_TRUE(r2.getMaxStops() == 12);
    ASSERT_TRUE(r2.getStopCount() == 11);
    ASSERT_STR_EQ(r2.getStop(0)->grid, "CM87wa02");
    ASSERT_STR_EQ(r2.getLastStop()->grid, "CM87wa12");

    r2.setMaxStops(10, true);
    ASSERT_TRUE(r2.getStopCount() == 10);
    ASSERT_TRUE(RoverLogManager::getHostStorageCount() == 10);
    ASSERT_STR_EQ(r2.getStop(0)->grid, "CM87wa03");

    r2.clearHistory();
    ASSERT_TRUE(RoverLogManager::getHostStorageCount() == 0);

    // 2. QsoLogManager ring-buffer rollover persistence, O(1) head-delete, middle-delete, popLastQso
    QsoLogManager::resetHostStorage();
    QsoLogManager q1;
    q1.begin();
    q1.setMaxQsos(10, true);
    q1.setDefaultBand("24 GHz", true);
    q1.setMyCall("K6MG/R", true);
    q1.setCardTimeoutSec(15, true);

    for (int i = 0; i < 15; ++i) {
        char call[12];
        snprintf(call, sizeof(call), "W%dAW", i);
        q1.appendQso(QsoEntry(2000 + i, call, "10 GHz", 10368100, "CM87wa", "CM88qk", 10.0f + i, 90.0f));
    }
    ASSERT_TRUE(q1.getQsoCount() == 10);
    ASSERT_TRUE(QsoLogManager::getHostStorageCount() == 10);

    // Reload from ring-buffered NVS (nvsHead_ == 5)
    QsoLogManager q2;
    q2.begin();
    ASSERT_TRUE(q2.getMaxQsos() == 10);
    ASSERT_STR_EQ(q2.getDefaultBand().c_str(), "24 GHz");
    ASSERT_STR_EQ(q2.getMyCall().c_str(), "K6MG/R");
    ASSERT_TRUE(q2.getCardTimeoutSec() == 15);
    ASSERT_TRUE(q2.getQsoCount() == 10);
    ASSERT_STR_EQ(q2.getQso(0)->callsign, "W5AW");
    ASSERT_STR_EQ(q2.getQso(9)->callsign, "W14AW");

    // O(1) delete of oldest entry (index 1) after rollover, then reload
    ASSERT_TRUE(q2.deleteQsoByIndex(1));
    ASSERT_TRUE(q2.getQsoCount() == 9);
    QsoLogManager q3;
    q3.begin();
    ASSERT_TRUE(q3.getQsoCount() == 9);
    ASSERT_STR_EQ(q3.getQso(0)->callsign, "W6AW");
    ASSERT_STR_EQ(q3.getQso(8)->callsign, "W14AW");

    // Middle delete (index 4 -> W9AW) with trailing shift, then reload
    ASSERT_TRUE(q3.deleteQsoByIndex(4));
    QsoLogManager q4;
    q4.begin();
    ASSERT_TRUE(q4.getQsoCount() == 8);
    ASSERT_STR_EQ(q4.getQso(2)->callsign, "W8AW");
    ASSERT_STR_EQ(q4.getQso(3)->callsign, "W10AW");

    // popLastQso after rollover, then reload
    ASSERT_TRUE(q4.popLastQso());
    QsoLogManager q5;
    q5.begin();
    ASSERT_TRUE(q5.getQsoCount() == 7);
    ASSERT_STR_EQ(q5.getLastQso()->callsign, "W13AW");

    // 3. Legacy unversioned QsoEntry fallback & CRC corruption rejection
    QsoLogManager::resetHostStorage();
    QsoEntry legacyQso(3000, "N6LEGACY", "10 GHz", 10368100, "CM87wa", "CM88qk", 50.0f, 180.0f);
    QsoLogManager::seedHostRawSlot(0, &legacyQso, sizeof(QsoEntry), 2, 0);
    uint8_t corruptBuf[sizeof(QsoEntry) + 8]; // sizeof(NvsQsoRecord) with bad magic/CRC
    std::memset(corruptBuf, 0xAA, sizeof(corruptBuf));
    QsoLogManager::seedHostRawSlot(1, corruptBuf, sizeof(corruptBuf), 3, 0);
    // Older 62-byte NvsQsoRecord (same size as new QsoEntry) with kNvsQsoMagic must NOT misparse as legacy QsoEntry
    uint8_t oldVersionedBuf[sizeof(QsoEntry)] = {0};
    uint32_t oldMagic = 0x51534F31u;
    std::memcpy(oldVersionedBuf, &oldMagic, sizeof(oldMagic));
    QsoLogManager::seedHostRawSlot(2, oldVersionedBuf, sizeof(oldVersionedBuf), 3, 0);

    QsoLogManager qLegacy;
    qLegacy.begin();
    ASSERT_TRUE(qLegacy.getQsoCount() == 1);
    ASSERT_STR_EQ(qLegacy.getQso(0)->callsign, "N6LEGACY");

    PASS();
}

void test_audit_hardening_regressions() {
    TEST("Audit hardening: rollover timers, BLE probe cleanup, strict CLI, NVS sanitization, hold throttle");

    // 1. Rollover-safe rover warning timer in AppController
    {
        RoverLogManager::resetHostStorage();
        Board board;
        DisplayUi ui;
        InputManager input;
        GpsManager gps;
        Calibration cal;
        GpsSimulator sim;
        SerialCli cli(gps, cal, sim);
        AppController app(board, ui, input, gps, cal, sim, cli);
        app.begin();
        app.setCurrentPosition(GeoPoint(37.75, -122.45, true));
        unsigned long nearRollover = 0xFFFFFF00UL;
        app.startRoverMode(nearRollover);
        ASSERT_TRUE(app.isRoverMode());
        app.startRoverMode(nearRollover + 100UL); // duplicate start triggers warning
        ASSERT_TRUE(app.isRoverWarningActive(nearRollover + 100UL));
        ASSERT_TRUE(app.isRoverWarningActive(nearRollover + 1000UL)); // wraps past 0
        ASSERT_TRUE(!app.isRoverWarningActive(nearRollover + 100UL + ROVER_WARNING_DURATION_MS + 10UL));
    }

    // 2. SerialCli ble suffix error prompt, BLE disconnect cleanup, and strict numeric parsing
    {
        GpsManager gps;
        Calibration cal;
        GpsSimulator sim;
        BleSerialManager ble;
        SerialCli cli(gps, cal, sim, nullptr, &ble);
        std::string out;
        cli.setOutputHandler([](const char *s, void *ctx) {
            static_cast<std::string*>(ctx)->append(s);
        }, &out);

        cli.executeCommand("ble suffix 12345678901234567", 100, CLI_SOURCE_USB);
        ASSERT_TRUE(out.find("[BLE ERROR]") != std::string::npos);
        ASSERT_TRUE(out.size() >= 2 && out.substr(out.size() - 2) == "> ");

        out.clear();
        cal.setOffset(12.5f, false);
        cli.executeCommand("cal foo", 110, CLI_SOURCE_USB);
        ASSERT_TRUE(out.find("[CAL ERROR]") != std::string::npos);
        ASSERT_NEAR(cal.getOffset(), 12.5f, 0.01f);

        out.clear();
        cli.executeCommand("gps config baseline abc", 120, CLI_SOURCE_USB);
        ASSERT_TRUE(out.find("[GPS ERROR]") != std::string::npos);
        ASSERT_TRUE(gps.getTxState() == GpsTxState::Unknown);

        out.clear();
        RoverLogManager rlog;
        cli.setRoverLogManager(&rlog);
        cli.executeCommand("rover max abc", 130, CLI_SOURCE_USB);
        ASSERT_TRUE(out.find("[ROVER ERROR]") != std::string::npos);

        out.clear();
        cli.executeCommand("sim hdg nope", 140, CLI_SOURCE_USB);
        ASSERT_TRUE(out.find("[SIM ERROR]") != std::string::npos);

        out.clear();
        cli.executeCommand("sim rover nope", 150, CLI_SOURCE_USB);
        ASSERT_TRUE(out.find("[SIM ERROR]") != std::string::npos);

        // Reverse help syntax: "help <topic>" and "? <topic>"
        out.clear();
        cli.executeCommand("help rover", 160, CLI_SOURCE_USB);
        ASSERT_TRUE(out.find("Rover Mode Serial Commands") != std::string::npos);

        out.clear();
        cli.executeCommand("help gps", 165, CLI_SOURCE_USB);
        ASSERT_TRUE(out.find("GPS Receiver Commands") != std::string::npos);

        out.clear();
        cli.executeCommand("help target", 170, CLI_SOURCE_USB);
        ASSERT_TRUE(out.find("Target Preset Commands") != std::string::npos);

        out.clear();
        cli.executeCommand("help log", 175, CLI_SOURCE_USB);
        ASSERT_TRUE(out.find("Contest QSO Logging Commands") != std::string::npos);

        out.clear();
        cli.executeCommand("help cal", 180, CLI_SOURCE_USB);
        ASSERT_TRUE(out.find("Antenna Calibration Commands") != std::string::npos);

        out.clear();
        cli.executeCommand("help sim", 185, CLI_SOURCE_USB);
        ASSERT_TRUE(out.find("GPS Simulation Commands") != std::string::npos);

        out.clear();
        cli.executeCommand("? ble", 190, CLI_SOURCE_USB);
        ASSERT_TRUE(out.find("Usage: ble") != std::string::npos);

        // BLE disconnect while gps audit probe is pending should cancel pending BLE audit
        ble.setConnected(true);
        ble.setSubscribed(true);
        cli.executeCommand("gps check", 200, CLI_SOURCE_BLE);
        ASSERT_TRUE(gps.getTxState() == GpsTxState::Probing);
        ble.flushTx();
        ble.clearTxBuffer();
        cli.handleBleConnectionChanged(false);
        gps.feedSentence("<OK", 250);
        ble.flushTx();
        ASSERT_TRUE(ble.getTxBuffer().find("[GPS AUDIT]") == std::string::npos);
    }

    // 3. Calibration & RoverLogManager NVS sanitization
    {
        NvsConfig::resetHostStorage("compass");
        NvsConfig("compass").putFloat("cal_offset", std::numeric_limits<float>::quiet_NaN());
        Calibration cal;
        cal.begin();
        ASSERT_NEAR(cal.getOffset(), 0.0f, 0.001f);

        RoverLogManager::resetHostStorage();
        NvsListStore<RoverStop> store(ROVER_LOG_NAMESPACE, ROVER_LOG_KEY_COUNT, 's');
        RoverStop badStop(100, std::numeric_limits<double>::quiet_NaN(), -122.0, "CM87wa00", 0.0f, false);
        RoverStop goodStop(200, 37.75, -122.45, "CM87wa00", 18.0f, true);
        goodStop.grid[8] = 'X'; // unterminated
        store.putHostRawSlot(0, &badStop, sizeof(badStop));
        store.putHostRawSlot(1, &goodStop, sizeof(goodStop));
        store.putCount(2);

        RoverLogManager rlog;
        rlog.begin();
        ASSERT_TRUE(rlog.getStopCount() == 1);
        ASSERT_TRUE(rlog.getStop(0)->grid[8] == '\0');
    }

    // 4. evaluateGpsStream(0) underflow guard when now < lastByteTime
    {
        GpsLinkVerdict v = evaluateGpsStream(0, 100, 1000, 1, 1, 0, true, true, BEARING_FIXED);
        ASSERT_TRUE(v == GPS_LINK_OK_FIXED);
    }

    // 5. InputManager hold-progress throttling
    {
        InputManager im;
        im.setUiMode(UiMode::Calibrating);
        im.injectTouch(true, 200, 300, 1000);
        int progressEvents = 0;
        bool committed = false;
        for (unsigned long t = 1005; t <= 2505; t += 5) {
            im.injectTouch(true, 200, 300, t);
            UserEvent ev;
            while (im.pollEvent(ev)) {
                if (ev.type == UserEventType::HoldSaveButtonProgress) progressEvents++;
                if (ev.type == UserEventType::SaveButtonCommitted) committed = true;
            }
        }
        ASSERT_TRUE(committed);
        ASSERT_TRUE(progressEvents > 0 && progressEvents <= 40);
    }

    PASS();
}

void test_serial_cli_factory_reset() {
    TEST("SerialCli factory reset requires 'yes', aborts on 'y', and wipes all NVS managers");
    NvsConfig::resetHostStorage();
    RoverLogManager::resetHostStorage();
    QsoLogManager::resetHostStorage();
    TargetPresetManager::resetHostStorage();
    BleSerialManager::resetHostStorage();
    Calibration::resetHostStorage();

    GpsManager gm;
    Calibration cal;
    cal.begin();
    cal.setOffset(12.5f, true);

    GpsSimulator sim;
    RoverLogManager roverMgr;
    roverMgr.begin();
    roverMgr.setMaxStops(25, true);
    roverMgr.appendStop(RoverStop(1000, 38.0, -122.0, "CM87wa", 0.0f, true));

    BleSerialManager ble;
    ble.begin();
    ble.setDeviceSuffix("Summit1", true);

    QsoLogManager qsoMgr;
    qsoMgr.begin();
    qsoMgr.setMaxQsos(50, true);
    qsoMgr.setMyCall("K6MG", true);
    qsoMgr.setDefaultBand("24 GHz", true);
    qsoMgr.setCardTimeoutSec(12, true);
    QsoEntry q;
    std::snprintf(q.callsign, sizeof(q.callsign), "W6OP");
    std::snprintf(q.band, sizeof(q.band), "10 GHz");
    std::snprintf(q.my_grid, sizeof(q.my_grid), "CM87wa");
    std::snprintf(q.his_grid, sizeof(q.his_grid), "CM88qk");
    qsoMgr.appendQso(q);

    TargetPresetManager targetMgr;
    targetMgr.begin();
    targetMgr.setMaxTargets(40, true);
    targetMgr.addOrUpdatePreset("CM87vu", "Mt Diablo", 1000);

    SerialCli cli(gm, cal, sim, &roverMgr, &ble, &qsoMgr, &targetMgr);
    cli.begin();

    std::string cliOutput;
    cli.setOutputHandler([](const char *str, void *ctx) {
        *static_cast<std::string*>(ctx) += str;
    }, &cliOutput);

    bool restartCalled = false;
    cli.setRestartCallback([](void *ctx) {
        *static_cast<bool*>(ctx) = true;
    }, &restartCalled);

    // 1. 'y' must NOT confirm — only full 'yes'
    cliOutput.clear();
    cli.executeCommand("factory reset");
    ASSERT_TRUE(cliOutput.find("Type 'yes'") != std::string::npos);

    cliOutput.clear();
    cli.executeCommand("y");
    ASSERT_TRUE(cliOutput.find("aborted") != std::string::npos);
    ASSERT_TRUE(!restartCalled);
    ASSERT_NEAR(cal.getOffset(), 12.5f, 1e-4f);
    ASSERT_TRUE(roverMgr.getStopCount() == 1);
    ASSERT_TRUE(qsoMgr.getQsoCount() == 1);
    ASSERT_TRUE(targetMgr.getCount() == 1);
    ASSERT_TRUE(std::strcmp(ble.getDeviceSuffix(), "Summit1") == 0);

    // 2. Full 'yes' wipes everything and triggers restart
    cliOutput.clear();
    cli.executeCommand("factory reset");
    cliOutput.clear();
    cli.executeCommand("YES");
    ASSERT_TRUE(restartCalled);
    ASSERT_TRUE(cliOutput.find("Factory reset complete") != std::string::npos);

    ASSERT_NEAR(cal.getOffset(), 0.0f, 1e-4f);
    ASSERT_TRUE(std::strcmp(ble.getDeviceSuffix(), "test") == 0);
    ASSERT_TRUE(roverMgr.getStopCount() == 0);
    ASSERT_TRUE(roverMgr.getMaxStops() == DEFAULT_MAX_ROVER_STOPS);
    ASSERT_TRUE(qsoMgr.getQsoCount() == 0);
    ASSERT_TRUE(qsoMgr.getMaxQsos() == DEFAULT_MAX_QSOS);
    ASSERT_TRUE(qsoMgr.getMyCall() == DEFAULT_QSO_MY_CALL);
    ASSERT_TRUE(qsoMgr.getDefaultBand() == DEFAULT_QSO_BAND);
    ASSERT_TRUE(qsoMgr.getCardTimeoutSec() == DEFAULT_QSO_CARD_TIMEOUT_S);
    ASSERT_TRUE(targetMgr.getCount() == 0);
    ASSERT_TRUE(targetMgr.getMaxTargets() == DEFAULT_MAX_TARGET_PRESETS);

    // Re-begin from host NVS to verify defaults persist
    QsoLogManager qsoReload;
    qsoReload.begin();
    ASSERT_TRUE(qsoReload.getQsoCount() == 0);
    ASSERT_TRUE(qsoReload.getMaxQsos() == DEFAULT_MAX_QSOS);
    ASSERT_TRUE(qsoReload.getMyCall() == DEFAULT_QSO_MY_CALL);

    // 3. BLE-sourced factory reset with duplicate "Yes\r\nYes\r\n" in one RX burst:
    //    must flush completion notice, invoke prepareRestartCb before restartCb,
    //    disconnect BLE, and NOT emit "Unknown command: 'Yes'".
    cli.begin();
    cliOutput.clear();
    ble.clearTxBuffer();
    ble.setConnected(true);
    ble.setSubscribed(true);

    int prepareOrder = 0;
    int restartOrder = 0;
    int orderCounter = 0;
    int restartCount = 0;
    struct ResetOrderCtx {
        int *order;
        int *counter;
        int *count;
    };
    ResetOrderCtx prepCtx{&prepareOrder, &orderCounter, nullptr};
    ResetOrderCtx restCtx{&restartOrder, &orderCounter, &restartCount};
    cli.setPrepareRestartCallback([](void *ctx) {
        auto *c = static_cast<ResetOrderCtx*>(ctx);
        *(c->order) = ++(*(c->counter));
    }, &prepCtx);
    cli.setRestartCallback([](void *ctx) {
        auto *c = static_cast<ResetOrderCtx*>(ctx);
        *(c->order) = ++(*(c->counter));
        ++(*(c->count));
    }, &restCtx);

    const char *bleCmd = "factory reset\r\n";
    ble.handleRxData(bleCmd, std::strlen(bleCmd));
    cli.update(100);
    ble.flushTx();
    ASSERT_TRUE(ble.getTxBuffer().find("Type 'yes'") != std::string::npos);

    cliOutput.clear();
    ble.clearTxBuffer();
    const char *dupYes = "Yes\r\nYes\r\n";
    ble.handleRxData(dupYes, std::strlen(dupYes));
    cli.update(200);

    ASSERT_TRUE(restartCount == 1);
    ASSERT_TRUE(prepareOrder == 1);
    ASSERT_TRUE(restartOrder == 2);
    ASSERT_TRUE(!ble.isConnected());
    ASSERT_TRUE(ble.getTxBuffer().find("Factory reset complete") != std::string::npos);
    ASSERT_TRUE(ble.getTxBuffer().find("Unknown command") == std::string::npos);
    ASSERT_TRUE(cliOutput.find("Unknown command") == std::string::npos);

    PASS();
}

void test_ksxt_altitude_status_display() {
    TEST("KSXT altitude parsing, GpsManager storage, and status/rover status CLI display");

    double alt = 0.0;
    const char *ksxt_full = "$KSXT,20261024185730.00,-122.41940000,37.77490000,2100.00,299.22,-67.03,190.28,0.022,,1,3,46,28*27";
    ASSERT_TRUE(parseKsxtAltitude(ksxt_full, alt));
    ASSERT_NEAR(alt, 2100.0, 1e-4);

    // Negative altitude (below sea level) should parse cleanly
    const char *ksxt_neg = "$KSXT,20261024185730.00,-116.76670000,36.23000000,-85.50,180.00,0.00,0.00,0.000,,1,3,12,12*00";
    ASSERT_TRUE(parseKsxtAltitude(ksxt_neg, alt));
    ASSERT_NEAR(alt, -85.5, 1e-4);

    // Invalid posQuality == 0 or empty altitude field should be rejected
    const char *ksxt_no_pos = "$KSXT,20261024185730.00,116.23662400,40.07897925,68.3830,299.22,-67.03,190.28,0.022,,0,0,0,0*27";
    ASSERT_TRUE(!parseKsxtAltitude(ksxt_no_pos, alt));
    const char *ksxt_empty_alt = "$KSXT,20261024185730.00,116.23662400,40.07897925,,299.22,-67.03,190.28,0.022,,1,3,46,28*27";
    ASSERT_TRUE(!parseKsxtAltitude(ksxt_empty_alt, alt));

    // GpsManager + SerialCli status and rover status output
    GpsManager gm;
    Calibration cal;
    GpsSimulator sim;
    gm.setSimulator(&sim);
    SerialCli cli(gm, cal, sim);

    std::string cliOut;
    cli.setOutputHandler([](const char *s, void *ctx) {
        static_cast<std::string*>(ctx)->append(s);
    }, &cliOut);

    // Before KSXT altitude arrives, Elevation line is omitted
    gm.feedSentence("$GNGLL,3746.4940,N,12225.1640,W,120000.00,A,A*70", 1000);
    cliOut.clear();
    cli.executeCommand("status", 1100);
    ASSERT_TRUE(cliOut.find("Elevation:") == std::string::npos);

    // Feed KSXT with 2100.00 m altitude
    char ksxtBuf[256];
    GpsSimulator::generateKsxt(ksxtBuf, sizeof(ksxtBuf), "20261122180000.00",
                               37.7749, -122.4194, 90.0, BEARING_FIXED, 2100.0);
    gm.feedSentence(ksxtBuf, 1200);
    ASSERT_TRUE(gm.hasAltitude());
    ASSERT_NEAR(gm.getAltitudeMeters(), 2100.0, 1e-2);

    cliOut.clear();
    cli.executeCommand("status", 1250);
    ASSERT_TRUE(cliOut.find("- Elevation:            2100.0 m (6890 ft)") != std::string::npos);
    // Verify Data Fix Status -> Link Status -> Message Streams section ordering
    size_t fixPos = cliOut.find("Data Fix Status:");
    size_t linkPos = cliOut.find("Link Status:");
    size_t msgPos = cliOut.find("Message Streams:");
    size_t bytesPos = cliOut.find("- Total Bytes:");
    ASSERT_TRUE(fixPos != std::string::npos && linkPos != std::string::npos && msgPos != std::string::npos);
    ASSERT_TRUE(fixPos < linkPos && linkPos < msgPos);
    ASSERT_TRUE(bytesPos != std::string::npos && bytesPos > msgPos);

    cliOut.clear();
    cli.executeCommand("rover status", 1300);
    ASSERT_TRUE(cliOut.find("Elevation:        2100.0 m (6890 ft)") != std::string::npos);

    PASS();
}

void test_display_brightness_cli_and_nvs() {
    TEST("Display brightness CLI command, PWM mapping, and NVS persistence");
    NvsConfig::resetHostStorage();

    ASSERT_TRUE(Board::percentToPwm(0) == 0);
    ASSERT_TRUE(Board::percentToPwm(50) == 128);
    ASSERT_TRUE(Board::percentToPwm(100) == 255);
    ASSERT_TRUE(Board::percentToPwm(150) == 255);

    Board board;
    DisplayUi ui;
    InputManager input;
    GpsManager gps;
    Calibration cal;
    GpsSimulator sim;
    SerialCli cli(gps, cal, sim);
    AppController app(board, ui, input, gps, cal, sim, cli);

    std::string cliOut;
    cli.setOutputHandler([](const char *str, void *ctx) {
        if (str && ctx) *static_cast<std::string*>(ctx) += str;
    }, &cliOut);

    app.begin();
    ASSERT_TRUE(board.getBacklightPercent() == 95);
    ASSERT_TRUE(board.getLastPwmBrightness() == Board::percentToPwm(95));

    cliOut.clear();
    cli.executeCommand("brightness", 1000);
    ASSERT_TRUE(cliOut.find("[DISPLAY] Brightness: 95%") != std::string::npos);

    cliOut.clear();
    cli.executeCommand("brightness 40", 1100);
    ASSERT_TRUE(cliOut.find("[DISPLAY] Brightness set to 40%") != std::string::npos);
    ASSERT_TRUE(board.getBacklightPercent() == 40);
    ASSERT_TRUE(board.getLastPwmBrightness() == Board::percentToPwm(40));

    // Verify NVS persistence across Board::init()
    Board reloadedBoard;
    reloadedBoard.init();
    ASSERT_TRUE(reloadedBoard.getBacklightPercent() == 40);
    ASSERT_TRUE(reloadedBoard.getLastPwmBrightness() == Board::percentToPwm(40));

    // Optional '%' suffix and 0% boundary
    cliOut.clear();
    cli.executeCommand("brightness 0%", 1200);
    ASSERT_TRUE(cliOut.find("[DISPLAY] Brightness set to 0%") != std::string::npos);
    ASSERT_TRUE(board.getBacklightPercent() == 0);
    ASSERT_TRUE(board.getLastPwmBrightness() == 0);

    // Invalid inputs leave brightness unchanged
    cliOut.clear();
    cli.executeCommand("brightness 101", 1300);
    ASSERT_TRUE(cliOut.find("[DISPLAY ERROR]") != std::string::npos);
    ASSERT_TRUE(board.getBacklightPercent() == 0);

    cliOut.clear();
    cli.executeCommand("brightness -5", 1400);
    ASSERT_TRUE(cliOut.find("[DISPLAY ERROR]") != std::string::npos);
    ASSERT_TRUE(board.getBacklightPercent() == 0);

    cliOut.clear();
    cli.executeCommand("brightness abc", 1500);
    ASSERT_TRUE(cliOut.find("[DISPLAY ERROR]") != std::string::npos);
    ASSERT_TRUE(board.getBacklightPercent() == 0);

    NvsConfig::resetHostStorage();
    PASS();
}

void test_quick_settings_brightness_modal_and_long_press() {
    TEST("QuickSettings modal formatters, encoder long-press, live preview, and NVS commit");
    NvsConfig::resetHostStorage();

    // 1. Formatters and geometry helpers
    char buf[16];
    QuickSettingsModal::formatBrightnessText(95, buf, sizeof(buf));
    ASSERT_TRUE(std::strcmp(buf, " 95%") == 0);
    QuickSettingsModal::formatBrightnessText(0, buf, sizeof(buf));
    ASSERT_TRUE(std::strcmp(buf, "  0%") == 0);
    ASSERT_TRUE(QuickSettingsModal::getSliderFillWidth(0, 296) == 0);
    ASSERT_TRUE(QuickSettingsModal::getSliderFillWidth(50, 296) == 148);
    ASSERT_TRUE(QuickSettingsModal::getSliderFillWidth(100, 296) == 296);

    ASSERT_TRUE(QuickSettingsModal::isOkButtonTouched(QUICK_SETTINGS_OK_X + 10, QUICK_SETTINGS_OK_Y + 10));
    ASSERT_TRUE(!QuickSettingsModal::isOkButtonTouched(10, 10));
    ASSERT_TRUE(QuickSettingsModal::getBrightnessFromTouch(QUICK_SETTINGS_BAR_X, QUICK_SETTINGS_BAR_Y + 10) == 0);
    ASSERT_TRUE(QuickSettingsModal::getBrightnessFromTouch(QUICK_SETTINGS_BAR_X + QUICK_SETTINGS_BAR_W / 2, QUICK_SETTINGS_BAR_Y + 10) == 50);
    ASSERT_TRUE(QuickSettingsModal::getBrightnessFromTouch(QUICK_SETTINGS_BAR_X + QUICK_SETTINGS_BAR_W, QUICK_SETTINGS_BAR_Y + 10) == 100);
    ASSERT_TRUE(QuickSettingsModal::getBrightnessFromTouch(QUICK_SETTINGS_BAR_X + 50, 10) == -1);

    // 2. End-to-end AppController + InputManager long-press workflow
    Board board;
    DisplayUi ui;
    InputManager input;
    GpsManager gps;
    Calibration cal;
    GpsSimulator sim;
    SerialCli cli(gps, cal, sim);
    AppController app(board, ui, input, gps, cal, sim, cli);
    app.begin();

    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(board.getBacklightPercent() == 95);

    // Long-press bezel (hold >= ENCODER_LONG_PRESS_MS) opens QuickSettings
    input.injectEncoderButton(true, 1000);
    app.update(1000);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);

    input.injectEncoderButton(true, 1000 + ENCODER_LONG_PRESS_MS);
    app.update(1000 + ENCODER_LONG_PRESS_MS);
    ASSERT_TRUE(app.getUiMode() == UiMode::QuickSettings);

    // Release after long-press does NOT immediately dismiss QuickSettings
    input.injectEncoderButton(false, 1900);
    app.update(1900);
    ASSERT_TRUE(app.getUiMode() == UiMode::QuickSettings);

    // Rotate CCW twice (-10% -> 85%) gives live preview WITHOUT persisting to NVS yet
    input.injectEncoderStep(-1);
    input.injectEncoderStep(-1);
    app.update(2000);
    ASSERT_TRUE(board.getBacklightPercent() == 85);
    ASSERT_TRUE(NvsConfig("compass").getUShort("bkl_pct", 95) == 95);

    // Touch slider bar at 50% updates live preview and resets timeout
    input.injectTouch(true, QUICK_SETTINGS_BAR_X + QUICK_SETTINGS_BAR_W / 2, QUICK_SETTINGS_BAR_Y + 10, 4000);
    app.update(4000);
    input.injectTouch(false, 0, 0, 4050);
    app.update(4050);
    ASSERT_TRUE(board.getBacklightPercent() == 50);

    // Timeout before 6000 ms from last interaction does NOT dismiss
    app.update(9000);
    ASSERT_TRUE(app.getUiMode() == UiMode::QuickSettings);

    // Timeout >= QUICK_SETTINGS_TIMEOUT_MS commits to NVS and returns to Normal
    app.update(4000 + QUICK_SETTINGS_TIMEOUT_MS);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(NvsConfig("compass").getUShort("bkl_pct", 95) == 50);

    // Re-open via long-press, step +5% -> 55%, and confirm via single bezel press
    input.injectEncoderButton(true, 12000);
    input.injectEncoderButton(true, 12000 + ENCODER_LONG_PRESS_MS);
    input.injectEncoderButton(false, 12900);
    app.update(12900);
    ASSERT_TRUE(app.getUiMode() == UiMode::QuickSettings);

    input.injectEncoderStep(+1);
    app.update(13000);
    ASSERT_TRUE(board.getBacklightPercent() == 55);

    input.injectEncoderButton(true, 13100);
    input.injectEncoderButton(false, 13150);
    app.update(13150);
    ASSERT_TRUE(app.getUiMode() == UiMode::Normal);
    ASSERT_TRUE(NvsConfig("compass").getUShort("bkl_pct", 95) == 55);

    NvsConfig::resetHostStorage();
    PASS();
}

void test_heading_averaging_levels_ema_and_cli_nvs() {
    TEST("Heading averaging levels (Low/Med/High), dt/quality Circular EMA, pluggable seam, and cal avg CLI/NVS");
    NvsConfig::resetHostStorage();

    // 1. Low (raw): immediate step response
    CircularEmaFilter emaLow;
    emaLow.setAveragingLevel(HeadingAveragingLevel::Low);
    emaLow.push(10.0f, BEARING_FIXED, 1000);
    emaLow.push(50.0f, BEARING_FIXED, 1200);
    ASSERT_NEAR(emaLow.getFilteredAngle(), 50.0, 1e-3);

    // 2. Medium vs High damping on 0 -> 90 deg step at 5 Hz (dt = 200 ms)
    CircularEmaFilter emaMed;
    emaMed.setAveragingLevel(HeadingAveragingLevel::Medium);
    emaMed.seed(0.0f, 1000);
    emaMed.push(90.0f, BEARING_FIXED, 1200);
    double medAfterOneStep = emaMed.getFilteredAngle();
    ASSERT_TRUE(medAfterOneStep > 15.0 && medAfterOneStep < 45.0);

    CircularEmaFilter emaHigh;
    emaHigh.setAveragingLevel(HeadingAveragingLevel::High);
    emaHigh.seed(0.0f, 1000);
    emaHigh.push(90.0f, BEARING_FIXED, 1200);
    double highAfterOneStep = emaHigh.getFilteredAngle();
    ASSERT_TRUE(highAfterOneStep > 2.0 && highAfterOneStep < medAfterOneStep);

    // 3. Quality weighting: BEARING_FLOAT damps step more than BEARING_FIXED
    CircularEmaFilter emaFloat;
    emaFloat.setAveragingLevel(HeadingAveragingLevel::Medium);
    emaFloat.seed(0.0f, 1000);
    emaFloat.push(90.0f, BEARING_FLOAT, 1200);
    ASSERT_TRUE(emaFloat.getFilteredAngle() < medAfterOneStep);

    // 4. dt invariance: larger dt advances EMA further than shorter dt
    CircularEmaFilter emaSlowRate;
    emaSlowRate.setAveragingLevel(HeadingAveragingLevel::Medium);
    emaSlowRate.seed(0.0f, 1000);
    emaSlowRate.push(90.0f, BEARING_FIXED, 2000); // dt = 1.0 s
    ASSERT_TRUE(emaSlowRate.getFilteredAngle() > medAfterOneStep);

    // 5. predict() is a safe no-op in Open-Loop Circular EMA
    double beforePredict = emaSlowRate.getFilteredAngle();
    emaSlowRate.predict(45.0f, 0.1f, true);
    ASSERT_NEAR(emaSlowRate.getFilteredAngle(), beforePredict, 1e-6);

    // 6. Pluggable IAngleFilter seam on BearingFilter
    struct MockCustomFilter : public IAngleFilter {
        double val = 0.0;
        bool samples = false;
        HeadingAveragingLevel lvl = HeadingAveragingLevel::Medium;
        bool predicted = false;
        void reset() override { val = 0.0; samples = false; }
        void seed(float angleDeg, unsigned long) override { val = angleDeg; samples = true; }
        void push(float angleDeg, BearingQuality, unsigned long) override { val = angleDeg; samples = true; }
        void predict(float, float, bool) override { predicted = true; }
        double getFilteredAngle() const override { return val; }
        bool hasSamples() const override { return samples; }
        uint8_t sampleCount() const override { return samples ? 1 : 0; }
        void setAveragingLevel(HeadingAveragingLevel l) override { lvl = l; }
        HeadingAveragingLevel getAveragingLevel() const override { return lvl; }
        const char* getStrategyName() const override { return "MockKalman"; }
    } mockFilter;

    BearingFilter bf;
    bf.setFilterStrategy(&mockFilter);
    bf.push(15.0f, BEARING_FIXED, 1000);
    bf.predict(10.0f, 0.05f, true);
    ASSERT_TRUE(mockFilter.predicted);
    ASSERT_NEAR(bf.getRawHeading(), 285.0, 1e-3);
    ASSERT_TRUE(std::strcmp(bf.getStrategyName(), "MockKalman") == 0);
    bf.setOperatingMode(FilterOperatingMode::OpenLoop);
    ASSERT_TRUE(std::strcmp(bf.getStrategyName(), "Circular EMA") == 0);

    // 7. End-to-end SerialCli cal avg + NVS persistence via AppController::begin()
    Board board;
    DisplayUi ui;
    InputManager input;
    GpsManager gps;
    Calibration cal;
    GpsSimulator sim;
    SerialCli cli(gps, cal, sim);
    AppController app(board, ui, input, gps, cal, sim, cli);

    std::string cliOut;
    cli.setOutputHandler([](const char *str, void *ctx) {
        if (str && ctx) *static_cast<std::string*>(ctx) += str;
    }, &cliOut);

    app.begin();
    ASSERT_TRUE(gps.getBearingFilter().getAveragingLevel() == HeadingAveragingLevel::Medium);

    // Seed heading and verify runtime level change preserves heading continuity
    gps.setHeading(0.0f, BEARING_FIXED, 1000);
    double hdgBeforeSwitch = gps.getRawHeading();

    cliOut.clear();
    cli.executeCommand("cal avg", 1100);
    ASSERT_TRUE(cliOut.find("[CAL] Averaging: MEDIUM (Circular EMA, tau=0.8s)") != std::string::npos);

    cliOut.clear();
    cli.executeCommand("cal avg high", 1200);
    ASSERT_TRUE(cliOut.find("[CAL] Averaging set to HIGH (Circular EMA, tau=1.8s)") != std::string::npos);
    ASSERT_TRUE(gps.getBearingFilter().getAveragingLevel() == HeadingAveragingLevel::High);
    ASSERT_TRUE(gps.getBearingFilter().hasSamples());
    ASSERT_NEAR(gps.getRawHeading(), hdgBeforeSwitch, 1e-3);

    // Verify invalid argument rejected
    cliOut.clear();
    cli.executeCommand("cal avg bogus", 1300);
    ASSERT_TRUE(cliOut.find("[CAL ERROR] Usage: cal avg [low|med|high]") != std::string::npos);
    ASSERT_TRUE(gps.getBearingFilter().getAveragingLevel() == HeadingAveragingLevel::High);

    // Verify NVS persistence across fresh BearingFilter::begin()
    BearingFilter reloadedFilter;
    reloadedFilter.begin();
    ASSERT_TRUE(reloadedFilter.getAveragingLevel() == HeadingAveragingLevel::High);

    // Verify 'low' alias and 'cal' / 'status' output
    cliOut.clear();
    cli.executeCommand("cal avg low", 1400);
    ASSERT_TRUE(cliOut.find("LOW (Circular EMA, tau=0.0s)") != std::string::npos);

    cliOut.clear();
    cli.executeCommand("cal", 1500);
    ASSERT_TRUE(cliOut.find("Averaging     : LOW (Circular EMA, tau=0.0s)") != std::string::npos);

    cliOut.clear();
    cli.executeCommand("cal avg medium", 1600);
    ASSERT_TRUE(cliOut.find("MEDIUM (Circular EMA, tau=0.8s)") != std::string::npos);

    // Voice-friendly cal / averaging / offset aliases
    cliOut.clear();
    cli.executeCommand("calibrate average hi", 1700);
    ASSERT_TRUE(cliOut.find("HIGH (Circular EMA, tau=1.8s)") != std::string::npos);

    cliOut.clear();
    cli.executeCommand("calibration averaging lo", 1800);
    ASSERT_TRUE(cliOut.find("LOW (Circular EMA, tau=0.0s)") != std::string::npos);

    cliOut.clear();
    cli.executeCommand("cal filter normal", 1900);
    ASSERT_TRUE(cliOut.find("MEDIUM (Circular EMA, tau=0.8s)") != std::string::npos);

    cliOut.clear();
    cli.executeCommand("calibrate minus 3.5 degrees", 2000);
    ASSERT_TRUE(cliOut.find("[CAL] Offset set to  -3.5 deg") != std::string::npos);
    ASSERT_NEAR(cal.getOffset(), -3.5, 1e-3);

    cliOut.clear();
    cli.executeCommand("cal offset plus 2.5 deg", 2100);
    ASSERT_TRUE(cliOut.find("[CAL] Offset set to  +2.5 deg") != std::string::npos);
    ASSERT_NEAR(cal.getOffset(), 2.5, 1e-3);

    cliOut.clear();
    cli.executeCommand("calibrate zero", 2200);
    ASSERT_TRUE(cliOut.find("[CAL] Offset reset to 0.0 deg") != std::string::npos);
    ASSERT_NEAR(cal.getOffset(), 0.0, 1e-3);

    // Ensure 'callsign' does not accidentally dispatch to 'cal'
    cliOut.clear();
    cli.executeCommand("callsign", 2300);
    ASSERT_TRUE(cliOut.find("Unknown command") != std::string::npos);

    NvsConfig::resetHostStorage();
    PASS();
}

void test_variable_length_target_grids_and_migration() {
    TEST("Variable-length grids (6-12 chars), exact label match, ARRL dist, and NVS migration");

    // 1. Maidenhead 10- and 12-char round-trip and bearing precision
    double lat10 = 0.0, lon10 = 0.0;
    ASSERT_TRUE(gridToGeoPoint("CM97bl59ln", &lat10, &lon10));
    ASSERT_NEAR(lat10, 37.498177, 1e-5);
    ASSERT_NEAR(lon10, -121.871007, 1e-5);
    char rt10[11] = {0};
    ASSERT_TRUE(geoPointToGrid(lat10, lon10, rt10, 10));
    ASSERT_STR_EQ(rt10, "CM97BL59LN");

    double lat12 = 0.0, lon12 = 0.0;
    ASSERT_TRUE(gridToGeoPoint("CM97bl59ln47", &lat12, &lon12));
    char rt12[13] = {0};
    ASSERT_TRUE(geoPointToGrid(lat12, lon12, rt12, 12));
    ASSERT_STR_EQ(rt12, "CM97BL59LN47");

    // 2. ARRL contest distance stays strictly 6-char subsquare center-to-center
    ASSERT_NEAR(calculateArrlContestDistance("CM97ak23jf", "CM97bl59ln"),
                calculateArrlContestDistance("CM97ak", "CM97bl"), 1e-9);
    ASSERT_NEAR(calculateArrlContestDistance("CM97ak23", "CM97ak89"), 1.0, 1e-9);

    // 3. TargetPresetManager variable-length validation (6-12 even chars)
    ASSERT_TRUE(TargetPresetManager::isValidGrid("CM97bl"));
    ASSERT_TRUE(TargetPresetManager::isValidGrid("CM97bl59"));
    ASSERT_TRUE(TargetPresetManager::isValidGrid("CM97bl59ln"));
    ASSERT_TRUE(TargetPresetManager::isValidGrid("CM97bl59ln47"));
    ASSERT_TRUE(!TargetPresetManager::isValidGrid("CM97"));
    ASSERT_TRUE(!TargetPresetManager::isValidGrid("CM97bl5"));
    ASSERT_TRUE(!TargetPresetManager::isValidGrid("CM97bl59l"));
    ASSERT_TRUE(!TargetPresetManager::isValidGrid("CM97bl59ln4700"));

    char normVar[MAX_TARGET_GRID_LEN] = {0};
    ASSERT_TRUE(TargetPresetManager::normalizeGrid("cm97BL59LN", normVar, sizeof(normVar)));
    ASSERT_STR_EQ(normVar, "CM97bl59ln");

    // 4. Legacy 6-char NVS TargetPreset migration using getRawSlot
    TargetPresetManager::resetHostStorage();
    #pragma pack(push, 1)
    struct LegacyPresetBlob {
        char     grid[7];
        char     label[MAX_TARGET_LABEL_LEN];
        uint16_t useCount;
        uint32_t lastUsedTime;
    };
    #pragma pack(pop)
    NvsListStore<TargetPreset> rawLegacyStore(TARGET_LOG_NAMESPACE, TARGET_LOG_KEY_COUNT, 't');
    LegacyPresetBlob l1{};
    std::snprintf(l1.grid, sizeof(l1.grid), "%s", "CM87vu");
    std::snprintf(l1.label, sizeof(l1.label), "%s", "DIABLO");
    l1.useCount = 4;
    l1.lastUsedTime = 12345;
    LegacyPresetBlob l2{};
    std::snprintf(l2.grid, sizeof(l2.grid), "%s", "CM97be");
    std::snprintf(l2.label, sizeof(l2.label), "%s", "UMUNHUM");
    l2.useCount = 1;
    l2.lastUsedTime = 999;
    rawLegacyStore.putHostRawSlot(0, &l1, sizeof(l1));
    rawLegacyStore.putHostRawSlot(1, &l2, sizeof(l2));
    rawLegacyStore.putCount(2);

    TargetPresetManager migratedMgr;
    migratedMgr.begin();
    ASSERT_TRUE(migratedMgr.getCount() == 2);
    ASSERT_STR_EQ(migratedMgr.getPreset(0)->grid, "CM87vu");
    ASSERT_STR_EQ(migratedMgr.getPreset(0)->label, "DIABLO");
    ASSERT_TRUE(migratedMgr.getPreset(0)->useCount == 4);
    ASSERT_TRUE(migratedMgr.getPreset(0)->lastUsedTime == 12345);
    ASSERT_STR_EQ(migratedMgr.getPreset(1)->grid, "CM97be");
    // Reload again to verify slots were upgraded to new sizeof(TargetPreset)
    TargetPresetManager postUpgradeMgr;
    postUpgradeMgr.begin();
    ASSERT_TRUE(postUpgradeMgr.getCount() == 2);
    ASSERT_STR_EQ(postUpgradeMgr.getPreset(0)->grid, "CM87vu");

    // 5. End-to-end AppController + CLI: exact label match, bearing precision, ARRL distance, 6-char UI
    TargetPresetManager::resetHostStorage();
    Board board;
    DisplayUi ui;
    InputManager input;
    GpsManager gps;
    Calibration cal;
    GpsSimulator sim;
    RoverLogManager roverLog;
    QsoLogManager qsoLog;
    TargetPresetManager targetMgr;
    BleSerialManager ble;
    SerialCli cli(gps, cal, sim, &roverLog, &ble, &qsoLog, &targetMgr);
    AppController app(board, ui, input, gps, cal, sim, cli, &roverLog, &ble, &qsoLog, &targetMgr);
    app.begin();

    GeoPoint myPos;
    ASSERT_TRUE(gridToGeoPoint("CM97ak23jf", myPos));
    app.setCurrentPosition(myPos);

    std::string cliOut;
    cli.setOutputHandler([](const char *str, void *ctx) {
        auto *out = static_cast<std::string*>(ctx);
        if (out && str) out->append(str);
    }, &cliOut);

    // Preload 8-char and 10-char presets (including phonetic 10-char)
    cliOut.clear();
    cli.executeCommand("target add CM87wj26 BEACON26", 1000, CLI_SOURCE_USB);
    ASSERT_TRUE(cliOut.find("Added #1: CM87wj26 (BEACON26)") != std::string::npos);

    cliOut.clear();
    cli.executeCommand("target add charlie mike 97 bravo lima 59 lima november Allison", 1100, CLI_SOURCE_USB);
    ASSERT_TRUE(cliOut.find("Added #2: CM97bl59ln (Allison)") != std::string::npos);

    // target list aligns '-' and '(uses:' columns across 8- and 10-char grids
    cliOut.clear();
    cli.executeCommand("target list", 1150, CLI_SOURCE_USB);
    size_t row1Pos = cliOut.find("  #1:");
    size_t row2Pos = cliOut.find("  #2:");
    ASSERT_TRUE(row1Pos != std::string::npos && row2Pos != std::string::npos);
    ASSERT_TRUE(cliOut.find(" - BEACON26", row1Pos) - row1Pos ==
                cliOut.find(" - Allison", row2Pos) - row2Pos);

    // Exact match rule: CM87wj != CM87wj26, and CM97be12 != CM97be (regional summit)
    app.setTargetGrid("CM87wj", 1200);
    ASSERT_TRUE(app.resolveTargetLabel(app.getTargetGrid()) == nullptr);
    app.setTargetGrid("CM97be12", 1300);
    ASSERT_TRUE(app.resolveTargetLabel(app.getTargetGrid()) == nullptr);

    // Exact match displays the label and uses all 10 digits for bearing while keeping ARRL distance
    cliOut.clear();
    cli.executeCommand("target 2", 1400, CLI_SOURCE_USB);
    ASSERT_TRUE(cliOut.find("Selected #2: CM97bl59ln (Allison)") != std::string::npos);
    ASSERT_STR_EQ(app.getTargetGrid(), "CM97bl59ln");
    ASSERT_STR_EQ(app.resolveTargetLabel(app.getTargetGrid()), "Allison");
    ASSERT_NEAR(app.getBearing(), 51.78, 0.25);
    ASSERT_NEAR(app.getDistance(), calculateArrlContestDistance("CM97ak", "CM97bl") * 1000.0, 1e-4);

    // Modal row renders only 6 grid chars while calculating bearing from full 10-char grid
    char rowBuf[48];
    TargetListModal::formatPresetRow(1, *targetMgr.getPresetByAddedOrder(1), myPos, true, rowBuf, sizeof(rowBuf));
    ASSERT_TRUE(std::strlen(rowBuf) <= 27);
    ASSERT_TRUE(std::strncmp(rowBuf, "2. CM97bl ", 10) == 0);
    ASSERT_TRUE(std::strstr(rowBuf, "052\xf8") != nullptr);

    // Direct CLI target <10-char grid> works too; logging a QSO preserves full 10-char grids
    QsoLogManager::resetHostStorage();
    qsoLog.begin();
    cli.executeCommand("target CM97bl59ln", 1500, CLI_SOURCE_USB);
    ASSERT_STR_EQ(app.getTargetGrid(), "CM97bl59ln");

    cliOut.clear();
    cli.executeCommand("log k6mg 10", 1550, CLI_SOURCE_USB);
    ASSERT_TRUE(cliOut.find("CM97AK23JF -> CM97bl59ln") != std::string::npos);
    ASSERT_TRUE(qsoLog.getQsoCount() == 1);
    ASSERT_STR_EQ(qsoLog.getQso(0)->my_grid, "CM97AK23JF");
    ASSERT_STR_EQ(qsoLog.getQso(0)->his_grid, "CM97bl59ln");
    ASSERT_TRUE(qsoLog.formatCabrillo("W6YX").find("CM97AK K6MG       CM97bl") != std::string::npos);
    ASSERT_TRUE(qsoLog.formatAdif().find("<MY_GRIDSQUARE:8>CM97AK23 <MY_GRIDSQUARE_EXT:2>JF <GRIDSQUARE:8>CM97bl59 <GRIDSQUARE_EXT:2>ln") != std::string::npos);
    ASSERT_TRUE(qsoLog.formatCsv().find("CM97AK23JF,CM97bl59ln") != std::string::npos);

    // Dialing via rotary editor drops hidden extended digits
    app.getGridEditor().selectCharacter(5, 1600);
    app.getGridEditor().rollChar(1, 1650);
    ASSERT_TRUE(std::strlen(app.getTargetGrid()) == 6);
    ASSERT_STR_EQ(app.getTargetGrid(), "CM97bM");

    // 6-char target gives ~59.5 deg bearing from CM97ak23jf
    cli.executeCommand("target CM97bl", 1700, CLI_SOURCE_USB);
    ASSERT_NEAR(app.getBearing(), 59.50, 0.25);

    TargetPresetManager::resetHostStorage();
    PASS();
}

int main() {
    std::cout << "========================================" << std::endl;
    std::cout << "  GNSS Compass Unit Test Suite" << std::endl;
    std::cout << "========================================" << std::endl;

    test_trig_helpers();
    test_grid_to_geopoint();
    test_arrl_1km_rule();
    test_arrl_symmetry_and_known_paths();
    test_wgs84_distance_and_bearing();
    test_locator_round_trip();
    test_arrl_string_formatting_and_buffer_safety();
    test_rover_transit_threshold();
    test_get_nth_field();
    test_ksxt_parsing();
    test_ksxt_time_and_location();
    test_legacy_hdt_ths_parsing();
    test_current_bearing_calculation();
    test_bearing_filter_class();
    test_antenna_calibration();
    test_gps_stream_evaluation();
    test_geopoint_and_modern_domain();
    test_config_constants();
    test_calibration_class();
    test_gps_simulator();
    test_gps_manager();
    test_gps_tx_discovery();
    test_gps_config_pipeline();
    test_serial_cli();
    test_serial_cli_gps_commands();
    test_input_manager_hit_testing();
    test_input_manager_gestures();
    test_ui_formatters_and_modal_geometry();
    test_self_test_failure_formatting();
    test_grid_editor();
    test_app_controller();
    test_self_test_assertions();
    test_rover_stop_model();
    test_rover_log_manager_stack_ops();
    test_rover_log_manager_duplicate_grid_search();
    test_rover_log_manager_capacity_and_nvs();
    test_rover_card_evaluator();
    test_rover_card_formatting_and_colors();
    test_rover_history_modal_formatters();
    test_rover_input_gestures_and_hit_testing();
    test_rover_app_controller_transitions_and_natural_exit();
    test_rover_history_undo_modal_and_autorearm();
    test_serial_cli_rover_commands();
    test_rover_simulation_scenarios_e2e();
    test_legacy_nmea_end_to_end();
    test_ble_serial_manager();
    test_ble_tx_queue();
    test_ble_diagnostics_and_text_helpers();
    test_serial_cli_dual_transport();
    test_app_controller_ble_integration();
    test_voice_qso_parser();
    test_voice_maidenhead_grid_parser();
    test_qso_entry_and_log_manager();
    test_qso_export_formatters();
    test_serial_cli_target_command();
    test_qso_card_formatters_and_modal_state();
    test_app_controller_qso_card_interaction();
    test_serial_cli_log_commands();
    test_voice_logging_contest_session_e2e();
    test_qso_critical_fixes_regression();
    test_target_preset_validation_and_summits();
    test_target_preset_dedup_and_labels();
    test_target_preset_sorting_and_usage();
    test_target_preset_capacity_eviction_and_nvs();
    test_target_preset_deletion_and_clear();
    test_serial_cli_target_presets_usb_and_ble();
    test_target_list_modal_formatters();
    test_display_ui_row2_label_behavior();
    test_input_manager_target_list_hit_testing_and_gestures();
    test_app_controller_target_list_workflow_e2e();
    test_target_preset_review_fixes();
    test_migrated_nvs_stores();
    test_audit_hardening_regressions();
    test_serial_cli_factory_reset();
    test_ksxt_altitude_status_display();
    test_display_brightness_cli_and_nvs();
    test_quick_settings_brightness_modal_and_long_press();
    test_heading_averaging_levels_ema_and_cli_nvs();
    test_variable_length_target_grids_and_migration();

    std::cout << "========================================" << std::endl;
    std::cout << "  All " << tests_passed << " / " << tests_run << " tests PASSED successfully!" << std::endl;
    std::cout << "========================================" << std::endl;
    return 0;
}
