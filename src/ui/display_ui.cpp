#include "display_ui.h"
#include "../geo/geo_math.h"
#include <cstring>
#include <cmath>

void DisplayUi::formatTimeString(int hours, int minutes, bool hasTime, char *outBuf, size_t bufSize) {
    if (!outBuf || bufSize == 0) return;
    if (hasTime) {
        snprintf(outBuf, bufSize, "%02d:%02dZ", hours, minutes);
    } else {
        snprintf(outBuf, bufSize, "--:--Z");
    }
}

void DisplayUi::formatReverseBearingAndDistance(double revBearing, double distanceMeters, char *outBuf, size_t bufSize) {
    if (!outBuf || bufSize == 0) return;
    int rdist = static_cast<int>(std::floor(distanceMeters / 1000.0));
    snprintf(outBuf, bufSize, "%5.1f %4i k  ", revBearing, rdist);
}

void DisplayUi::formatArrlDistance(double arrlDistKm, char *outBuf, size_t bufSize) {
    if (!outBuf || bufSize == 0) return;
    snprintf(outBuf, bufSize, "ARRL %6.1f k  ", arrlDistKm);
}

void DisplayUi::formatBearingString(double heading, bool hasHeading, char *outBuf, size_t bufSize) {
    if (!outBuf || bufSize == 0) return;
    if (hasHeading) {
        snprintf(outBuf, bufSize, "%5.1f", heading);
    } else {
        snprintf(outBuf, bufSize, "---.-");
    }
}

void DisplayUi::formatCalibrationPillText(float offset, bool isCalibrated, char *outBuf, size_t bufSize) {
    if (!outBuf || bufSize == 0) return;
    if (!isCalibrated) {
        snprintf(outBuf, bufSize, "OFF");
    } else {
        snprintf(outBuf, bufSize, "%+4.1f", offset);
    }
}

void DisplayUi::formatSelfTestFailure(const int *failedTests, int count, char *outBuf, size_t bufSize) {
    if (!outBuf || bufSize == 0) return;
    if (!failedTests || count <= 0) {
        snprintf(outBuf, bufSize, "SELF-TEST PASSED");
        return;
    }
    if (count == 1) {
        snprintf(outBuf, bufSize, "FAILED: TEST #%d", failedTests[0]);
    } else {
        snprintf(outBuf, bufSize, "FAILED: #%d", failedTests[0]);
        for (int i = 1; i < count && strlen(outBuf) < bufSize - 5; i++) {
            char numBuf[8];
            snprintf(numBuf, sizeof(numBuf), ", #%d", failedTests[i]);
            strncat(outBuf, numBuf, bufSize - strlen(outBuf) - 1);
        }
    }
}

void DisplayUi::formatTargetLabel(const char *label, bool isEditing, bool isRoverMode, char *outBuf, size_t bufSize) {
    if (!outBuf || bufSize == 0) return;
    outBuf[0] = '\0';
    if (isEditing || isRoverMode || !label || label[0] == '\0') {
        return;
    }
    size_t maxCopy = (MAX_TARGET_LABEL_LEN > 0) ? (MAX_TARGET_LABEL_LEN - 1) : 0;
    if (maxCopy > bufSize - 1) maxCopy = bufSize - 1;
    std::strncpy(outBuf, label, maxCopy);
    outBuf[maxCopy] = '\0';
}

void DisplayUi::formatTargetSubtitle(const char *grid, const char *label, bool isEditing, bool isRoverMode,
                                     char *outBuf, size_t bufSize, bool *outIsAutoGrid) {
    if (outIsAutoGrid) *outIsAutoGrid = false;
    if (!outBuf || bufSize == 0) return;
    outBuf[0] = '\0';
    if (isEditing || isRoverMode) {
        return;
    }
    if (label && label[0] != '\0') {
        formatTargetLabel(label, false, false, outBuf, bufSize);
        return;
    }
    if (grid && std::strlen(grid) > 6) {
        std::snprintf(outBuf, bufSize, "%s", grid);
        if (outIsAutoGrid) *outIsAutoGrid = true;
    }
}

#if defined(ARDUINO)
DisplayUi::DisplayUi() {}

void DisplayUi::initLcd() {
    bus_ = new Arduino_ESP32RGBPanel(
        16 /* CS */, 2 /* SCK */, 1 /* SDA */,
        40 /* DE */, 7 /* VSYNC */, 15 /* HSYNC */, 41 /* PCLK */,
        46 /* R0 */, 3 /* R1 */, 8 /* R2 */, 18 /* R3 */, 17 /* R4 */,
        14 /* G0 */, 13 /* G1 */, 12 /* G2 */, 11 /* G3 */, 10 /* G4 */, 9 /* G5 */,
        5 /* B0 */, 45 /* B1 */, 48 /* B2 */, 47 /* B3 */, 21 /* B4 */
    );

    gfx_ = new Arduino_ST7701_RGBPanel(
        bus_,
        GFX_NOT_DEFINED,  // RST pin (not used, reset via PCF8574)
        0,                // rotation
        false,            // IPS
        SCREEN_WIDTH, SCREEN_HEIGHT,
        st7701_type5_init_operations,
        sizeof(st7701_type5_init_operations),
        true,       // BGR
        10, 4, 20,  // hsync front porch, pulse width, back porch
        10, 4, 20   // vsync front porch, pulse width, back porch
    );

    gfx_->begin();
    gfx_->fillScreen(BLACK);
    gfx_->setTextColor(WHITE, BLACK);

    calModal_.setGfx(gfx_);
    roverHistoryModal_.setGfx(gfx_);
    qsoCard_.setGfx(gfx_);
    targetListModal_.setGfx(gfx_);
    quickSettingsModal_.setGfx(gfx_);
}

void DisplayUi::begin() {
    initLcd();
}

void DisplayUi::renderMyGrid(const char *grid) {
    if (!gfx_ || !grid) return;
    gfx_->setTextSize(LOC_SZ);
    gfx_->setCursor(LOC_X, LOC_Y);
    gfx_->setTextColor(WHITE, BLACK);
    gfx_->print(grid);
}

void DisplayUi::renderTargetGrid(const char *grid, uint8_t cursorCol, bool isEditing, const char *label) {
    if (!gfx_ || !grid) return;

    gfx_->setTextSize(REMSIZE);
    size_t gridLen = std::strlen(grid);
    for (int i = 0; i < 6; i++) {
        if (isEditing && i == cursorCol) {
            gfx_->setTextColor(RICH_YELLOW, BLACK);
        } else {
            gfx_->setTextColor(WHITE, BLACK);
        }
        gfx_->setCursor(REMSTARTX + i * CHAR_W(REMSIZE), REMSTARTY);
        char ch = (static_cast<size_t>(i) < gridLen) ? grid[i] : ' ';
        gfx_->print(ch);
    }

    // Clear the caret / subtitle row so neither stale '^' nor stale label remains
    gfx_->fillRect(REMSTARTX, REM_LABEL_Y, REMSTOPX - REMSTARTX, CHAR_H(REMSIZE), BLACK);

    if (isEditing) {
        gfx_->setTextSize(REMSIZE);
        gfx_->setTextColor(RICH_YELLOW, BLACK);
        gfx_->setCursor(REMSTARTX + cursorCol * CHAR_W(REMSIZE), REM_LABEL_Y);
        gfx_->print("^");
    } else {
        char lblBuf[MAX_TARGET_LABEL_LEN];
        bool isAutoGrid = false;
        formatTargetSubtitle(grid, label, false, false, lblBuf, sizeof(lblBuf), &isAutoGrid);
        if (lblBuf[0] != '\0') {
            int lw = static_cast<int>(std::strlen(lblBuf)) * CHAR_W(3);
            int rowW = REMSTOPX - REMSTARTX;
            int lx = REMSTARTX + (rowW - lw) / 2;
            int ly = REM_LABEL_Y + 12;
            gfx_->setTextSize(3);
            gfx_->setTextColor(isAutoGrid ? DIM_GRAY_TEXT : CYAN, BLACK);
            gfx_->setCursor(lx, ly);
            gfx_->print(lblBuf);
        }
    }

    gfx_->setTextColor(WHITE, BLACK);
}

void DisplayUi::renderCurrentBearing(double heading, BearingQuality quality, bool hasHeading) {
    if (!gfx_) return;

    uint16_t color = WHITE;
    if (quality == BEARING_FLOAT) {
        color = RICH_YELLOW;
    } else if (quality == BEARING_LOST) {
        color = RED;
    }

    gfx_->setTextSize(BEARSZ);
    gfx_->setCursor(BEARX, BEARY);
    gfx_->setTextColor(color, BLACK);

    char str[16];
    formatBearingString(heading, hasHeading, str, sizeof(str));
    gfx_->print(str);
    gfx_->setTextColor(WHITE, BLACK);
}

void DisplayUi::renderCalibrationPill(float offset, bool isCalibrated) {
    if (!gfx_) return;

    // Clear pill region
    gfx_->fillRect(CAL_PILL_X - 2, CAL_PILL_Y - 2, CAL_PILL_W + 4, CAL_PILL_H + 4, BLACK);

    uint16_t borderColor = DARK_GRAY_BORDER;
    uint16_t textColor = DIM_GRAY_TEXT;

    if (isCalibrated) {
        borderColor = CYAN;
        textColor = CYAN;
    }

    // Draw rounded pill frame
    gfx_->drawRoundRect(CAL_PILL_X, CAL_PILL_Y, CAL_PILL_W, CAL_PILL_H, 6, borderColor);

    // Line 1: "CAL"
    gfx_->setTextSize(2);
    gfx_->setTextColor(textColor, BLACK);
    gfx_->setCursor(CAL_PILL_X + 22, CAL_PILL_Y + 4);
    gfx_->print("CAL");

    // Line 2: "OFF" or "+4.2"
    char valStr[12];
    formatCalibrationPillText(offset, isCalibrated, valStr, sizeof(valStr));
    int txtW = strlen(valStr) * CHAR_W(2);
    gfx_->setCursor(CAL_PILL_X + (CAL_PILL_W - txtW) / 2, CAL_PILL_Y + 24);
    gfx_->print(valStr);
    gfx_->setTextColor(WHITE, BLACK);
}

void DisplayUi::renderTargetBearing(double targetBearing) {
    if (!gfx_) return;
    char buf[16];
    snprintf(buf, sizeof(buf), "%5.1f", targetBearing);
    gfx_->setTextSize(BEARSZ);
    gfx_->setCursor(TGTBEARX, BEARY);
    gfx_->setTextColor(WHITE, BLACK);
    gfx_->print(buf);
}

void DisplayUi::renderReverseBearingAndDistance(double revBearing, double distanceMeters) {
    if (!gfx_) return;

    char buf[24];
    formatReverseBearingAndDistance(revBearing, distanceMeters, buf, sizeof(buf));
    gfx_->setTextColor(WHITE, BLACK);
    gfx_->setTextSize(REVBEAR_SZ);
    gfx_->setCursor(REVBEAR_X, REVBEAR_Y);
    gfx_->print(buf);
}

void DisplayUi::renderRoverCard(RoverState state, double displacementKm, bool isRevisit) {
    if (!gfx_) return;

    char buf[20];
    formatRoverCard(state, displacementKm, buf, sizeof(buf));

    bool revisit = isRevisit || (state == RoverState::QualifiedRevisitedGrid);
    uint16_t distColor = calculateRoverDistanceColor(displacementKm, revisit);

    if (state == lastRoverCardState_ && distColor == lastRoverCardDistColor_ && std::strcmp(buf, lastRoverCardBuf_) == 0) {
        return;
    }
    lastRoverCardState_ = state;
    lastRoverCardDistColor_ = distColor;
    std::strncpy(lastRoverCardBuf_, buf, sizeof(lastRoverCardBuf_) - 1);
    lastRoverCardBuf_[sizeof(lastRoverCardBuf_) - 1] = '\0';

    gfx_->fillRoundRect(ROVER_CARD_X, ROVER_CARD_Y, ROVER_CARD_W, ROVER_CARD_H, ROVER_CARD_R, WHITE);

    char statusBuf[10];
    std::strncpy(statusBuf, buf, 9);
    statusBuf[9] = '\0';
    const char *distBuf = buf + 9;

    uint16_t statusColor = getRoverStateTextColor(state);

    gfx_->setTextSize(ROVER_CARD_SZ);

    gfx_->setTextColor(statusColor, WHITE);
    gfx_->setCursor(ROVER_CARD_TEXT_X, ROVER_CARD_TEXT_Y);
    gfx_->print(statusBuf);

    gfx_->setTextColor(distColor, WHITE);
    gfx_->setCursor(ROVER_CARD_TEXT_X + 9 * CHAR_W(ROVER_CARD_SZ), ROVER_CARD_TEXT_Y);
    gfx_->print(distBuf);

    gfx_->setTextColor(WHITE, BLACK);
}

void DisplayUi::renderRoverCardMessage(const char *msg, uint16_t textColor) {
    if (!gfx_ || !msg) return;

    lastRoverCardState_ = static_cast<RoverState>(-1);
    lastRoverCardDistColor_ = 0xFFFF;
    lastRoverCardBuf_[0] = '\0';

    gfx_->fillRoundRect(ROVER_CARD_X, ROVER_CARD_Y, ROVER_CARD_W, ROVER_CARD_H, ROVER_CARD_R, WHITE);

    char buf[17];
    size_t len = std::strlen(msg);
    if (len > 16) len = 16;
    int padLeft = (16 - static_cast<int>(len)) / 2;
    int padRight = 16 - static_cast<int>(len) - padLeft;
    std::snprintf(buf, sizeof(buf), "%*s%.*s%*s", padLeft, "", static_cast<int>(len), msg, padRight, "");

    gfx_->setTextColor(textColor, WHITE);
    gfx_->setTextSize(ROVER_CARD_SZ);
    gfx_->setCursor(ROVER_CARD_TEXT_X, ROVER_CARD_TEXT_Y);
    gfx_->print(buf);
    gfx_->setTextColor(WHITE, BLACK);
}

void DisplayUi::clearRoverCard() {
    if (!gfx_) return;
    lastRoverCardState_ = static_cast<RoverState>(-1);
    lastRoverCardDistColor_ = 0xFFFF;
    lastRoverCardBuf_[0] = '\0';
    gfx_->fillRect(0, ROVER_CARD_Y - 4, SCREEN_WIDTH, ROVER_CARD_H + 8, BLACK);
}

void DisplayUi::renderArrlDistance(const char *myGrid, const char *targetGrid) {
#if ENABLE_ARRL_DIST
    if (!gfx_ || !myGrid || !targetGrid) return;
    double arrl_dist = calculateArrlContestDistance(myGrid, targetGrid);
    char arrl_str[24];
    formatArrlDistance(arrl_dist, arrl_str, sizeof(arrl_str));
    gfx_->setTextSize(ARRL_SZ);
    gfx_->setCursor(ARRL_X, ARRL_Y);
    gfx_->setTextColor(WHITE, BLACK);
    gfx_->print(arrl_str);
#else
    (void)myGrid;
    (void)targetGrid;
#endif
}

void DisplayUi::renderUtcTime(int hours, int minutes, bool hasTime) {
    if (!gfx_) return;
    char tbuf[12];
    formatTimeString(hours, minutes, hasTime, tbuf, sizeof(tbuf));
    gfx_->setTextSize(TIME_SZ);
    gfx_->setCursor(TIME_X, TIME_Y);
    gfx_->setTextColor(WHITE, BLACK);
    gfx_->print(tbuf);
}

void DisplayUi::renderBleStatus(bool connected) {
    if (!gfx_) return;
    int x = BLE_ICON_X;
    int y = BLE_ICON_Y;
    gfx_->fillRect(x - BLE_ICON_WING - BLE_ICON_PAD, y - BLE_ICON_PAD,
                   BLE_ICON_WING + BLE_ICON_ARM + 1 + 2 * BLE_ICON_PAD,
                   BLE_ICON_H + 2 * BLE_ICON_PAD, BLACK);
    if (!connected) return;

    // Bluetooth rune: spine, two right-hand chevrons meeting at mid, two left-hand wings
    const int top = y;
    const int upper = y + BLE_ICON_ARM;
    const int mid = y + BLE_ICON_H / 2;
    const int lower = y + BLE_ICON_H - BLE_ICON_ARM;
    const int bottom = y + BLE_ICON_H;
    const int right = x + BLE_ICON_ARM;
    const int left = x - BLE_ICON_WING;
    uint16_t color = CYAN;
    gfx_->drawFastVLine(x, top, BLE_ICON_H, color);
    gfx_->drawLine(x, top, right, upper, color);
    gfx_->drawLine(right, upper, x, mid, color);
    gfx_->drawLine(x, mid, right, lower, color);
    gfx_->drawLine(right, lower, x, bottom, color);
    gfx_->drawLine(x, mid, left, upper, color);
    gfx_->drawLine(x, mid, left, lower, color);
}

void DisplayUi::showFooterText(const char *msg, uint16_t color) {
    if (!gfx_ || !msg) return;
    gfx_->fillRect(0, VER_Y, SCREEN_WIDTH, CHAR_H(VER_SZ) + 4, BLACK);
    int w = strlen(msg) * CHAR_W(VER_SZ);
    gfx_->setTextSize(VER_SZ);
    gfx_->setTextColor(color, BLACK);
    gfx_->setCursor((SCREEN_WIDTH - w) / 2, VER_Y);
    gfx_->print(msg);
    gfx_->setTextColor(WHITE, BLACK);
}

void DisplayUi::showStatusCard(const char *msg, uint16_t bgColor, uint16_t fgColor) {
    if (!gfx_ || !msg) return;
    int w = strlen(msg) * CHAR_W(2);
    gfx_->fillRoundRect(40, 215, 400, 52, 8, bgColor);
    gfx_->setTextColor(fgColor, bgColor);
    gfx_->setTextSize(2);
    gfx_->setCursor((SCREEN_WIDTH - w) / 2, 233);
    gfx_->print(msg);
    gfx_->setTextColor(WHITE, BLACK);
}

void DisplayUi::clearScreen(uint16_t color) {
    if (!gfx_) return;
    lastRoverCardState_ = static_cast<RoverState>(-1);
    lastRoverCardBuf_[0] = '\0';
    gfx_->fillScreen(color);
}

void DisplayUi::redrawMainScreen(const MainScreenState &s) {
    if (!gfx_) return;
    lastRoverCardState_ = static_cast<RoverState>(-1);
    lastRoverCardDistColor_ = 0xFFFF;
    lastRoverCardBuf_[0] = '\0';
    clearScreen(BLACK);
    renderMyGrid(s.myGrid);
    renderTargetGrid(s.targetGrid, s.cursorColumn, s.isEditing, s.isRoverMode ? nullptr : s.targetLabel);
    renderCurrentBearing(s.currentHeading, s.bearingQuality, s.hasHeading);
    renderCalibrationPill(s.calOffset, s.isCalibrated);
    renderTargetBearing(s.targetBearing);
    if (s.isRoverMode) {
        renderRoverCard(s.roverState, s.roverDisplacementKm, s.isRoverRevisit);
    } else {
        renderReverseBearingAndDistance(s.revBearing, s.distanceMeters);
    }
    renderArrlDistance(s.myGrid, s.targetGrid);
    renderUtcTime(s.hours, s.minutes, s.hasTime);
    renderBleStatus(s.bleConnected);
    showFooterText(FW_VERSION, DIM_GRAY_TEXT);
}
#else
DisplayUi::DisplayUi() = default;
void DisplayUi::begin() {}
void DisplayUi::initLcd() {}
void DisplayUi::clearScreen(uint16_t) {}
void DisplayUi::renderMyGrid(const char *) {}
void DisplayUi::renderTargetGrid(const char *, uint8_t, bool, const char *) {}
void DisplayUi::renderCurrentBearing(double, BearingQuality, bool) {}
void DisplayUi::renderCalibrationPill(float, bool) {}
void DisplayUi::renderTargetBearing(double) {}
void DisplayUi::renderReverseBearingAndDistance(double, double) {}
void DisplayUi::renderRoverCard(RoverState, double, bool) {}
void DisplayUi::renderRoverCardMessage(const char *, uint16_t) {}
void DisplayUi::clearRoverCard() {}
void DisplayUi::renderArrlDistance(const char *, const char *) {}
void DisplayUi::renderUtcTime(int, int, bool) {}
void DisplayUi::renderBleStatus(bool) {}
void DisplayUi::showFooterText(const char *, uint16_t) {}
void DisplayUi::showStatusCard(const char *, uint16_t, uint16_t) {}
void DisplayUi::redrawMainScreen(const MainScreenState &) {}
#endif

