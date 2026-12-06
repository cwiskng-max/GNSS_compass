#pragma once

#include <cstdint>

// ==============================================================================
// Firmware Version
// ==============================================================================
#define FW_VERSION_BASE      "v1.2"
#ifndef FW_VERSION
#define FW_VERSION           FW_VERSION_BASE "-dev"
#endif

// ==============================================================================
// Hardware Pins & Peripherals
// ==============================================================================
// I2C Pins & Addresses
#define I2C_SDA_PIN          38
#define I2C_SCL_PIN          39
#define BKL_PIN              6
#define I2C_TOUCH_ADDR       0x15
#define PCF8574_ADDR         0x21

// Hardware UART Pins for GNSS Receiver (Serial2)
#define RXD2                 44
#define TXD2                 43
#define GPS_BAUD             115200

// Rotary Encoder Pins
#define ENCODER_CLK          42
#define ENCODER_DT           4

// ==============================================================================
// Color Palette (RGB565)
// ==============================================================================
#ifndef BLACK
#define BLACK                0x0000
#endif
#ifndef WHITE
#define WHITE                0xFFFF
#endif
#ifndef RED
#define RED                  0xF800
#endif
#ifndef GREEN
#define GREEN                0x07E0
#endif
#ifndef BLUE
#define BLUE                 0x001F
#endif
#ifndef CYAN
#define CYAN                 0x07FF
#endif
#ifndef MAGENTA
#define MAGENTA              0xF81F
#endif
#ifndef YELLOW
#define YELLOW               0xFFE0
#endif

// Sunlight-optimized golden amber for Float GNSS quality
// (RGB565: R=31, G=53, B=0 = 0xFEA0, ~#FFD400)
#define RICH_YELLOW          0xFEA0

// UI Theme Colors
#define DARK_GRAY_BORDER     0x39E7
#define DIM_GRAY_TEXT        0x7BEF
#define MODAL_BG_COLOR       0x10A2
#define MODAL_CARD_BG        0x0841
#define BUTTON_BLUE_BG       0x1B19
#define BUTTON_CYAN_BORDER   0x3DFF
#define BUTTON_MUTED_BG      0x2104
#define BUTTON_RESET_BG      0x5000
#define BUTTON_CANCEL_BG     0x2945
#define BUTTON_SAVE_IDLE_BG  0x0320
#define BUTTON_SAVE_HOLD_BG  0x0540
#define BUTTON_DISCARD_IDLE_BG   0x4000
#define BUTTON_DISCARD_HOLD_BG   0x6000
#define BUTTON_OK_IDLE_BG        0x1B19
#define BUTTON_SNAP_IDLE_BG      BUTTON_BLUE_BG

// ==============================================================================
// Display Dimensions & Layout (480 x 480 Round Display)
// ==============================================================================
#define SCREEN_WIDTH         480
#define SCREEN_HEIGHT        480

#define CHAR_W(sz)           (6 * (sz))
#define CHAR_H(sz)           (8 * (sz))

// Row 1: Local Maidenhead Grid
#define LOC_SZ               4
#define LOC_X                144
#define LOC_Y                35

// Bluetooth Status Indicator Icon (Row 1 right flank)
#define BLE_ICON_X           348   // x of the rune's vertical spine
#define BLE_ICON_Y           44    // top of the spine
#define BLE_ICON_H           14    // spine height
#define BLE_ICON_ARM         4     // width of the right-hand chevrons (drawn at 45 degrees)
#define BLE_ICON_WING        3     // width of the left-hand wings
#define BLE_ICON_PAD         2     // extra margin cleared around the glyph

// Row 2: Target Grid
#define REMSIZE              8
#define REMSTARTX            80
#define REMSTARTY            95
#define REMSTOPX             (6 * CHAR_W(REMSIZE) + REMSTARTX)
#define REMSTOPY             (2 * CHAR_H(REMSIZE) + REMSTARTY)

// Target Grid Touch Area (covers character row, caret row, and padding)
#define TOUCH_X_MIN          50
#define TOUCH_X_MAX          430
#define TOUCH_Y_MIN          70
#define TOUCH_Y_MAX          200

// Row 3: Antenna Heading & Target Bearing
#define BEARSZ               6
#define BEARX                20
#define BEARY                REMSTOPY
#define TGTBEARX             280

// Row 3 Center: Calibration Status Pill & Touch Target
#define CAL_PILL_X           200
#define CAL_PILL_Y           225
#define CAL_PILL_W           80
#define CAL_PILL_H           44
#define CAL_TOUCH_X_MIN      180
#define CAL_TOUCH_X_MAX      300
#define CAL_TOUCH_Y_MIN      205
#define CAL_TOUCH_Y_MAX      280

// Set to 1 to show ARRL contest distance (Row 6), 0 to hide
#define ENABLE_ARRL_DIST     0

#if ENABLE_ARRL_DIST
// Row 4: UTC Time
#define TIME_SZ              6
#define TIME_X               132
#define TIME_Y               290

// Row 5: Reverse Bearing & Distance
#define REVBEAR_SZ           3
#define REVBEAR_X            105
#define REVBEAR_Y            352

// Row 6: ARRL Contest Distance
#define ARRL_SZ              3
#define ARRL_X               123
#define ARRL_Y               408
#else
// Row 4: UTC Time
#define TIME_SZ              6
#define TIME_X               132
#define TIME_Y               300

// Row 5: Reverse Bearing & Distance
#define REVBEAR_SZ           3
#define REVBEAR_X            105
#define REVBEAR_Y            376
#endif

// Row 7: Firmware Version Footer
#define VER_SZ               2
#define VER_Y                444

// Modal Dialog Geometry
#define CAL_MODAL_X              35
#define CAL_MODAL_Y              75
#define CAL_MODAL_W              410
#define CAL_MODAL_H              335

// Modal Buttons
#define CAL_BTN_SNAP_X           55
#define CAL_BTN_SNAP_Y           234
#define CAL_BTN_SNAP_W           180
#define CAL_BTN_SNAP_H           40

#define CAL_BTN_RESET_X          245
#define CAL_BTN_RESET_Y          234
#define CAL_BTN_RESET_W          180
#define CAL_BTN_RESET_H          40

#define CAL_BTN_SAVE_X           55
#define CAL_BTN_SAVE_Y           284
#define CAL_BTN_SAVE_W           370
#define CAL_BTN_SAVE_H           48

#define CAL_BTN_CANCEL_X         140
#define CAL_BTN_CANCEL_Y         342
#define CAL_BTN_CANCEL_W         200
#define CAL_BTN_CANCEL_H         36

// Modal Touch Hit Areas
#define CAL_TOUCH_SNAP_X_MIN     55
#define CAL_TOUCH_SNAP_X_MAX     235
#define CAL_TOUCH_SNAP_Y_MIN     230
#define CAL_TOUCH_SNAP_Y_MAX     278

#define CAL_TOUCH_RESET_X_MIN    245
#define CAL_TOUCH_RESET_X_MAX    425
#define CAL_TOUCH_RESET_Y_MIN    230
#define CAL_TOUCH_RESET_Y_MAX    278

#define CAL_TOUCH_SAVE_X_MIN     55
#define CAL_TOUCH_SAVE_X_MAX     425
#define CAL_TOUCH_SAVE_Y_MIN     284
#define CAL_TOUCH_SAVE_Y_MAX     332

#define CAL_TOUCH_CANCEL_X_MIN   130
#define CAL_TOUCH_CANCEL_X_MAX   350
#define CAL_TOUCH_CANCEL_Y_MIN   340
#define CAL_TOUCH_CANCEL_Y_MAX   385

// Normal Mode Touch Hit Areas
#define TOUCH_LOCAL_GRID_X_MIN   100
#define TOUCH_LOCAL_GRID_X_MAX   340
#define TOUCH_LOCAL_GRID_Y_MIN   0
#define TOUCH_LOCAL_GRID_Y_MAX   75

#define TOUCH_FOOTER_X_MIN       100
#define TOUCH_FOOTER_X_MAX       380
#define TOUCH_FOOTER_Y_MIN       435
#define TOUCH_FOOTER_Y_MAX       480

// ==============================================================================
// Rover Mode & History Configuration
// ==============================================================================
#define ROVER_CFG_NAMESPACE          "rover_cfg"
#define ROVER_CFG_KEY_MAX_STOPS      "max_stops"
#define ROVER_LOG_NAMESPACE          "rover_log"
#define ROVER_LOG_KEY_COUNT          "count"

#define DEFAULT_MAX_ROVER_STOPS      100
#define MIN_ROVER_STOPS              10
#define ABS_MAX_ROVER_STOPS          500

// ==============================================================================
// Voice QSO Logging Configuration
// ==============================================================================
#define QSO_CFG_NAMESPACE            "qso_cfg"
#define QSO_CFG_KEY_MAX_QSOS         "max_qsos"
#define QSO_CFG_KEY_DEFAULT_BAND     "def_band"
#define QSO_CFG_KEY_MY_CALL          "my_call"
#define QSO_CFG_KEY_CARD_TIMEOUT_S   "card_sec"
#define QSO_LOG_NAMESPACE            "qso_log"
#define QSO_LOG_KEY_COUNT            "count"

#define DEFAULT_MAX_QSOS             200
#define MIN_QSOS                     10
#define ABS_MAX_QSOS                 1000
#define DEFAULT_QSO_BAND             "10 GHz"
#define DEFAULT_QSO_MY_CALL          "N0CALL"
#define DEFAULT_QSO_CARD_TIMEOUT_S   5
#define MIN_QSO_CARD_TIMEOUT_S       1
#define MAX_QSO_CARD_TIMEOUT_S       60

// QSO Pop-Up Card Modal Dialog Geometry
#define QSO_MODAL_X                  40
#define QSO_MODAL_Y                  65
#define QSO_MODAL_W                  400
#define QSO_MODAL_H                  350

// QSO Pop-Up Card "OK" Button Geometry
#define QSO_BTN_OK_X                 150
#define QSO_BTN_OK_Y                 330
#define QSO_BTN_OK_W                 180
#define QSO_BTN_OK_H                 42

// QSO Pop-Up Card Touch Hit Areas
#define QSO_TOUCH_OK_X_MIN           130
#define QSO_TOUCH_OK_X_MAX           350
#define QSO_TOUCH_OK_Y_MIN           320
#define QSO_TOUCH_OK_Y_MAX           385

// QSO Pop-Up Card Auto-Dismiss Timeout (default 5 seconds)
#define QSO_MODAL_TIMEOUT_MS         (DEFAULT_QSO_CARD_TIMEOUT_S * 1000UL)

// Row 5 Rover Qualification Card Layout & Colors (RGB565)
// Scaled to fit within 480x480 circular screen chord (chord width ~330 px at Y: 374..414)
#define ROVER_CARD_SZ                3
#define ROVER_CARD_W                 320
#define ROVER_CARD_H                 40
#define ROVER_CARD_X                 ((SCREEN_WIDTH - ROVER_CARD_W) / 2)
#define ROVER_CARD_Y                 374
#define ROVER_CARD_R                 8
#define ROVER_CARD_TEXT_X            (ROVER_CARD_X + (ROVER_CARD_W - (16 * CHAR_W(ROVER_CARD_SZ))) / 2)
#define ROVER_CARD_TEXT_Y            (ROVER_CARD_Y + (ROVER_CARD_H - CHAR_H(ROVER_CARD_SZ)) / 2)

#define COLOR_ROVER_TRANSIT_RED      0xF800
#define COLOR_ROVER_QUALIFIED_GREEN  0x03E0
#define COLOR_ROVER_REVISIT_BLUE     0x011C
#define COLOR_ROVER_NOGPS_AMBER      0xDC00

// Rover History Modal Dialog Geometry
#define ROVER_MODAL_X                35
#define ROVER_MODAL_Y                75
#define ROVER_MODAL_W                410
#define ROVER_MODAL_H                335

// Rover History Modal Buttons
#define ROVER_BTN_DISCARD_X          75
#define ROVER_BTN_DISCARD_Y          260
#define ROVER_BTN_DISCARD_W          330
#define ROVER_BTN_DISCARD_H          46

#define ROVER_BTN_CANCEL_X           140
#define ROVER_BTN_CANCEL_Y           320
#define ROVER_BTN_CANCEL_W           200
#define ROVER_BTN_CANCEL_H           40

// Rover History Modal Touch Hit Areas
#define ROVER_TOUCH_DISCARD_X_MIN    70
#define ROVER_TOUCH_DISCARD_X_MAX    410
#define ROVER_TOUCH_DISCARD_Y_MIN    255
#define ROVER_TOUCH_DISCARD_Y_MAX    310

#define ROVER_TOUCH_CANCEL_X_MIN     130
#define ROVER_TOUCH_CANCEL_X_MAX     350
#define ROVER_TOUCH_CANCEL_Y_MIN     315
#define ROVER_TOUCH_CANCEL_Y_MAX     365

// ==============================================================================
// Target Grid Presets & History Manager Configuration
// ==============================================================================
#define TARGET_CFG_NAMESPACE         "target_cfg"
#define TARGET_CFG_KEY_MAX_TARGETS   "max_targets"
#define TARGET_LOG_NAMESPACE         "target_log"
#define TARGET_LOG_KEY_COUNT         "count"

#define DEFAULT_MAX_TARGET_PRESETS   100
#define MIN_TARGET_PRESETS           10
#define ABS_MAX_TARGET_PRESETS       500
#define MAX_TARGET_GRID_LEN          13
#define MAX_TARGET_LABEL_LEN         17

#define TARGET_CLEAR_HOLD_MS         1500
#define TARGET_MODAL_TIMEOUT_MS      30000
#define TARGET_GRID_LONG_PRESS_MS    500

// Row 2 Target Label Subtitle Y (shares caret row when not editing)
#define REM_LABEL_Y                  (REMSTARTY + CHAR_H(REMSIZE))

// Target Presets Modal Dialog Geometry (480x480 circular screen)
#define TARGET_MODAL_X               45
#define TARGET_MODAL_Y               65
#define TARGET_MODAL_W               390
#define TARGET_MODAL_H               350

#define TARGET_MODAL_HEADER_X        60
#define TARGET_MODAL_HEADER_Y        75
#define TARGET_MODAL_HEADER_W        360
#define TARGET_MODAL_HEADER_H        30

#define TARGET_LIST_X                60
#define TARGET_LIST_Y                115
#define TARGET_LIST_ROW_W            348
#define TARGET_LIST_ROW_H            44
#define TARGET_LIST_ROW_PITCH        50
#define TARGET_LIST_VISIBLE_ROWS     3

#define TARGET_SCROLL_X              414
#define TARGET_SCROLL_Y              115
#define TARGET_SCROLL_W              8
#define TARGET_SCROLL_H              145

// Target Presets Modal Action Buttons
#define TARGET_BTN_LOAD_X            55
#define TARGET_BTN_LOAD_Y            270
#define TARGET_BTN_LOAD_W            116
#define TARGET_BTN_LOAD_H            44

#define TARGET_BTN_DEL_X             182
#define TARGET_BTN_DEL_Y             270
#define TARGET_BTN_DEL_W             116
#define TARGET_BTN_DEL_H             44

#define TARGET_BTN_SAVE_X            309
#define TARGET_BTN_SAVE_Y            270
#define TARGET_BTN_SAVE_W            116
#define TARGET_BTN_SAVE_H            44

#define TARGET_BTN_CLEAR_X           55
#define TARGET_BTN_CLEAR_Y           324
#define TARGET_BTN_CLEAR_W           370
#define TARGET_BTN_CLEAR_H           44

#define TARGET_BTN_CANCEL_X          150
#define TARGET_BTN_CANCEL_Y          376
#define TARGET_BTN_CANCEL_W          180
#define TARGET_BTN_CANCEL_H          32

// ==============================================================================
// Quick Settings Modal Geometry
// ==============================================================================
#define QUICK_SETTINGS_MODAL_X       60
#define QUICK_SETTINGS_MODAL_Y       120
#define QUICK_SETTINGS_MODAL_W       360
#define QUICK_SETTINGS_MODAL_H       240

#define QUICK_SETTINGS_BAR_X         90
#define QUICK_SETTINGS_BAR_Y         224
#define QUICK_SETTINGS_BAR_W         300
#define QUICK_SETTINGS_BAR_H         28

#define QUICK_SETTINGS_OK_X          165
#define QUICK_SETTINGS_OK_Y          286
#define QUICK_SETTINGS_OK_W          150
#define QUICK_SETTINGS_OK_H          44

// ==============================================================================
// Timeouts & Operational Thresholds
// ==============================================================================
#define HEADING_TIMEOUT_MS        1500
#define EDIT_TIMEOUT_MS           5000
#define CAL_MODAL_TIMEOUT_MS      15000
#define QUICK_SETTINGS_TIMEOUT_MS 6000
#define LONG_PRESS_MS             1500
#define ENCODER_LONG_PRESS_MS     800
#define BRIGHTNESS_STEP_PERCENT   5
#define ROVER_ALERT_THRESHOLD_KM  16.0
#define ROVER_WARNING_DURATION_MS 3000

// GNSS Receiver TX Discovery Configuration
#define GPS_TX_PROBE_TIMEOUT_MS      1000
#define GPS_TX_PROBE_MAX_RETRIES     2

// GNSS Receiver Configuration Pipeline Timeouts
#define GPS_CONFIG_STEP_TIMEOUT_MS   1000
#define GPS_CONFIG_VERIFY_TIMEOUT_MS 1500

// ==============================================================================
// Character Rolling Helpers (for Target Grid manual editing)
// ==============================================================================
#define INCA(x) (((x+1)>'Z')?'A':(x+1))
#define DECA(x) (((x-1)<'A')?'Z':(x-1))
#define INCN(x) (((x+1)>'9')?'0':(x+1))
#define DECN(x) (((x-1)<'0')?'9':(x-1))
#define INCG(x) (x=(x>='0' && x<='9')?INCN(x):INCA(x))
#define DECG(x) (x=(x>='0' && x<='9')?DECN(x):DECA(x))

// ASCII to numeric digit conversion (single-evaluation, type-safe inline)
inline int charToDigit(char c) {
    return (c >= '0' && c <= '9') ? (c - '0') : 0;
}
#define aton(x) charToDigit(x)
