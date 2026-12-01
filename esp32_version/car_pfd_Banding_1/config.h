// config.h - every tunable number in one place: pins, timings,
// screen layout and colours. Change things here, not in the code.

#pragma once
#include <Arduino.h>

// ---------------------------------------------------------------
// Debug output (set to 0 to turn off)
// ---------------------------------------------------------------
#define DEBUG_GPS          0  // GPS status line once a second
#define DEBUG_IMU          1   // raw accelerometer x/y/z, 5 times a second
#define DEBUG_FRAME_TIMING 1   // frame count / redraws / worst frame once a second

// ---------------------------------------------------------------
// Pins
// ---------------------------------------------------------------
const int GPS_RX_PIN  = 16;   // UART2
const int GPS_TX_PIN  = 17;
const int QNH_POT_PIN = 34;   // ADC1, input-only

// ---------------------------------------------------------------
// Timings (ms)
// ---------------------------------------------------------------
const unsigned long FRAME_INTERVAL_MS    = 33;   // ~30fps cap
const unsigned long IMU_READ_INTERVAL_MS = 20;   // 50Hz
const unsigned long BARO_READ_INTERVAL_MS = 200;
const unsigned long QNH_READ_INTERVAL_MS = 100;

// ---------------------------------------------------------------
// Sensor settings
// ---------------------------------------------------------------
const float PITCH_SMOOTHING      = 0.15;  // lower = smoother but laggier
const int   LEVEL_SAMPLES        = 50;    // level-on-boot: 50 readings...
const int   LEVEL_SAMPLE_DELAY_MS = 20;   // ...20ms apart = 1 second

const float QNH_MIN = 950.0;     // hPa at one end of the pot
const float QNH_MAX = 1050.0;    // hPa at the other end
const float QNH_STD = 1013.25;   // shown as "STD"

// ---------------------------------------------------------------
// Redraw thresholds - only redraw when the value has moved this much
// ---------------------------------------------------------------
const float SPEED_REDRAW_KMH = 0.25;  // ~2px on the speed tape
const float ALT_REDRAW_FT    = 0.5;   // ~2px on the altitude tape
const float ATTITUDE_REDRAW_PX = 1.0; // horizon must move a full pixel

// ---------------------------------------------------------------
// Screen layout (480x320, landscape)
// ---------------------------------------------------------------
const int WIDTH  = 480;
const int HEIGHT = 320;

const int OUTER_GAP     = 3;
const int TAPE_WIDTH    = 80;
const int HORIZON_LEFT  = TAPE_WIDTH + 2 * OUTER_GAP;
const int HORIZON_WIDTH = WIDTH - 2 * HORIZON_LEFT;
const int BLACK_HEIGHT  = 40;
const int HORIZON_HEIGHT = HEIGHT - (BLACK_HEIGHT * 2);
const int MIDDLE        = HEIGHT / 2;

const int WINDOW_TOP    = BLACK_HEIGHT;
const int WINDOW_BOTTOM = BLACK_HEIGHT + HORIZON_HEIGHT;

const float PX_PER_DEG  = HORIZON_HEIGHT / 35.0;

const int BAND_HEIGHT   = 80;
const int CENTER_BANDS  = (WINDOW_BOTTOM - WINDOW_TOP) / BAND_HEIGHT;

const int tapeH  = HEIGHT - 2 * OUTER_GAP;
const int leftX  = OUTER_GAP;
const int rightX = WIDTH - 100 - OUTER_GAP;

const int BOX_WIDTH  = 100;
const int BOX_HEIGHT = 50;
const int BOX_Y      = OUTER_GAP + (tapeH - BOX_HEIGHT) / 2;

const int bottomCircleRadius = HORIZON_WIDTH + 300;
const int bottomCircleCx     = HORIZON_LEFT + HORIZON_WIDTH / 2;
const int bottomCircleCy     = 895;

// ---------------------------------------------------------------
// Colours - worked out at compile time, same result as tft.color565()
// ---------------------------------------------------------------
constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

const uint16_t colourBlue     = rgb565(0, 102, 204);
const uint16_t colourBrown    = rgb565(153, 102, 51);
const uint16_t colourGrey     = rgb565(100, 100, 100);
const uint16_t colourAppGreen = rgb565(0, 220, 0);
