// config.h - every tunable number in one place: pins, timings,
// screen layout and colours. Change things here, not in the code.

#pragma once
#include <Arduino.h>

// ---------------------------------------------------------------
// Debug output (set to 0 to turn off)
// ---------------------------------------------------------------
#define DEBUG_GPS          0   // GPS status line once a second
#define DEBUG_IMU          0   // raw accelerometer x/y/z, 5 times a second
#define DEBUG_FRAME_TIMING 0   // PFD frame count / redraws / worst frame once a second
#define DEBUG_BARO         0   // raw + corrected pressure and altitude, 5 times a second
#define DEBUG_PITCH        0   // fused / accel-only / corrected pitch, gyro rate, GPS accel, 5 times a second
#define DEBUG_GPS_QNH      0   // each GPS QNH sample and the running average, once a second

// ---------------------------------------------------------------
// Pins
// ---------------------------------------------------------------
const int GPS_RX_PIN = 16;   // UART2
const int GPS_TX_PIN = 17;
const int KNOB_PIN   = 34;   // the QNH pot - ADC1, input-only
//const int QNH_POT_PIN = 34;   // renamed KNOB_PIN - it now does more than QNH

// Mode button - a LOW pulse = next mode.
// Testing on the dev board's BOOT button (GPIO0, has its own pull-up).
// Final build: GPIO35 = new screen's touch INT and/or a panel button
// (10k pull-up from GPIO35 to 3V3 - GPIO35 has no internal one).
const int MODE_BTN_PIN = 0;
//const int MODE_BTN_PIN = 35;

// ---------------------------------------------------------------
// Timings (ms)
// ---------------------------------------------------------------
const unsigned long FRAME_INTERVAL_MS     = 33;   // PFD ~30fps cap
const unsigned long IMU_READ_INTERVAL_MS  = 20;   // 50Hz
const unsigned long BARO_READ_INTERVAL_MS = 200;
const unsigned long KNOB_READ_INTERVAL_MS = 50;
const unsigned long MODE_BTN_LOCKOUT_MS   = 1000;   // one press = one mode change (also eats contact bounce)
//const unsigned long QNH_READ_INTERVAL_MS = 100;   // replaced by KNOB_READ_INTERVAL_MS

// ---------------------------------------------------------------
// Sensor settings
// ---------------------------------------------------------------
const float GRAVITY = 9.80665;

// Which MPU axis points toward the front of the car. Found with the
// G-meter tilt test: X. Flip to -1 if braking reads as accelerating.
const float FWD_AXIS_X = 1.0;
const float FWD_AXIS_Y = 0.0;
const float FWD_AXIS_Z = 0.0;

const float PITCH_SMOOTHING = 0.15;  // PFD pitch - only used when PITCH_FUSION is 0

// ---- Pitch: gyro + accelerometer + GPS (stops the horizon moving when you accelerate) ----
// 1 = gyro/accelerometer blend with GPS acceleration taken out (new)
// 0 = accelerometer only, smoothed by PITCH_SMOOTHING (old)
#define PITCH_FUSION 1

// How slowly the accelerometer corrects the gyro (seconds). Longer = less
// affected by acceleration and bumps, but slower to undo gyro drift.
const float PITCH_ACCEL_TAU_S       = 1.0;   // with GPS acceleration correction
const float PITCH_ACCEL_TAU_NOGPS_S = 3.0;   // no GPS fix - accelerometer still contains acceleration

// Flip to -1.0 if a QUICK tilt moves the horizon the wrong way and then
// it slowly creeps back (gyro sign wrong for how the board is mounted)
const float GYRO_PITCH_SIGN = 1.0;

// GPS acceleration = change in GPS speed. Smoothing 0..1 (lower = smoother, laggier)
const float GPS_ACCEL_SMOOTHING = 0.5;
const unsigned long GPS_ACCEL_MAX_AGE_MS = 1000;   // older than this = don't use it
// How late the GPS reports each speed after measuring it. The accelerometer
// readings are lined up with this delay before the GPS acceleration is
// taken off. If the horizon still twitches briefly when you start or stop
// accelerating hard, try 50 or 150.
const unsigned long GPS_LATENCY_MS = 100;
const float G_SMOOTHING     = 0.35;  // G-meter / timer G values

// Boot zeroing (used for pitch, G-meter and timer): keep still for ~1.2s
const int CAL_SAMPLES         = 100;   // 100 readings...
const int CAL_SAMPLE_DELAY_MS = 10;    // ...10ms apart = 1 second
//const int LEVEL_SAMPLES        = 50;    // old pitch-only level-on-boot
//const int LEVEL_SAMPLE_DELAY_MS = 20;

const float QNH_MIN = 950.0;     // hPa at the bottom of the knob's setting range
const float QNH_MAX = 1050.0;    // hPa at the top
const float QNH_STD = 1013.25;   // shown as "STD"

// ---- GPS-suggested QNH ("SET 1021" prompt on the PFD) ----
const int   QNH_GPS_MIN_SATS     = 6;      // only use fixes with at least this many satellites...
const float QNH_GPS_MAX_HDOP     = 2.0;    // ...and horizontal dilution of precision this low
const unsigned long QNH_GPS_SAMPLE_MS = 1000;   // one sample a second
const int   QNH_GPS_MIN_SAMPLES  = 60;     // good samples before the prompt appears (~1 min)
const int   QNH_GPS_AVG_SAMPLES  = 120;    // averaging length (~2 min)
const float QNH_PROMPT_TOL_HPA   = 1.0;    // prompt hides when the knob is this close
const bool  QNH_PROMPT_HIDE_AT_STD = true; // no prompt when deliberately set to STD (1013)

// BMP280 calibration - added to every pressure reading (hPa).
// Negative = sensor reads too high = altitude shows too LOW.
// Tune: set the knob to today's local QNH (e.g. Dublin METAR), stand somewhere
// of known height, and adjust until the altitude matches. 1 hPa ~ 27 ft.
// -4.4 = first estimate from 11 Dec 2026 (read 120 ft at QNH 1021, actual ~240 ft).
const float BARO_OFFSET_HPA = -4.4;

// ---------------------------------------------------------------
// Knob (mode switching + per-mode setting)
// ---------------------------------------------------------------
// The bottom and top KNOB_END_ZONE of the knob's travel switch modes
// (top = next mode, bottom = previous). The middle sets the current
// mode's value (QNH / G scale / timer target).
//const float KNOB_END_ZONE   = 0.03;   // 3% at each end
const float KNOB_END_ZONE   = 0.0;    // mode button switches modes now - knob uses its full travel for settings
const float KNOB_REARM_ZONE = 0.08;   // must come back past 8% before another switch
const unsigned long KNOB_DWELL_MS = 500;   // hold in the end zone this long to switch

// After a switch the new mode keeps its stored value until the knob is
// turned past it ("pickup"), so e.g. QNH survives a trip round the modes.
const float KNOB_PICKUP_TOL = 0.015;

// true  = pickup as above: after a mode change the knob does nothing until
//         it's turned past that mode's stored value (keeps e.g. QNH safe)
// false = no pickup: after a mode change the knob takes over straight away,
//         and the setting jumps to wherever the knob is pointing
const bool KNOB_PICKUP = false;

// The value a mode goes back to when you sweep to an end to leave it:
// the last value the knob sat still at for KNOB_SETTLE_MS.
const unsigned long KNOB_SETTLE_MS = 1000;
const float KNOB_SETTLE_TOL = 0.01;

// ---------------------------------------------------------------
// Redraw thresholds - only redraw when the value has moved this much
// ---------------------------------------------------------------
const float SPEED_REDRAW_KMH   = 0.25;  // ~2px on the speed tape
const float ALT_REDRAW_FT      = 0.5;   // ~2px on the altitude tape
const float ATTITUDE_REDRAW_PX = 1.0;   // horizon must move a full pixel

// ---------------------------------------------------------------
// Attitude window drawing method
// ---------------------------------------------------------------
// 1 = dirty rectangles: only redraw the small areas round each ladder
//     line, the "10" labels and the sky/ground boundary (much less data)
// 0 = full redraw: whole window in 3 bands every time (the old method)
#define ATTITUDE_DIRTY_RENDER 1

// Safety net: do a full redraw at least this often, even in dirty mode
const unsigned long ATTITUDE_FULL_REDRAW_MS = 5000;

// If a pitch change is so big the dirty areas add up to more than this
// fraction of the window, just do a full redraw instead
const float ATTITUDE_DIRTY_MAX_FRACTION = 0.5;

// ---------------------------------------------------------------
// Screen layout (480x320, landscape) - PFD
// ---------------------------------------------------------------
const int WIDTH  = 480;
const int HEIGHT = 320;

const int OUTER_GAP      = 3;
const int TAPE_WIDTH     = 80;
const int HORIZON_LEFT   = TAPE_WIDTH + 2 * OUTER_GAP;
const int HORIZON_WIDTH  = WIDTH - 2 * HORIZON_LEFT;
const int BLACK_HEIGHT   = 40;
const int HORIZON_HEIGHT = HEIGHT - (BLACK_HEIGHT * 2);
const int MIDDLE         = HEIGHT / 2;

const int WINDOW_TOP    = BLACK_HEIGHT;
const int WINDOW_BOTTOM = BLACK_HEIGHT + HORIZON_HEIGHT;

const float PX_PER_DEG = HORIZON_HEIGHT / 35.0;

const int BAND_HEIGHT  = 80;
const int CENTER_BANDS = (WINDOW_BOTTOM - WINDOW_TOP) / BAND_HEIGHT;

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
const uint16_t colourPromptCyan = rgb565(0, 220, 255);   // "SET 1021" QNH prompt