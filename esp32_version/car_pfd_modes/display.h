// display.h - the screen, plus the PFD's drawing.
// The G-meter and timer draw straight onto the same `tft`.

#pragma once
#include <TFT_eSPI.h>

extern TFT_eSPI tft;   // one screen object, shared by every mode

// Call once at the start of setup(): screen init + PFD centre sprite.
void displayBegin();

// Plain message in the middle of a black screen (e.g. "KEEP STILL").
void displayMessage(const char *msg);

// ---- PFD ----
// Draws the whole static frame and forces the tapes and attitude window
// to redraw. Called every time the PFD mode is entered.
void displayDrawStaticFrame(float qnhHpa, float speedKmh, float altitudeFt);

// Baro setting in the top-right black bar ("STD" or e.g. "1009").
void displayDrawBaroLabel(float qnhHpa);

// GPS QNH prompt in the top bar (e.g. "SET 1021"). "" clears it.
void displayDrawQnhPrompt(const char *text, uint16_t colour);

// Redraws a tape only if its value has moved past its threshold.
void displayUpdateTapes(float speedKmh, float altitudeFt);

// Redraws the attitude window only if the horizon has moved at least
// ATTITUDE_REDRAW_PX. Returns true if it actually redrew.
bool displayUpdateAttitude(float pitchDeg);

// Pixels sent by the most recent attitude redraw (for DEBUG_FRAME_TIMING)
long displayLastAttitudePixels();