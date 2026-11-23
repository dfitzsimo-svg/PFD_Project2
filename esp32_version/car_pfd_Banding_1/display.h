// display.h - everything that draws on the ILI9488.

#pragma once

// Call once at the start of setup(): screen init + centre sprite.
void displayBegin();

// Draws the whole static frame. Call once after sensorsBegin().
void displayDrawStaticFrame(float qnhHpa, float speedKmh, float altitudeFt);

// Baro setting in the top-right black bar ("STD" or e.g. "1009").
void displayDrawBaroLabel(float qnhHpa);

// Redraws a tape only if its value has moved past its threshold.
void displayUpdateTapes(float speedKmh, float altitudeFt);

// Redraws the attitude window only if the horizon has moved at least
// ATTITUDE_REDRAW_PX. Returns true if it actually redrew.
bool displayUpdateAttitude(float pitchDeg);
