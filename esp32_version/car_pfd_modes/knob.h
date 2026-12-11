// knob.h - the pot on GPIO34 (was QNH only).
//
//   Turn to either END and hold ~0.5s  ->  switch mode
//        top end = next mode, bottom end = previous mode
//   Anywhere in the MIDDLE             ->  set the current mode's value
//        PFD = QNH, G-meter = scale, timer = target speed
//
// Each mode remembers its own value (0..1). After a mode switch the knob
// is "locked" until you turn it past the stored value, then it picks it
// up and follows. Sweeping to an end to leave a mode puts that mode's
// value back to where it was before the sweep.

#pragma once

// Call once in setup(). defaults[] = starting value (0..1) for each mode.
// The start mode takes the knob's current position instead.
void knobBegin(int numModes, int startMode, const float *defaults);

// Call every loop(). Returns +1 (next mode), -1 (previous mode) or 0.
int knobUpdate(unsigned long nowMs);

// Call after a switch with the new mode.
void knobSelectMode(int mode);

// Stored value (0..1) for a mode.
float knobValue(int mode);

// True once after the active mode's value changed (then false again).
bool knobChanged();

// True while waiting for the knob to pick up the stored value.
bool knobLocked();
