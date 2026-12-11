// gmeter.h - G-meter mode (from the Gmeter_colour sketch)

#pragma once

void gmeterBegin();                        // once in setup() - creates the patch sprite
void gmeterEnter();                        // draw the whole screen
void gmeterOnImu();                        // every IMU sample, in ANY mode (keeps peaks recording)
void gmeterUpdate(unsigned long nowMs);    // dot 50fps, numbers 10Hz
void gmeterSetKnob(float u, bool active);  // knob 0..1 -> scale
