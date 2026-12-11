// pfd.h - PFD mode (what car_pfd_Banding_1's loop() used to do)

#pragma once

void pfdEnter();                          // draw the static frame
void pfdUpdate(unsigned long nowMs);      // tapes + attitude, ~30fps
void pfdSetKnob(float u, bool active);    // knob 0..1 -> QNH
