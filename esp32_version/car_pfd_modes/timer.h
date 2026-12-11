// timer.h - 0-XX km/h timer mode (from the Speed_timer sketch)

#pragma once

void timerBegin();                                  // once in setup()
void timerEnter();                                  // draw the whole screen (last run's graph comes back)
void timerExit();                                   // leaving the mode cancels an armed / running run
void timerOnImu(unsigned long nowMs);               // every IMU sample while in timer mode
void timerOnSpeed(float spd, unsigned long t);      // every GPS speed while in timer mode
void timerUpdate(unsigned long nowMs);              // samples, auto-arm, timeout, screen
void timerSetKnob(float u, bool active);            // knob 0..1 -> target speed
