// knob.cpp

#include "knob.h"
#include "config.h"

static const int MAX_MODES = 8;

static int   nModes = 1;
static int   active = 0;
static float value[MAX_MODES];     // stored setting per mode, 0..1
static float settled[MAX_MODES];   // last value the knob sat still at (restored on leaving)

// Settle tracking for the active mode
static float candidate = 0;
static unsigned long candidateSinceMs = 0;

// Pickup
static bool locked   = false;
static int  lockSide = 0;          // which side of the stored value the knob started on

// Mode switching
static bool armed = false;         // must be out of the end zones before a switch can fire
static unsigned long dwellStartMs = 0;

static bool changedFlag = false;
static unsigned long lastReadMs = 0;


// Knob position 0..1 (8-sample average)
static float readKnob() {
  long raw = 0;
  for (int i = 0; i < 8; i++) raw += analogRead(KNOB_PIN);
  raw /= 8;
  return raw / 4095.0;
}

// Middle part of the travel stretched back to 0..1
static float toSetting(float p) {
  float u = (p - KNOB_END_ZONE) / (1.0 - 2.0 * KNOB_END_ZONE);
  return constrain(u, 0.0f, 1.0f);
}


void knobBegin(int numModes, int startMode, const float *defaults) {
  analogReadResolution(12);                       // 0..4095
  analogSetPinAttenuation(KNOB_PIN, ADC_11db);    // full 0..3.3V

  nModes = min(numModes, MAX_MODES);
  active = startMode;
  for (int i = 0; i < nModes; i++) value[i] = settled[i] = defaults[i];

  // The start mode follows the knob straight away (like the old QNH pot)
  value[active] = settled[active] = toSetting(readKnob());
  candidate = value[active];
  candidateSinceMs = millis();

  locked = false;
  armed  = false;      // if it boots sitting at an end, don't switch until it's moved away
  changedFlag = true;
}


int knobUpdate(unsigned long nowMs) {
  if (nowMs - lastReadMs < KNOB_READ_INTERVAL_MS) return 0;
  lastReadMs = nowMs;

  float p = readKnob();

  // ---- Ends: mode switching ----
  bool atMin = p < KNOB_END_ZONE;
  bool atMax = p > 1.0 - KNOB_END_ZONE;
  if (atMin || atMax) {
    if (armed) {
      if (dwellStartMs == 0) dwellStartMs = nowMs;
      if (nowMs - dwellStartMs >= KNOB_DWELL_MS) {
        armed = false;
        dwellStartMs = 0;
        // Undo the sweep - the mode we're leaving goes back to its last steady value
        if (value[active] != settled[active]) {
          value[active] = settled[active];
          changedFlag = true;
        }
    
               //return atMax ? +1 : -1;   // top = next, bottom = previous - confusing, swapped between two modes
        return +1;                   // either end = next mode
      }
    }
    return 0;   // the setting doesn't follow while sitting in an end zone
  }
  dwellStartMs = 0;
  if (p > KNOB_REARM_ZONE && p < 1.0 - KNOB_REARM_ZONE) armed = true;

  // ---- Middle: the active mode's setting ----
  float u = toSetting(p);

  if (locked) {
    int side = (u > value[active]) ? 1 : -1;
    bool pickedUp = fabs(u - value[active]) < KNOB_PICKUP_TOL ||        // landed on it
                    (lockSide != 0 && side != lockSide) ||               // crossed it
                    (value[active] > 0.95 && u > 0.95) ||                // stored value at the top...
                    (value[active] < 0.05 && u < 0.05);                  // ...or bottom of the range
    if (!pickedUp) {
      lockSide = side;
      return 0;
    }
    locked = false;
  }

  if (fabs(u - value[active]) > 0.002) {
    value[active] = u;
    changedFlag = true;
  }

  // Track the value the knob is sitting still at
  if (fabs(value[active] - candidate) > KNOB_SETTLE_TOL) {
    candidate = value[active];
    candidateSinceMs = nowMs;
  } else if (nowMs - candidateSinceMs >= KNOB_SETTLE_MS) {
    settled[active] = value[active];
  }

  return 0;
}


void knobSelectMode(int mode) {
  active   = mode;
  //locked   = true;
  locked   = KNOB_PICKUP;          // see config.h - false = knob takes over straight away
  lockSide = 0;
  settled[active]  = value[active];
  candidate        = value[active];
  candidateSinceMs = millis();
  changedFlag = false;
}

float knobValue(int mode) { return value[mode]; }

bool knobChanged() {
  bool c = changedFlag;
  changedFlag = false;
  return c;
}

bool knobLocked() { return locked; }