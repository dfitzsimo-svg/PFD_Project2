// car_pfd_modes.ino - car-mounted 737-style PFD on ESP32 + ILI9488,
// with three modes: PFD, G-meter and 0-XX km/h timer.
//
// MODE BUTTON (MODE_BTN_PIN in config.h):                          // NEW
//   press -> next mode                                             // NEW
//
// KNOB (the old QNH pot, GPIO34):
//   turn fully clockwise and hold ~0.5s  -> next mode
//   turn fully anticlockwise and hold    -> previous mode
//   anywhere in between                  -> this mode's setting
//       PFD = QNH, G-meter = scale, timer = target speed
//   After a switch the setting is "locked" until the knob is turned past
//   the stored value, so e.g. QNH isn't lost when you come back.
//
// Files:
//   config.h        pins, timings, layout, colours (tune things here)
//   sensors.h/.cpp  MPU-6050 (pitch + G), BMP280 altitude, NEO-6M speed (5Hz)
//   knob.h/.cpp     mode switching + per-mode setting with pickup
//   display.h/.cpp  the screen + PFD drawing
//   pfd / gmeter / timer   one file pair per mode
//   triangles / attitude_marks / pitch_bug / tape_boxes / curved_scales
//                   PFD drawing pieces (unchanged)

#include "config.h"
#include "sensors.h"
#include "display.h"
#include "knob.h"
#include "pfd.h"
#include "gmeter.h"
#include "timer.h"

enum Mode { MODE_PFD, MODE_GMETER, MODE_TIMER, NUM_MODES };
static int mode = MODE_PFD;     // mode at power-up

// ---- Mode button ----                                            // NEW
// The interrupt only sets a flag; loop() does the actual switch.   // NEW
static volatile bool modeBtnFlag = false;                           // NEW
static unsigned long lastModeBtnMs = 0;                             // NEW

static void IRAM_ATTR onModeBtn() {                                 // NEW
  modeBtnFlag = true;                                               // NEW
}                                                                   // NEW


// Hand a mode its knob value (0..1). `active` = it's on screen, so it
// may redraw; otherwise it just stores the setting.
static void applyKnob(int m, bool active) {
  float u = knobValue(m);
  switch (m) {
    case MODE_PFD:    pfdSetKnob(u, active);    break;
    case MODE_GMETER: gmeterSetKnob(u, active); break;
    case MODE_TIMER:  timerSetKnob(u, active);  break;
  }
}

static void enterMode(int m) {
  switch (m) {
    case MODE_PFD:    pfdEnter();    break;
    case MODE_GMETER: gmeterEnter(); break;
    case MODE_TIMER:  timerEnter();  break;
  }
}

static void exitMode(int m) {
  if (m == MODE_TIMER) timerExit();
}

// Move to the next (+1) or previous (-1) mode. Used by both the      // NEW
// knob ends and the mode button, so they behave exactly the same.  // NEW
static void switchMode(int dir) {                                   // NEW
  applyKnob(mode, false);          // mode we're leaving gets its pre-sweep value back
  exitMode(mode);
  mode = (mode + dir + NUM_MODES) % NUM_MODES;
  knobSelectMode(mode);
  enterMode(mode);
  Serial.print("Mode: ");
  Serial.println(mode == MODE_PFD ? "PFD" : mode == MODE_GMETER ? "G-METER" : "TIMER");
}                                                                   // NEW


void setup() {
  Serial.begin(115200);

  displayBegin();
  gmeterBegin();
  displayMessage("KEEP STILL");
  sensorsBegin();          // includes the ~1.2s boot zeroing
  //gmeterBegin();
  timerBegin();

  // Starting knob values for each mode (0..1). The start mode (PFD)
  // takes the knob's actual position instead, like the old QNH pot.
  //                                 PFD (unused)  G-meter: 1.0g     timer: 0-100
  const float knobDefaults[NUM_MODES] = { 0.5f,    3.0f / 7.0f,      1.0f };
  knobBegin(NUM_MODES, mode, knobDefaults);
  knobChanged();                       // clear the start-up flag...
  applyKnob(MODE_PFD, false);          // ...and set QNH from the knob before the first draw

  // Mode button - interrupt on the falling edge (press)            // NEW
  pinMode(MODE_BTN_PIN, INPUT);                                     // NEW
  attachInterrupt(digitalPinToInterrupt(MODE_BTN_PIN), onModeBtn, FALLING);  // NEW

  enterMode(mode);
  modeBtnFlag = false;   // ignore anything that happened during boot   // NEW
}


void loop() {
  unsigned long nowMs = millis();

  // ---- Sensors - always running, whatever mode is on screen ----
  SensorEvents ev = sensorsUpdate(nowMs);
  if (ev.imu) {

    gmeterOnImu();                                   // peaks record in every mode
    if (mode == MODE_TIMER) timerOnImu(nowMs);
  }
  if (ev.speed && mode == MODE_TIMER) timerOnSpeed(sensorSpeedKmh(), sensorSpeedTimeMs());

  // ---- Mode button ----                                          // NEW
  if (modeBtnFlag) {                                                // NEW
    modeBtnFlag = false;                                            // NEW
    if (nowMs - lastModeBtnMs > MODE_BTN_LOCKOUT_MS) {              // NEW
      lastModeBtnMs = nowMs;                                        // NEW
      switchMode(+1);                                               // NEW
      return;                                                       // NEW
    }                                                               // NEW
  }                                                                 // NEW

  // ---- Knob ----
  int sw = knobUpdate(nowMs);
  if (sw != 0) {
    switchMode(sw);                                                 // NEW
    //applyKnob(mode, false);          // mode we're leaving gets its pre-sweep value back
    //exitMode(mode);
    //mode = (mode + sw + NUM_MODES) % NUM_MODES;
    //knobSelectMode(mode);
    //enterMode(mode);
    //Serial.print("Mode: ");
    //Serial.println(mode == MODE_PFD ? "PFD" : mode == MODE_GMETER ? "G-METER" : "TIMER");
    return;
  }
  if (knobChanged()) applyKnob(mode, true);

  // ---- Current mode ----
  switch (mode) {
    case MODE_PFD:    pfdUpdate(nowMs);    break;
    case MODE_GMETER: gmeterUpdate(nowMs); break;
    case MODE_TIMER:  timerUpdate(nowMs);  break;
  }
}
