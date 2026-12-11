// pfd.cpp

#include "pfd.h"
#include "config.h"
#include "sensors.h"
#include "display.h"

static unsigned long lastFrameMs = 0;

#if DEBUG_FRAME_TIMING
static unsigned long statLastPrintMs = 0;
static unsigned long statWorstUs = 0;
static int statFrames = 0;
static int statRedraws = 0;
#endif


void pfdEnter() {
  displayDrawStaticFrame(sensorQnhHpa(), sensorSpeedKmh(), sensorAltitudeFt());
  lastFrameMs = 0;
}


// Knob 0..1 -> QNH. Only changes once the knob has moved more than
// 0.6 hPa, which stops it flickering between two values (same as before).
void pfdSetKnob(float u, bool active) {
  float hpa = QNH_MIN + (QNH_MAX - QNH_MIN) * u;
  float cur = sensorQnhHpa();
  if (fabs(hpa - cur) <= 0.6) return;

  float q = roundf(hpa);
  if (q == 1013.0) q = QNH_STD;   // snap to exact standard
  if (q == cur) return;

  sensorsSetQnh(q);
  if (active) displayDrawBaroLabel(q);

  Serial.print("QNH: ");
  Serial.println(q);
}


void pfdUpdate(unsigned long nowMs) {
  // ---- Frame cap (~30fps) ----
  if (nowMs - lastFrameMs < FRAME_INTERVAL_MS) return;
  lastFrameMs = nowMs;

#if DEBUG_FRAME_TIMING
  unsigned long frameStartUs = micros();
#endif

  displayUpdateTapes(sensorSpeedKmh(), sensorAltitudeFt());
  bool redrew = displayUpdateAttitude(sensorPitchDeg());

#if DEBUG_FRAME_TIMING
  unsigned long frameUs = micros() - frameStartUs;
  if (frameUs > statWorstUs) statWorstUs = frameUs;
  statFrames++;
  if (redrew) statRedraws++;

  if (nowMs - statLastPrintMs >= 1000) {
    statLastPrintMs = nowMs;
    Serial.print("frames: ");
    Serial.print(statFrames);
    Serial.print("   attitude redraws: ");
    Serial.print(statRedraws);
    Serial.print("   worst frame: ");
    Serial.print(statWorstUs / 1000.0, 1);
    Serial.println(" ms");
    statFrames = 0;
    statRedraws = 0;
    statWorstUs = 0;
  }
#else
  (void)redrew;
#endif
}
