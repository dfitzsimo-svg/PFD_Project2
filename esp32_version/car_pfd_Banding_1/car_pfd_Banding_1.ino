// car_pfd_Banding.ino - car-mounted 737-style PFD on ESP32 + ILI9488
//
//   config.h        pins, timings, layout, colours (tune things here)
//   sensors.h/.cpp  MPU-6050 pitch, BMP280 altitude, NEO-6M speed, QNH pot
//   display.h/.cpp  static frame, tapes, attitude window
//   triangles / attitude_marks / pitch_bug / tape_boxes / curved_scales
//                   individual drawing pieces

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


void setup() {
  Serial.begin(115200);

  displayBegin();
  sensorsBegin();   // includes the 1-second level-on-boot
  displayDrawStaticFrame(sensorQnhHpa(), sensorSpeedKmh(), sensorAltitudeFt());
}


void loop() {
  unsigned long nowMs = millis();

  // Sensors run every loop, independent of the frame cap.
  sensorsUpdate(nowMs);

  if (sensorQnhChanged()) {
    displayDrawBaroLabel(sensorQnhHpa());
  }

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
#endif
}
