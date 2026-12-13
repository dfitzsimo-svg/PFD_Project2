// pfd.cpp

#include "pfd.h"
#include "config.h"
#include "sensors.h"
#include "display.h"

static unsigned long lastFrameMs = 0;

// GPS QNH prompt currently on screen - only redrawn when it changes
static char lastPrompt[16] = "";
static uint16_t lastPromptColour = 0;
static unsigned long lastPromptCheckMs = 0;

#if DEBUG_FRAME_TIMING
static unsigned long statLastPrintMs = 0;
static unsigned long statWorstUs = 0;
static int statFrames = 0;
static int statRedraws = 0;
static long statPixels = 0;     // attitude pixels sent this second
#endif


void pfdEnter() {
  displayDrawStaticFrame(sensorQnhHpa(), sensorSpeedKmh(), sensorAltitudeFt());
  lastFrameMs = 0;
  strcpy(lastPrompt, "~");     // screen was just cleared - force the prompt to redraw
  lastPromptCheckMs = 0;
}


// Works out what the top-bar QNH prompt should say:
//   GPS still averaging          -> "GPS QNH..." (grey)
//   knob more than 1 hPa off     -> "SET 1021"   (cyan)
//   knob close enough, or STD    -> nothing
static void updateQnhPrompt(unsigned long nowMs) {
  if (nowMs - lastPromptCheckMs < 500) return;   // twice a second is plenty
  lastPromptCheckMs = nowMs;

  char text[16] = "";
  uint16_t colour = colourGrey;
  float set = sensorQnhHpa();

  if (sensorGpsQnhReady()) {
    float sug = sensorGpsQnhHpa();
    bool atStd = (set == QNH_STD);
    if (!(atStd && QNH_PROMPT_HIDE_AT_STD) && fabs(sug - set) >= QNH_PROMPT_TOL_HPA) {
      snprintf(text, sizeof(text), "SET %d", (int)roundf(sug));
      colour = colourPromptCyan;
    }
  } else if (sensorGpsQnhCollecting()) {
    strcpy(text, "GPS QNH...");
  }

  if (strcmp(text, lastPrompt) != 0 || colour != lastPromptColour) {
    displayDrawQnhPrompt(text, colour);
    strcpy(lastPrompt, text);
    lastPromptColour = colour;
  }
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
  updateQnhPrompt(nowMs);
  bool redrew = displayUpdateAttitude(sensorPitchDeg());

#if DEBUG_FRAME_TIMING
  unsigned long frameUs = micros() - frameStartUs;
  if (frameUs > statWorstUs) statWorstUs = frameUs;
  statFrames++;
  if (redrew) {
    statRedraws++;
    statPixels += displayLastAttitudePixels();
  }

  if (nowMs - statLastPrintMs >= 1000) {
    statLastPrintMs = nowMs;
    Serial.print("frames: ");
    Serial.print(statFrames);
    Serial.print("   attitude redraws: ");
    Serial.print(statRedraws);
    Serial.print("   worst frame: ");
    Serial.print(statWorstUs / 1000.0, 1);
    Serial.print(" ms   avg attitude px/redraw: ");
    Serial.println(statRedraws ? statPixels / statRedraws : 0);
    statFrames = 0;
    statRedraws = 0;
    statWorstUs = 0;
    statPixels = 0;
  }
#else
  (void)redrew;
#endif
}