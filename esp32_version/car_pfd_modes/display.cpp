// display.cpp

#include "display.h"
#include <TFT_eSPI.h>
#include "config.h"
#include "triangles.h"
#include "attitude_marks.h"
#include "pitch_bug.h"
#include "tape_boxes.h"
#include "curved_scales.h"

TFT_eSPI           tft = TFT_eSPI();   // shared with the G-meter and timer (was static)
//static TFT_eSPI    tft = TFT_eSPI();
static TFT_eSprite centerBand = TFT_eSprite(&tft);

// What's currently on screen. Floats, so sub-unit changes are
// compared properly (they were ints before - see notes in chat).
static float lastSpeedDrawn = -1000.0;
static float lastAltDrawn   = -100000.0;

// Horizon position currently on screen, in pixels from the middle.
static int  lastHorizonPx   = 0;
static bool attitudeDrawnOnce = false;


// =================================================================
// Setup
// =================================================================

void displayBegin() {
  tft.init();
  tft.setRotation(1);

  centerBand.setColorDepth(16);
  bool ok = centerBand.createSprite(HORIZON_WIDTH, BAND_HEIGHT);
  Serial.println(ok ? "Center band sprite created OK" : "Center band sprite FAILED");
}

void displayMessage(const char *msg) {
  tft.fillScreen(TFT_BLACK);
  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(msg, WIDTH / 2, HEIGHT / 2);
  tft.setTextDatum(TL_DATUM);
}

void displayDrawBaroLabel(float qnhHpa) {
  int rightEdge = HORIZON_LEFT + HORIZON_WIDTH - 8;
  tft.fillRect(rightEdge - 60, BLACK_HEIGHT / 2 - 10, 60, 20, TFT_BLACK);

  char baroText[8];
  if (qnhHpa == QNH_STD) strcpy(baroText, "STD");
  else snprintf(baroText, sizeof(baroText), "%d", (int)qnhHpa);

  tft.setTextSize(2);
  tft.setTextColor(colourAppGreen, TFT_BLACK);
  tft.setTextDatum(MR_DATUM);
  tft.drawString(baroText, rightEdge, BLACK_HEIGHT / 2);
  tft.setTextDatum(TL_DATUM);
}

void displayDrawStaticFrame(float qnhHpa, float speedKmh, float altitudeFt) {
  tft.fillScreen(TFT_BLACK);

  // Sky / ground (overwritten by the first attitude frame anyway)
  tft.fillRect(HORIZON_LEFT, WINDOW_TOP, HORIZON_WIDTH, HORIZON_HEIGHT / 2, colourBlue);
  tft.fillRect(HORIZON_LEFT, MIDDLE,     HORIZON_WIDTH, HORIZON_HEIGHT / 2, colourBrown);

  // Tape backgrounds
  tft.fillRect(OUTER_GAP, OUTER_GAP, TAPE_WIDTH, tapeH, colourGrey);
  tft.fillRect((OUTER_GAP * 2) + TAPE_WIDTH + HORIZON_WIDTH + OUTER_GAP,
               OUTER_GAP, TAPE_WIDTH, tapeH, colourGrey);

  // Heading arc at the bottom
  tft.fillCircle(bottomCircleCx, bottomCircleCy, bottomCircleRadius, colourGrey);
  drawHeadingMarks(tft, bottomCircleCx, bottomCircleCy, bottomCircleRadius);

  // Black gaps around everything
  tft.fillRect(0, 0, WIDTH, OUTER_GAP, TFT_BLACK);
  tft.fillRect(0, HEIGHT - OUTER_GAP, WIDTH, OUTER_GAP, TFT_BLACK);
  tft.fillRect(0, 0, OUTER_GAP, HEIGHT, TFT_BLACK);
  tft.fillRect(OUTER_GAP + TAPE_WIDTH, 0, OUTER_GAP, HEIGHT, TFT_BLACK);
  tft.fillRect(HORIZON_LEFT + HORIZON_WIDTH, 0, OUTER_GAP, HEIGHT, TFT_BLACK);

  // Top bar labels
  tft.setTextSize(2);
  tft.setTextColor(colourAppGreen, TFT_BLACK);
  tft.setTextDatum(ML_DATUM);
  tft.drawString("APP", HORIZON_LEFT + 8, BLACK_HEIGHT / 2);
  tft.setTextDatum(TL_DATUM);
  displayDrawBaroLabel(qnhHpa);

  // Heading pointer triangle
  {
    int cx = HORIZON_LEFT + HORIZON_WIDTH / 2;
    int absCy = 285;
    int triBase = 20, triHeight = 15;
    tft.fillTriangle(cx - triBase / 2, absCy, cx + triBase / 2, absCy,
                     cx, absCy + triHeight, TFT_BLACK);
    tft.drawTriangle(cx - triBase / 2, absCy, cx + triBase / 2, absCy,
                     cx, absCy + triHeight, TFT_WHITE);
  }

  // Tapes
  drawSpeedTapeValues(tft, leftX, OUTER_GAP, TAPE_WIDTH, tapeH, speedKmh);
  drawAltitudeTapeValues(tft, rightX, OUTER_GAP, TAPE_WIDTH, tapeH, altitudeFt);
  lastSpeedDrawn = speedKmh;
  lastAltDrawn   = altitudeFt;

  // Coming back from another mode - make sure the attitude window is
  // drawn on the next frame even if pitch hasn't moved
  attitudeDrawnOnce = false;
}


// =================================================================
// Tapes
// =================================================================

// Clip each tape redraw to the tape's own rectangle, so it never draws
// into the black gap or the horizon window. The bits of the readout box
// outside the tape are drawn once in the static frame and never touched.

//Test below
static void redrawSpeedTape(float speedKmh) {
  tft.setViewport(OUTER_GAP, OUTER_GAP, TAPE_WIDTH, tapeH, false);  // false = keep screen coordinates
  tft.fillRect(OUTER_GAP, OUTER_GAP, TAPE_WIDTH, tapeH, colourGrey);
  drawSpeedTapeValues(tft, leftX, OUTER_GAP, TAPE_WIDTH, tapeH, speedKmh);
  tft.resetViewport();
}

static void redrawAltitudeTape(float altitudeFt) {
  int altTapeX = (OUTER_GAP * 2) + TAPE_WIDTH + HORIZON_WIDTH + OUTER_GAP;
  tft.setViewport(altTapeX, OUTER_GAP, TAPE_WIDTH, tapeH, false);
  tft.fillRect(altTapeX, OUTER_GAP, TAPE_WIDTH, tapeH, colourGrey);
  drawAltitudeTapeValues(tft, rightX, OUTER_GAP, TAPE_WIDTH, tapeH, altitudeFt);
  tft.resetViewport();
}
//Test above

// static void redrawSpeedTape(float speedKmh) {
//   tft.fillRect(OUTER_GAP, OUTER_GAP, TAPE_WIDTH, tapeH, colourGrey);
//   drawSpeedTapeValues(tft, leftX, OUTER_GAP, TAPE_WIDTH, tapeH, speedKmh);
//   tft.fillRect(OUTER_GAP + TAPE_WIDTH, 0, OUTER_GAP, HEIGHT, TFT_BLACK);
// }

// static void redrawAltitudeTape(float altitudeFt) {
//   int altTapeX = (OUTER_GAP * 2) + TAPE_WIDTH + HORIZON_WIDTH + OUTER_GAP;
//   tft.fillRect(altTapeX, OUTER_GAP, TAPE_WIDTH, tapeH, colourGrey);
//   drawAltitudeTapeValues(tft, rightX, OUTER_GAP, TAPE_WIDTH, tapeH, altitudeFt);
//   tft.fillRect(HORIZON_LEFT + HORIZON_WIDTH, 0, OUTER_GAP, HEIGHT, TFT_BLACK);
// }

void displayUpdateTapes(float speedKmh, float altitudeFt) {
  if (fabs(speedKmh - lastSpeedDrawn) >= SPEED_REDRAW_KMH) {
    lastSpeedDrawn = speedKmh;
    redrawSpeedTape(speedKmh);
  }
  if (fabs(altitudeFt - lastAltDrawn) >= ALT_REDRAW_FT) {
    lastAltDrawn = altitudeFt;
    redrawAltitudeTape(altitudeFt);
  }
}


// =================================================================
// Attitude window
// =================================================================

// Readout box edges painted into the sprite so they arrive already
// correct - no second draw on top, nothing to flicker.
static void paintReadoutBoxEdges(int bandTop) {
  int boxTopLocal = BOX_Y - bandTop;
  int boxBotLocal = BOX_Y + BOX_HEIGHT - bandTop;
  if (boxBotLocal <= 0 || boxTopLocal >= BAND_HEIGHT) return;

  int leftOverlapW  = (leftX + BOX_WIDTH) - HORIZON_LEFT;
  int rightOverlapX = rightX - HORIZON_LEFT;
  int rightOverlapW = (HORIZON_LEFT + HORIZON_WIDTH) - rightX;

  centerBand.fillRect(0, boxTopLocal, leftOverlapW, BOX_HEIGHT, TFT_BLACK);
  centerBand.drawFastVLine(leftOverlapW - 1, boxTopLocal, BOX_HEIGHT, TFT_WHITE);
  centerBand.drawFastHLine(0, boxTopLocal, leftOverlapW, TFT_WHITE);
  centerBand.drawFastHLine(0, boxBotLocal - 1, leftOverlapW, TFT_WHITE);

  centerBand.fillRect(rightOverlapX, boxTopLocal, rightOverlapW, BOX_HEIGHT, TFT_BLACK);
  centerBand.drawFastVLine(rightOverlapX, boxTopLocal, BOX_HEIGHT, TFT_WHITE);
  centerBand.drawFastHLine(rightOverlapX, boxTopLocal, rightOverlapW, TFT_WHITE);
  centerBand.drawFastHLine(rightOverlapX, boxBotLocal - 1, rightOverlapW, TFT_WHITE);
}

bool displayUpdateAttitude(float pitchDeg) {
  // ---- Fix 2: skip the redraw if the horizon hasn't moved ----
  // Compare the exact (float) position against what's on screen and
  // only redraw once it's a full pixel away. This gives about half a
  // pixel of dead band, so sensor noise sitting on a pixel boundary
  // can't make it flip back and forth.
  // Everything else in this window (roll marks, pitch bug, triangles)
  // is fixed, so pitch is the only thing that can change it. If roll
  // is added later, it needs its own check here too.
  float targetPx = pitchDeg * PX_PER_DEG;
  if (attitudeDrawnOnce && fabs(targetPx - lastHorizonPx) < ATTITUDE_REDRAW_PX) {
    return false;
  }
  int pitchPixelOffset = (int)roundf(targetPx);
  lastHorizonPx = pitchPixelOffset;
  attitudeDrawnOnce = true;

  int horizonY = MIDDLE + pitchPixelOffset;
  if (horizonY < WINDOW_TOP)    horizonY = WINDOW_TOP;
  if (horizonY > WINDOW_BOTTOM) horizonY = WINDOW_BOTTOM;

  // ---- 3 banded sprite pushes ----
  for (int cb = 0; cb < CENTER_BANDS; cb++) {
    int bandTop = WINDOW_TOP + cb * BAND_HEIGHT;

    centerBand.fillSprite(colourBlue);
    centerBand.fillRect(0, horizonY - bandTop, HORIZON_WIDTH,
                        WINDOW_BOTTOM - horizonY, colourBrown);

    drawAttitudeMarks(centerBand, 0, BLACK_HEIGHT + pitchPixelOffset - bandTop,
                      HORIZON_WIDTH, HORIZON_HEIGHT);
    drawRollMarks(centerBand, 0, BLACK_HEIGHT - bandTop,
                  HORIZON_WIDTH, HORIZON_HEIGHT);
    drawPitchBug(centerBand, 0, BLACK_HEIGHT - bandTop,
                 HORIZON_WIDTH, HORIZON_HEIGHT, 0.0);
    drawTriangles(centerBand, 0, HORIZON_WIDTH, bandTop, BAND_HEIGHT);
    paintReadoutBoxEdges(bandTop);

    centerBand.pushSprite(HORIZON_LEFT, bandTop);
  }
  return true;
}
