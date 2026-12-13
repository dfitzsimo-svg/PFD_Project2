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

// Dirty-rectangle bookkeeping
static unsigned long lastFullAttitudeMs = 0;   // when the last full redraw happened
static long lastAttitudePixels = 0;            // pixels sent by the last attitude redraw (debug)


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

// GPS QNH prompt in the middle of the top black bar, between "APP" and
// the baro setting. Empty text = clear it.
void displayDrawQnhPrompt(const char *text, uint16_t colour) {
  int cx = HORIZON_LEFT + HORIZON_WIDTH / 2;
  tft.fillRect(cx - 85, BLACK_HEIGHT / 2 - 10, 170, 20, TFT_BLACK);
  if (text[0] == 0) return;

  tft.setTextSize(2);
  tft.setTextColor(colour, TFT_BLACK);
  tft.setTextDatum(MC_DATUM);
  tft.drawString(text, cx, BLACK_HEIGHT / 2);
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
// offX   = how far the sprite's left edge is from the window's left edge
// topAbs = screen row of the sprite's top edge
// h      = sprite area height being drawn
// (Band redraws use offX = 0, h = BAND_HEIGHT - same result as before.)
static void paintReadoutBoxEdges(int offX, int topAbs, int h) {
  int boxTopLocal = BOX_Y - topAbs;
  int boxBotLocal = BOX_Y + BOX_HEIGHT - topAbs;
  if (boxBotLocal <= 0 || boxTopLocal >= h) return;

  int leftOverlapW  = (leftX + BOX_WIDTH) - HORIZON_LEFT;
  int rightOverlapX = rightX - HORIZON_LEFT;
  int rightOverlapW = (HORIZON_LEFT + HORIZON_WIDTH) - rightX;

  int lx = 0 - offX;
  int rx = rightOverlapX - offX;

  centerBand.fillRect(lx, boxTopLocal, leftOverlapW, BOX_HEIGHT, TFT_BLACK);
  centerBand.drawFastVLine(lx + leftOverlapW - 1, boxTopLocal, BOX_HEIGHT, TFT_WHITE);
  centerBand.drawFastHLine(lx, boxTopLocal, leftOverlapW, TFT_WHITE);
  centerBand.drawFastHLine(lx, boxBotLocal - 1, leftOverlapW, TFT_WHITE);

  centerBand.fillRect(rx, boxTopLocal, rightOverlapW, BOX_HEIGHT, TFT_BLACK);
  centerBand.drawFastVLine(rx, boxTopLocal, BOX_HEIGHT, TFT_WHITE);
  centerBand.drawFastHLine(rx, boxTopLocal, rightOverlapW, TFT_WHITE);
  centerBand.drawFastHLine(rx, boxBotLocal - 1, rightOverlapW, TFT_WHITE);
}
//static void paintReadoutBoxEdges(int bandTop) {   // old version - bands only, no x offset
//  int boxTopLocal = BOX_Y - bandTop;
//  int boxBotLocal = BOX_Y + BOX_HEIGHT - bandTop;
//  if (boxBotLocal <= 0 || boxTopLocal >= BAND_HEIGHT) return;
//  ...same lines as above with lx = 0
//}

// The two fixed triangles at the top of the window (same shapes and
// positions as triangles.cpp). triangles.cpp skips a triangle unless it
// fits completely inside the band, which is fine for 80px bands but
// would leave half a triangle missing from a small dirty rectangle -
// so the dirty path draws them here, unconditionally, and lets the
// sprite clip whatever falls outside.
static void paintTrianglesClipped(int offX, int topAbs) {
  int cx = HORIZON_WIDTH / 2 - offX;
  int triBase = 20, triHeight = 15;

  // triangle 1 (pointing up, black fill), absolute cy = 60
  {
    int cy = 60 - topAbs;
    int p1x = cx - triBase / 2, p1y = cy + triHeight;
    int p2x = cx + triBase / 2, p2y = cy + triHeight;
    int p3x = cx,               p3y = cy;
    centerBand.fillTriangle(p1x, p1y, p2x, p2y, p3x, p3y, TFT_BLACK);
    centerBand.drawTriangle(p1x, p1y, p2x, p2y, p3x, p3y, TFT_WHITE);
  }
  // triangle 2 (pointing down, white fill), absolute cy = 40
  {
    int cy = 40 - topAbs;
    int p1x = cx - triBase / 2, p1y = cy;
    int p2x = cx + triBase / 2, p2y = cy;
    int p3x = cx,               p3y = cy + triHeight;
    centerBand.fillTriangle(p1x, p1y, p2x, p2y, p3x, p3y, TFT_WHITE);
    centerBand.drawTriangle(p1x, p1y, p2x, p2y, p3x, p3y, TFT_WHITE);
  }
}


// ---- Full redraw: 3 banded sprite pushes (the original method) ----
static void drawAttitudeFull(int pitchPixelOffset) {
  int horizonY = MIDDLE + pitchPixelOffset;
  if (horizonY < WINDOW_TOP)    horizonY = WINDOW_TOP;
  if (horizonY > WINDOW_BOTTOM) horizonY = WINDOW_BOTTOM;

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
    paintReadoutBoxEdges(0, bandTop, BAND_HEIGHT);
    //paintReadoutBoxEdges(bandTop);

    centerBand.pushSprite(HORIZON_LEFT, bandTop);
  }
  lastAttitudePixels = (long)HORIZON_WIDTH * CENTER_BANDS * BAND_HEIGHT;
}


// =================================================================
// Dirty-rectangle redraw (ATTITUDE_DIRTY_RENDER = 1)
// =================================================================
// The whole attitude picture (sky, ground, horizon line, ladder) slides
// up or down as one when pitch changes. So only the pixels near each
// ladder line, the two "10" labels and the sky/ground boundary can
// change - at both their old and new positions. Everything else is
// already correct on screen.
//
// For each of those spots we work out a small rectangle covering the
// old AND new position, then draw the complete picture for just that
// rectangle (sky/ground, ladder, roll marks, pitch bug, triangles, box
// edges - exactly like a band, only smaller) and push only that
// rectangle. Because each rectangle is drawn complete, overlays like
// the pitch bug come out right and nothing can be left behind.
//
// All rectangle maths is in "window" coordinates: (0,0) = top-left of
// the attitude window, HORIZON_WIDTH x HORIZON_HEIGHT.

struct DirtyRect { int x, y, w, h; };
static const int MAX_DIRTY = 24;
static DirtyRect dirty[MAX_DIRTY];
static int dirtyCount = 0;

// Add a rectangle given by its corners (inclusive), clipped to the window.
static void addDirty(int x0, int y0, int x1, int y1) {
  if (x0 < 0) x0 = 0;
  if (y0 < 0) y0 = 0;
  if (x1 > HORIZON_WIDTH - 1)  x1 = HORIZON_WIDTH - 1;
  if (y1 > HORIZON_HEIGHT - 1) y1 = HORIZON_HEIGHT - 1;
  if (x1 < x0 || y1 < y0) return;            // entirely off the window
  if (dirtyCount >= MAX_DIRTY) return;
  dirty[dirtyCount++] = { x0, y0, x1 - x0 + 1, y1 - y0 + 1 };
}

// Ladder line length for a given angle - must match attitude_marks.cpp
static float ladderLength(float deg) {
  if (deg == 0.0) return HORIZON_WIDTH;
  if (fabs(deg) == 10) return HORIZON_WIDTH * 0.30;
  if (fabs(deg) == 5 || fabs(deg) == 15) return HORIZON_WIDTH * 0.20;
  return HORIZON_WIDTH * 0.10;
}

// Row of a ladder line, in window coordinates - matches attitude_marks.cpp
static int ladderRow(float deg, int pitchPx) {
  float centreY = pitchPx + HORIZON_HEIGHT / 2.0;
  return (int)floorf(centreY - deg * PX_PER_DEG);
}

// Sky/ground boundary row, in window coordinates (clamped like the full redraw)
static int boundaryRow(int pitchPx) {
  int y = HORIZON_HEIGHT / 2 + pitchPx;
  if (y < 0) y = 0;
  if (y > HORIZON_HEIGHT) y = HORIZON_HEIGHT;
  return y;
}

// Build the list of rectangles that change going from oldPx to newPx
static void collectDirty(int oldPx, int newPx) {
  dirtyCount = 0;

  // Sky/ground boundary - full width
  {
    int a = boundaryRow(oldPx), b = boundaryRow(newPx);
    addDirty(0, min(a, b) - 1, HORIZON_WIDTH - 1, max(a, b) + 1);
  }

  // Each ladder line (and its "10" label)
  for (int idx = -6; idx <= 6; idx++) {
    float deg = idx * 2.5;
    float len = ladderLength(deg);
    float x1f = (HORIZON_WIDTH - len) / 2.0;
    int x1 = (int)floorf(x1f);
    int x2 = (int)floorf(x1f + len);

    int yOld = ladderRow(deg, oldPx);
    int yNew = ladderRow(deg, newPx);
    int top = min(yOld, yNew);
    int bot = max(yOld, yNew);

    // The line is 2px tall (rows y and y+1); 1px margin all round
    addDirty(x1 - 1, top - 1, x2 + 1, bot + 2);

    if (fabs(deg) == 10) {
      // "10" label: right-aligned 4px left of the line, text size 1
      // (12px wide, 8px tall, centred on the line). Generous margins.
      addDirty(x1 - 4 - 14, top - 6, x1 - 2, bot + 6);
    }
  }
}

// Draw the complete picture for one rectangle and push it.
// h must be <= BAND_HEIGHT (the sprite's height).
static void drawAttitudeRect(int rx, int ry, int rw, int rh, int pitchPixelOffset) {
  int topAbs = WINDOW_TOP + ry;               // screen row of this rectangle's top

  int horizonY = MIDDLE + pitchPixelOffset;
  if (horizonY < WINDOW_TOP)    horizonY = WINDOW_TOP;
  if (horizonY > WINDOW_BOTTOM) horizonY = WINDOW_BOTTOM;

  // Sky, then ground below the horizon (only the rw x rh corner of the
  // sprite is used - anything drawn outside it is never pushed)
  centerBand.fillRect(0, 0, rw, rh, colourBlue);
  int groundTop = horizonY - topAbs;
  if (groundTop < rh) {
    if (groundTop < 0) groundTop = 0;
    centerBand.fillRect(0, groundTop, rw, rh - groundTop, colourBrown);
  }

  drawAttitudeMarks(centerBand, -rx, BLACK_HEIGHT + pitchPixelOffset - topAbs,
                    HORIZON_WIDTH, HORIZON_HEIGHT);
  drawRollMarks(centerBand, -rx, BLACK_HEIGHT - topAbs,
                HORIZON_WIDTH, HORIZON_HEIGHT);
  drawPitchBug(centerBand, -rx, BLACK_HEIGHT - topAbs,
               HORIZON_WIDTH, HORIZON_HEIGHT, 0.0);
  paintTrianglesClipped(rx, topAbs);
  paintReadoutBoxEdges(rx, topAbs, rh);

  // Push just the rw x rh corner of the sprite
  centerBand.pushSprite(HORIZON_LEFT + rx, topAbs, 0, 0, rw, rh);
}

// Returns false if the change is too big to be worth doing piecemeal
// (then the caller does a full redraw instead).
static bool drawAttitudeDirty(int oldPx, int newPx) {
  collectDirty(oldPx, newPx);

  long area = 0;
  for (int i = 0; i < dirtyCount; i++) area += (long)dirty[i].w * dirty[i].h;
  if (area > (long)(ATTITUDE_DIRTY_MAX_FRACTION * HORIZON_WIDTH * HORIZON_HEIGHT)) {
    return false;
  }

  for (int i = 0; i < dirtyCount; i++) {
    // Tall rectangles are drawn in pieces no taller than the sprite
    for (int y = dirty[i].y; y < dirty[i].y + dirty[i].h; y += BAND_HEIGHT) {
      int h = min(BAND_HEIGHT, dirty[i].y + dirty[i].h - y);
      drawAttitudeRect(dirty[i].x, y, dirty[i].w, h, newPx);
    }
  }
  lastAttitudePixels = area;
  return true;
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
  int oldPx = lastHorizonPx;
  lastHorizonPx = pitchPixelOffset;

  unsigned long nowMs = millis();
  bool doFull = !attitudeDrawnOnce ||
                !ATTITUDE_DIRTY_RENDER ||
                (nowMs - lastFullAttitudeMs >= ATTITUDE_FULL_REDRAW_MS);

  // Dirty redraw; falls back to a full one if the jump is too big
  if (!doFull && !drawAttitudeDirty(oldPx, pitchPixelOffset)) doFull = true;

  if (doFull) {
    drawAttitudeFull(pitchPixelOffset);
    lastFullAttitudeMs = nowMs;
  }
  attitudeDrawnOnce = true;
  return true;
}

long displayLastAttitudePixels() { return lastAttitudePixels; }