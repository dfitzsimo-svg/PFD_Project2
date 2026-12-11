// gmeter.cpp - G-meter mode: colour zones, trail, peaks, knob scale.
// Same as the Gmeter_colour sketch, but the IMU, zeroing and knob now
// live in sensors.cpp / knob.cpp, shared with the other modes.

#include "gmeter.h"
#include "sensors.h"
#include "display.h"

//static TFT_eSprite *patch = nullptr;   // 4-bit 64x64, created once in gmeterBegin()
static TFT_eSprite patchSprite = TFT_eSprite(&tft);   // fixed object, like the standalone G-meter
static TFT_eSprite *patch = &patchSprite;

// ---- Scale (knob) ----
static const float SCALES[] = { 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0 };
static const int NUM_SCALES = sizeof(SCALES) / sizeof(SCALES[0]);
static int   scaleIdx  = 3;            // 1.0g until the knob says otherwise
static float fullScale = 1.0;

// Colour bands as a fraction of full scale (match the 50% and 75% rings)
static const float AMBER_FRAC = 0.5;
static const float RED_FRAC   = 0.75;

// Layout: target area at (TGT_X,TGT_Y), SIZE square, centre C, outer ring = fullScale
static const int TGT_X = 20, TGT_Y = 20, SIZE = 280, C = SIZE / 2, RMAX = 130, DOT_R = 7, WIN = 64;
static const int PANEL_X = 330, VAL_X = 380, PEAK_X = 405;

// Sprite palette indices (all 16 used)
static const uint8_t P_BLACK = 0, P_CROSS = 1, P_WHITE = 2,
                     P_GREEN = 3, P_YELLOW = 4, P_RED = 5,          // dot
                     P_LABEL = 6,
                     P_Z_GREEN = 7, P_Z_AMBER = 8, P_Z_RED = 9,     // zone fills
                     P_R_GREEN = 10, P_R_AMBER = 11, P_R_RED = 12,  // ring lines
                     P_T_GREEN = 13, P_T_YELLOW = 14, P_T_RED = 15; // trail

// Trail: last TRAIL_LEN dot positions + their colour (40 at 50fps = 0.8s)
static const int TRAIL_LEN = 40;
static int trailX[TRAIL_LEN], trailY[TRAIL_LEN];
static uint8_t trailC[TRAIL_LEN];
static int trailHead = 0, trailCount = 0;

// Peaks - recorded in every mode, reset at power-up
static float peakAcc = 0, peakBrk = 0, peakLeft = 0, peakRight = 0;

static int dotX = C, dotY = C;
static uint8_t dotCol = P_GREEN;
static uint16_t colGreen, colGrey;
static unsigned long lastFrame = 0, lastText = 0;


// Redraws one WIN x WIN patch of the target (zones + rings + labels + trail + dot) at (wx,wy)
static void renderPatch(int wx, int wy) {
  wx = constrain(wx, 0, SIZE - WIN);
  wy = constrain(wy, 0, SIZE - WIN);
  int cx = C - wx, cy = C - wy;

  patch->fillSprite(P_BLACK);

  // Zone fills, outermost first
  patch->fillCircle(cx, cy, RMAX,                     P_Z_RED);
  patch->fillCircle(cx, cy, (int)(RMAX * RED_FRAC),   P_Z_AMBER);
  patch->fillCircle(cx, cy, (int)(RMAX * AMBER_FRAC), P_Z_GREEN);

  // Crosshair
  patch->drawFastHLine(cx - RMAX, cy, 2 * RMAX + 1, P_CROSS);
  patch->drawFastVLine(cx, cy - RMAX, 2 * RMAX + 1, P_CROSS);

  // Rings at 25 / 50 / 75 / 100% - coloured by the zone they start
  patch->drawCircle(cx, cy, RMAX / 4,     P_R_GREEN);
  patch->drawCircle(cx, cy, RMAX / 2,     P_R_AMBER);
  patch->drawCircle(cx, cy, RMAX * 3 / 4, P_R_RED);
  patch->drawCircle(cx, cy, RMAX,         P_R_RED);

  // Ring labels: half and full scale
  char lbl[8];
  patch->setTextSize(1);
  patch->setTextDatum(TL_DATUM);
  patch->setTextColor(P_LABEL);
  snprintf(lbl, sizeof(lbl), "%.2f", fullScale / 2);
  patch->drawString(lbl, cx + 3, cy - RMAX / 2 + 3);
  snprintf(lbl, sizeof(lbl), "%.2f", fullScale);
  patch->drawString(lbl, cx + 3, cy - RMAX + 3);

  // Trail, each point in the colour it was laid down with
  for (int i = 0; i < trailCount; i++) patch->fillCircle(trailX[i] - wx, trailY[i] - wy, 2, trailC[i]);

  patch->fillCircle(dotX - wx, dotY - wy, DOT_R, dotCol);
  patch->drawCircle(dotX - wx, dotY - wy, DOT_R, P_WHITE);
  patch->pushSprite(TGT_X + wx, TGT_Y + wy);
}

// Draws the whole target by tiling patches (on entry and scale changes)
static void drawFullTarget() {
  for (int y = 0; y < SIZE; y += WIN)
    for (int x = 0; x < SIZE; x += WIN) renderPatch(x, y);
}

static void updateDot() {
  float gLong = sensorGLong(), gLat = sensorGLat();

  // Dot shows felt force: braking -> up, right turn -> left
  float px = -gLat / fullScale * RMAX, py = gLong / fullScale * RMAX;
  float r = sqrt(px * px + py * py), maxR = C - DOT_R - 2;
  if (r > maxR) { px *= maxR / r; py *= maxR / r; }

  int newX = C + (int)px, newY = C + (int)py;
  float frac = sqrt(gLong * gLong + gLat * gLat) / fullScale;   // colour relative to scale
  uint8_t newCol = frac > RED_FRAC ? P_RED : frac > AMBER_FRAC ? P_YELLOW : P_GREEN;

  // Add the current dot position (and its colour) to the trail;
  // remember the point that falls off
  bool dropped = false;
  int dropX = 0, dropY = 0;
  if (trailCount == TRAIL_LEN) {
    dropX = trailX[trailHead]; dropY = trailY[trailHead];
    dropped = true;
  } else {
    trailCount++;
  }
  trailX[trailHead] = dotX;
  trailY[trailHead] = dotY;
  trailC[trailHead] = (dotCol == P_RED) ? P_T_RED : (dotCol == P_YELLOW) ? P_T_YELLOW : P_T_GREEN;
  trailHead = (trailHead + 1) % TRAIL_LEN;

  int oldX = dotX, oldY = dotY;
  bool moved = (newX != dotX || newY != dotY || newCol != dotCol);
  dotX = newX; dotY = newY; dotCol = newCol;

  if (moved) {
    if (abs(newX - oldX) + 2 * DOT_R + 2 <= WIN && abs(newY - oldY) + 2 * DOT_R + 2 <= WIN) {
      renderPatch((oldX + newX) / 2 - WIN / 2, (oldY + newY) / 2 - WIN / 2);   // one patch covers both
    } else {
      renderPatch(oldX - WIN / 2, oldY - WIN / 2);   // old spot (now a trail point)
      renderPatch(newX - WIN / 2, newY - WIN / 2);   // new spot
    }
  }

  // Erase the trail point that fell off - unless it's where the dot or newest trail point still is
  if (dropped && !(dropX == oldX && dropY == oldY) && !(dropX == dotX && dropY == dotY)) {
    renderPatch(dropX - WIN / 2, dropY - WIN / 2);
  }
}

static void drawScaleText() {
  char buf[12];
  snprintf(buf, sizeof(buf), "%.2fg", fullScale);
  tft.setTextDatum(TL_DATUM);
  tft.setTextSize(2);
  tft.setTextColor(colGreen, TFT_BLACK);
  tft.setTextPadding(70);
  tft.drawString(buf, PEAK_X, 285);
  tft.setTextPadding(0);
}

static void drawText() {
  char buf[16];
  float gLong = sensorGLong(), gLat = sensorGLat();

  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);

  tft.setTextSize(4); tft.setTextPadding(140);
  snprintf(buf, sizeof(buf), "%.2f", sqrt(gLong * gLong + gLat * gLat));
  tft.drawString(buf, PANEL_X, 45);

  tft.setTextSize(2); tft.setTextPadding(100);
  snprintf(buf, sizeof(buf), "%.2f %c", fabs(gLat), gLat > 0.02 ? 'R' : gLat < -0.02 ? 'L' : ' ');
  tft.drawString(buf, VAL_X, 100);
  snprintf(buf, sizeof(buf), "%.2f %s", fabs(gLong), gLong > 0.02 ? "ACC" : gLong < -0.02 ? "BRK" : "   ");
  tft.drawString(buf, VAL_X, 125);

  tft.setTextColor(colGreen, TFT_BLACK); tft.setTextPadding(70);
  snprintf(buf, sizeof(buf), "%.2f", peakAcc);   tft.drawString(buf, PEAK_X, 185);
  snprintf(buf, sizeof(buf), "%.2f", peakBrk);   tft.drawString(buf, PEAK_X, 207);
  snprintf(buf, sizeof(buf), "%.2f", peakLeft);  tft.drawString(buf, PEAK_X, 229);
  snprintf(buf, sizeof(buf), "%.2f", peakRight); tft.drawString(buf, PEAK_X, 251);
  tft.setTextPadding(0);
}


// =================================================================
// Public functions
// =================================================================

void gmeterBegin() {
  colGreen = tft.color565(0, 220, 0);
  colGrey  = tft.color565(140, 140, 140);

  uint16_t pal[16] = {
    TFT_BLACK,                   // P_BLACK
    tft.color565(70, 70, 70),    // P_CROSS
    TFT_WHITE,                   // P_WHITE
    colGreen,                    // P_GREEN    dot
    tft.color565(255, 210, 0),   // P_YELLOW   dot
    tft.color565(230, 30, 30),   // P_RED      dot
    tft.color565(170, 170, 170), // P_LABEL
    tft.color565(0, 35, 0),      // P_Z_GREEN  zone fill
    tft.color565(45, 35, 0),     // P_Z_AMBER  zone fill
    tft.color565(50, 0, 0),      // P_Z_RED    zone fill
    tft.color565(0, 120, 0),     // P_R_GREEN  ring line
    tft.color565(160, 120, 0),   // P_R_AMBER  ring line
    tft.color565(170, 20, 20),   // P_R_RED    ring line
    tft.color565(0, 150, 0),     // P_T_GREEN  trail
    tft.color565(190, 160, 0),   // P_T_YELLOW trail
    tft.color565(190, 40, 40)    // P_T_RED    trail
  };
  //patch = new TFT_eSprite(&tft);
  patch->setColorDepth(4);
  bool ok = patch->createSprite(WIN, WIN);
  patch->createPalette(pal, 16);
  Serial.println(ok ? "G-meter patch sprite created OK" : "G-meter patch sprite FAILED");
}

void gmeterEnter() {
  tft.fillScreen(TFT_BLACK);

  // Fresh trail, dot back in the middle
  trailCount = 0;
  trailHead = 0;
  dotX = C; dotY = C; dotCol = P_GREEN;
  drawFullTarget();

  // Static panel labels
  tft.drawFastVLine(PANEL_X - 12, 10, 300, colGrey);
  tft.setTextDatum(TL_DATUM);
  tft.setTextSize(2);
  tft.setTextColor(colGreen, TFT_BLACK);
  tft.drawString("G-METER", PANEL_X, 15);
  tft.setTextColor(colGrey, TFT_BLACK);
  tft.drawString("LAT",   PANEL_X, 100);
  tft.drawString("LON",   PANEL_X, 125);
  tft.drawString("PEAKS", PANEL_X, 160);
  tft.drawString("ACC",   PANEL_X, 185);
  tft.drawString("BRK",   PANEL_X, 207);
  tft.drawString("LEFT",  PANEL_X, 229);
  tft.drawString("RIGHT", PANEL_X, 251);
  tft.drawString("SCALE", PANEL_X, 285);
  drawScaleText();
  drawText();

  lastFrame = lastText = millis();
}

void gmeterOnImu() {
  float gLong = sensorGLong(), gLat = sensorGLat();
  if ( gLong > peakAcc)   peakAcc   =  gLong;
  if (-gLong > peakBrk)   peakBrk   = -gLong;
  if ( gLat  > peakRight) peakRight =  gLat;
  if (-gLat  > peakLeft)  peakLeft  = -gLat;
}

void gmeterUpdate(unsigned long nowMs) {
  if (nowMs - lastFrame >= 20)  { lastFrame = nowMs; updateDot(); }
  if (nowMs - lastText  >= 100) { lastText  = nowMs; drawText(); }
}

// Knob 0..1 -> one of SCALES. Needs >0.6 of a step to change - no flicker.
// If turning the knob the wrong way shrinks the scale, reverse SCALES[].
void gmeterSetKnob(float u, bool active) {
  float pos = u * (NUM_SCALES - 1);
  if (fabs(pos - scaleIdx) <= 0.6) return;

  scaleIdx  = constrain((int)roundf(pos), 0, NUM_SCALES - 1);
  fullScale = SCALES[scaleIdx];

  if (active) {
    trailCount = 0;            // old trail positions were for the old scale
    trailHead = 0;
    drawFullTarget();
    drawScaleText();
  }
}
