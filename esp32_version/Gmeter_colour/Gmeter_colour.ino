// G-METER TEST - compact version + trail + peaks + pot scale + colour zones
#include <TFT_eSPI.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_MPU6050.h>

TFT_eSPI tft;
TFT_eSprite patch(&tft);
Adafruit_MPU6050 mpu;

struct Vec3 { float x, y, z; };
float dot3(Vec3 a, Vec3 b)  { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross3(Vec3 a, Vec3 b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }

const Vec3 FWD_AXIS = { 1, 0, 0 };   // flip to {-1,0,0} if braking reads as accel
const float SMOOTHING = 0.35;        // higher = snappier, lower = smoother

// ---- Scale pot (same pot as QNH, GPIO34) ----
// Outer ring = SCALES[scaleIdx] g. If turning the pot the wrong way
// shrinks the scale, reverse the order of this list.
const int POT_PIN = 34;
const float SCALES[] = { 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0 };
const int NUM_SCALES = sizeof(SCALES) / sizeof(SCALES[0]);
int scaleIdx = 3;                    // 1.0g until the pot is read
float fullScale = 1.0;

// Colour bands as a fraction of full scale (match the 50% and 75% rings)
const float AMBER_FRAC = 0.5;
const float RED_FRAC   = 0.75;

// Layout: target area at (TGT_X,TGT_Y), SIZE square, centre C, outer ring = fullScale
const int TGT_X = 20, TGT_Y = 20, SIZE = 280, C = SIZE / 2, RMAX = 130, DOT_R = 7, WIN = 64;
const int PANEL_X = 330, VAL_X = 380, PEAK_X = 405;

// Sprite palette indices (all 16 used)
const uint8_t P_BLACK = 0, P_CROSS = 1, P_WHITE = 2,
              P_GREEN = 3, P_YELLOW = 4, P_RED = 5,          // dot
              P_LABEL = 6,
              P_Z_GREEN = 7, P_Z_AMBER = 8, P_Z_RED = 9,     // zone fills
              P_R_GREEN = 10, P_R_AMBER = 11, P_R_RED = 12,  // ring lines
              P_T_GREEN = 13, P_T_YELLOW = 14, P_T_RED = 15; // trail

// Trail: last TRAIL_LEN dot positions + their colour (40 at 50fps = 0.8s)
const int TRAIL_LEN = 40;
int trailX[TRAIL_LEN], trailY[TRAIL_LEN];
uint8_t trailC[TRAIL_LEN];
int trailHead = 0, trailCount = 0;

Vec3 fwd, right;
float gLong = 0, gLat = 0;          // + = accelerating / turning right
float peakAcc = 0, peakBrk = 0, peakLeft = 0, peakRight = 0;
int dotX = C, dotY = C;
uint8_t dotCol = P_GREEN;
uint16_t colGreen, colGrey;
unsigned long lastImu = 0, lastFrame = 0, lastText = 0, lastPot = 0;

Vec3 readAccel() {
  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);
  return { a.acceleration.x, a.acceleration.y, a.acceleration.z };
}

// Boot zeroing: average gravity = "up", flatten FWD_AXIS to horizontal,
// right = forward x up. (If FWD_AXIS is the vertical axis this gives NaN.)
void calibrate() {
  Vec3 s = { 0, 0, 0 };
  for (int i = 0; i < 100; i++) {
    Vec3 a = readAccel();
    s.x += a.x; s.y += a.y; s.z += a.z;
    delay(10);
  }
  float m = sqrt(dot3(s, s));
  Vec3 up = { s.x / m, s.y / m, s.z / m };
  float d = dot3(FWD_AXIS, up);
  fwd = { FWD_AXIS.x - d * up.x, FWD_AXIS.y - d * up.y, FWD_AXIS.z - d * up.z };
  float fl = sqrt(dot3(fwd, fwd));
  fwd = { fwd.x / fl, fwd.y / fl, fwd.z / fl };
  right = cross3(fwd, up);
}

// Redraws one WIN x WIN patch of the target (zones + rings + labels + trail + dot) at (wx,wy)
void renderPatch(int wx, int wy) {
  wx = constrain(wx, 0, SIZE - WIN);
  wy = constrain(wy, 0, SIZE - WIN);
  int cx = C - wx, cy = C - wy;

  patch.fillSprite(P_BLACK);

  // Zone fills, outermost first
  patch.fillCircle(cx, cy, RMAX,                     P_Z_RED);
  patch.fillCircle(cx, cy, (int)(RMAX * RED_FRAC),   P_Z_AMBER);
  patch.fillCircle(cx, cy, (int)(RMAX * AMBER_FRAC), P_Z_GREEN);

  // Crosshair
  patch.drawFastHLine(cx - RMAX, cy, 2 * RMAX + 1, P_CROSS);
  patch.drawFastVLine(cx, cy - RMAX, 2 * RMAX + 1, P_CROSS);

  // Rings at 25 / 50 / 75 / 100% - coloured by the zone they start
  patch.drawCircle(cx, cy, RMAX / 4,     P_R_GREEN);
  patch.drawCircle(cx, cy, RMAX / 2,     P_R_AMBER);
  patch.drawCircle(cx, cy, RMAX * 3 / 4, P_R_RED);
  patch.drawCircle(cx, cy, RMAX,         P_R_RED);

  // Ring labels: half and full scale
  char lbl[8];
  patch.setTextSize(1);
  patch.setTextColor(P_LABEL);
  snprintf(lbl, sizeof(lbl), "%.2f", fullScale / 2);
  patch.drawString(lbl, cx + 3, cy - RMAX / 2 + 3);
  snprintf(lbl, sizeof(lbl), "%.2f", fullScale);
  patch.drawString(lbl, cx + 3, cy - RMAX + 3);

  // Trail, each point in the colour it was laid down with
  for (int i = 0; i < trailCount; i++) patch.fillCircle(trailX[i] - wx, trailY[i] - wy, 2, trailC[i]);

  patch.fillCircle(dotX - wx, dotY - wy, DOT_R, dotCol);
  patch.drawCircle(dotX - wx, dotY - wy, DOT_R, P_WHITE);
  patch.pushSprite(TGT_X + wx, TGT_Y + wy);
}

// Draws the whole target by tiling patches (boot and scale changes)
void drawFullTarget() {
  for (int y = 0; y < SIZE; y += WIN)
    for (int x = 0; x < SIZE; x += WIN) renderPatch(x, y);
}

void updateDot() {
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

// ---- Scale pot ----
// Pot position as a fractional index into SCALES (8-sample average)
float readPotIndex() {
  long raw = 0;
  for (int i = 0; i < 8; i++) raw += analogRead(POT_PIN);
  raw /= 8;
  return raw / 4095.0 * (NUM_SCALES - 1);
}

void drawScaleText() {
  char buf[12];
  snprintf(buf, sizeof(buf), "%.2fg", fullScale);
  tft.setTextSize(2);
  tft.setTextColor(colGreen, TFT_BLACK);
  tft.setTextPadding(70);
  tft.drawString(buf, PEAK_X, 285);
  tft.setTextPadding(0);
}

// Only changes step once the knob is >0.6 of a step away - no flicker
void readScalePot() {
  float pos = readPotIndex();
  if (fabs(pos - scaleIdx) > 0.6) {
    scaleIdx = constrain((int)roundf(pos), 0, NUM_SCALES - 1);
    fullScale = SCALES[scaleIdx];
    trailCount = 0;            // old trail positions were for the old scale
    trailHead = 0;
    drawFullTarget();
    drawScaleText();
  }
}

void drawText() {
  char buf[16];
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

void setup() {
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);

  colGreen = tft.color565(0, 220, 0);
  colGrey  = tft.color565(140, 140, 140);

  uint16_t pal[16] = {
    TFT_BLACK,                  // P_BLACK
    tft.color565(70, 70, 70),   // P_CROSS
    TFT_WHITE,                  // P_WHITE
    colGreen,                   // P_GREEN    dot
    tft.color565(255, 210, 0),  // P_YELLOW   dot
    tft.color565(230, 30, 30),  // P_RED      dot
    tft.color565(170, 170, 170),// P_LABEL
    tft.color565(0, 35, 0),     // P_Z_GREEN  zone fill
    tft.color565(45, 35, 0),    // P_Z_AMBER  zone fill
    tft.color565(50, 0, 0),     // P_Z_RED    zone fill
    tft.color565(0, 120, 0),    // P_R_GREEN  ring line
    tft.color565(160, 120, 0),  // P_R_AMBER  ring line
    tft.color565(170, 20, 20),  // P_R_RED    ring line
    tft.color565(0, 150, 0),    // P_T_GREEN  trail
    tft.color565(190, 160, 0),  // P_T_YELLOW trail
    tft.color565(190, 40, 40)   // P_T_RED    trail
  };
  patch.setColorDepth(4);
  patch.createSprite(WIN, WIN);
  patch.createPalette(pal, 16);

  // Pot - read once so the first draw uses the right scale
  analogReadResolution(12);
  analogSetPinAttenuation(POT_PIN, ADC_11db);
  scaleIdx = constrain((int)roundf(readPotIndex()), 0, NUM_SCALES - 1);
  fullScale = SCALES[scaleIdx];

  Wire.begin();
  mpu.begin();
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  tft.setTextSize(2);
  tft.drawString("KEEP STILL", 100, 150);
  delay(200);
  calibrate();
  tft.fillRect(TGT_X, TGT_Y, SIZE, SIZE, TFT_BLACK);
  drawFullTarget();

  // Static panel labels
  tft.drawFastVLine(PANEL_X - 12, 10, 300, colGrey);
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
}

void loop() {
  unsigned long now = millis();

  if (now - lastImu >= 20) {            // 50Hz read + smoothing + peaks
    lastImu = now;
    Vec3 a = readAccel();
    gLong += SMOOTHING * (dot3(a, fwd)   / 9.80665 - gLong);
    gLat  += SMOOTHING * (dot3(a, right) / 9.80665 - gLat);

    if ( gLong > peakAcc)   peakAcc   =  gLong;
    if (-gLong > peakBrk)   peakBrk   = -gLong;
    if ( gLat  > peakRight) peakRight =  gLat;
    if (-gLat  > peakLeft)  peakLeft  = -gLat;
  }
  if (now - lastPot   >= 100) { lastPot   = now; readScalePot(); }
  if (now - lastFrame >= 20)  { lastFrame = now; updateDot(); }
  if (now - lastText  >= 100) { lastText  = now; drawText(); }
}