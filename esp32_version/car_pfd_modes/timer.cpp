// timer.cpp - 0-XX km/h timer mode.
// Same as the Speed_timer sketch, but the IMU, GPS and knob now live in
// sensors.cpp / knob.cpp, shared with the other modes.
// Auto-arms after being stopped for 2s with a GPS fix; launch (IMU)
// starts the timer, GPS stops it at the target speed.

#include "timer.h"
#include "sensors.h"
#include "display.h"

// ---- Targets (knob selects) ----
struct Target { const char *label; float kmh; };
static const Target TARGETS[] = {
  { "0-50",   50.0 },
  { "0-60",   60.0 },
  { "0-80",   80.0 },
  { "0-100", 100.0 }
};
static const int NUM_TARGETS = sizeof(TARGETS) / sizeof(TARGETS[0]);
static int targetIdx = NUM_TARGETS - 1;   // 0-100 until the knob says otherwise
static float bestTime[NUM_TARGETS];        // seconds, -1 = none yet

// ---- Timer ----
static const float LAUNCH_G       = 0.10;  // forward G that counts as "launched"
static const int   LAUNCH_SAMPLES = 2;     // consecutive IMU samples above it (40ms)
static const float STILL_KMH      = 3.0;   // must be below this to arm / launch
static const unsigned long ARM_STILL_MS   = 2000;
static const unsigned long RUN_TIMEOUT_MS = 60000;

enum TimerState { T_IDLE, T_ARMED, T_RUNNING, T_DONE };
static TimerState tState = T_IDLE;
static int launchCount = 0;
static unsigned long firstLaunchMs = 0, tStartMs = 0, stillSinceMs = 0;
static float tResult = -1;
static bool isNewBest = false;

// ---- Run history (side table) ----
struct RunRec { float t; int target; };
static const int NUM_RUNS = 4;
static RunRec runs[NUM_RUNS];              // [0] = newest
static int nRuns = 0;

// ---- Speed ----
static float lastSpd = 0;                  // last GPS speed, km/h
static unsigned long lastSpdMs = 0;
static float vFused = 0;                   // GPS + IMU-filled speed, for the graph

// ---- Graph (left) + run table (right) ----
static const int GR_X = 40, GR_Y = 110, GR_W = 300, GR_H = 195;
static const int TB_X = 380;
static const float G_AXIS_MAX = 1.0;       // right-hand axis top
static const int MAX_SAMPLES = 600;        // 60s at 10Hz
static float sampT[MAX_SAMPLES], sampV[MAX_SAMPLES], sampG[MAX_SAMPLES];
static int nSamples = 0;
static float graphSpan = 12;               // seconds across the graph (doubles if exceeded)
static float speedMax = 120;               // km/h at top of graph
static int speedStep = 20;

static uint16_t colGreen, colGrey, colGrid, colOrange;
static unsigned long lastInfo = 0, lastSampleMs = 0;

static float targetKmh() { return TARGETS[targetIdx].kmh; }


// =================================================================
// Graph
// =================================================================
static int mapX(float t) { return GR_X + (int)(t / graphSpan * GR_W); }
static int mapY(float v) { v = constrain(v, 0.0f, speedMax);   return GR_Y + GR_H - (int)(v / speedMax * GR_H); }
static int mapG(float g) { g = constrain(g, 0.0f, G_AXIS_MAX); return GR_Y + GR_H - (int)(g / G_AXIS_MAX * GR_H); }

// Axis ranges from the current target
static void setGraphScale() {
  float kmh = targetKmh();
  speedStep = (kmh <= 60) ? 10 : 20;
  speedMax  = ceil(kmh * 1.15 / speedStep) * speedStep;
  graphSpan = (kmh <= 60) ? 8 : (kmh <= 80) ? 10 : 12;
}

static void drawGraphFrame() {
  tft.fillRect(0, GR_Y - 12, TB_X - 6, 320 - (GR_Y - 12), TFT_BLACK);   // graph side only
  tft.setTextSize(1);

  // Speed grid + labels (left)
  tft.setTextColor(colGrey, TFT_BLACK);
  tft.setTextDatum(MR_DATUM);
  for (int v = 0; v <= speedMax; v += speedStep) {
    int y = mapY(v);
    tft.drawFastHLine(GR_X, y, GR_W, colGrid);
    tft.drawNumber(v, GR_X - 4, y);
  }

  // Time grid + labels (bottom) - whole-second steps, ~12 lines max
  float tStep = 1;
  while (graphSpan / tStep > 12) tStep *= 2;
  tft.setTextDatum(TC_DATUM);
  for (float t = 0; t <= graphSpan + 0.01; t += tStep) {
    int x = mapX(t);
    tft.drawFastVLine(x, GR_Y, GR_H, colGrid);
    tft.drawNumber((int)t, x, GR_Y + GR_H + 3);
  }

  // G labels (right of graph)
  tft.setTextColor(colOrange, TFT_BLACK);
  tft.setTextDatum(ML_DATUM);
  tft.drawString("0.5g", GR_X + GR_W + 4, mapG(0.5));
  tft.drawString("1.0g", GR_X + GR_W + 4, mapG(1.0));

  // Target speed - dashed yellow line
  int ty = mapY(targetKmh());
  for (int x = GR_X; x < GR_X + GR_W; x += 8) tft.drawFastHLine(x, ty, 4, TFT_YELLOW);

  // Axes + titles
  tft.drawFastVLine(GR_X, GR_Y, GR_H, colGrey);
  tft.drawFastHLine(GR_X, GR_Y + GR_H, GR_W, colGrey);
  tft.setTextDatum(TL_DATUM);
  tft.setTextColor(colGreen, TFT_BLACK);
  tft.drawString("km/h", GR_X, GR_Y - 10);
  tft.setTextColor(colOrange, TFT_BLACK);
  tft.drawString("fwd G", GR_X + GR_W - 30, GR_Y - 10);
}

// Line from sample i-1 to sample i (G first, speed on top, 2px thick)
static void plotSegment(int i) {
  if (i < 1) return;
  tft.drawLine(mapX(sampT[i - 1]), mapG(sampG[i - 1]), mapX(sampT[i]), mapG(sampG[i]), colOrange);
  int x0 = mapX(sampT[i - 1]), y0 = mapY(sampV[i - 1]);
  int x1 = mapX(sampT[i]),     y1 = mapY(sampV[i]);
  tft.drawLine(x0, y0,     x1, y1,     colGreen);
  tft.drawLine(x0, y0 - 1, x1, y1 - 1, colGreen);
}

static void addSample(float t, float v, float g) {
  if (nSamples >= MAX_SAMPLES) return;
  sampT[nSamples] = t;
  sampV[nSamples] = v;
  sampG[nSamples] = g;
  nSamples++;

  if (t > graphSpan) {                 // ran off the right edge - double the time axis and redraw
    while (t > graphSpan) graphSpan *= 2;
    drawGraphFrame();
    for (int i = 1; i < nSamples; i++) plotSegment(i);
  } else {
    plotSegment(nSamples - 1);
  }
}

static void drawResultMarker() {
  int x = mapX(tResult);
  for (int y = GR_Y; y < GR_Y + GR_H; y += 6) tft.drawFastVLine(x, y, 3, TFT_WHITE);
  char buf[12];
  snprintf(buf, sizeof(buf), "%.2fs", tResult);
  tft.setTextSize(1);
  tft.setTextDatum(BL_DATUM);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString(buf, x + 3, mapY(targetKmh()) - 3);
  tft.setTextDatum(TL_DATUM);
}


// =================================================================
// Run table (right side)
// =================================================================
static void drawRunTable() {
  tft.fillRect(TB_X - 5, GR_Y - 12, 480 - (TB_X - 5), 320 - (GR_Y - 12), TFT_BLACK);
  tft.drawFastVLine(TB_X - 6, GR_Y - 12, 320 - (GR_Y - 12), colGrid);

  tft.setTextDatum(TL_DATUM);
  tft.setTextSize(1);
  tft.setTextColor(colGrey, TFT_BLACK);
  tft.drawString("LAST RUNS", TB_X, GR_Y - 10);

  if (nRuns == 0) {
    tft.setTextSize(3);
    tft.drawString("--.--", TB_X, GR_Y + 4);
    return;
  }

  char buf[12];
  for (int i = 0; i < nRuns; i++) {
    int y = GR_Y + 4 + i * 46;

    // Green = best for its target, white = newest, grey = older
    uint16_t col = colGrey;
    if (runs[i].t == bestTime[runs[i].target]) col = colGreen;
    else if (i == 0)                            col = TFT_WHITE;

    snprintf(buf, sizeof(buf), "%.2f", runs[i].t);
    tft.setTextSize(3);
    tft.setTextColor(col, TFT_BLACK);
    tft.drawString(buf, TB_X, y);

    tft.setTextSize(1);
    tft.setTextColor(colGrey, TFT_BLACK);
    tft.drawString(TARGETS[runs[i].target].label, TB_X, y + 27);
  }
}

static void addRun(float t) {
  for (int i = min(nRuns, NUM_RUNS - 1); i > 0; i--) runs[i] = runs[i - 1];
  runs[0] = { t, targetIdx };
  if (nRuns < NUM_RUNS) nRuns++;
  drawRunTable();
}


// =================================================================
// Info area (top of screen)
// =================================================================

// Target label + best time - only redrawn when they change
static void drawTargetInfo() {
  char buf[20];
  tft.setTextDatum(TL_DATUM);

  tft.setTextSize(3);
  tft.setTextColor(colGreen, TFT_BLACK);
  tft.setTextPadding(225);
  tft.drawString(TARGETS[targetIdx].label, 250, 8);

  if (bestTime[targetIdx] > 0) snprintf(buf, sizeof(buf), "BEST %.2fs", bestTime[targetIdx]);
  else                         snprintf(buf, sizeof(buf), "BEST --.--");
  tft.setTextSize(2);
  tft.setTextColor(colGrey, TFT_BLACK);
  tft.drawString(buf, 250, 72);
  tft.setTextPadding(0);
}

// Big time, status line and live speed - 10Hz
static void drawInfo(unsigned long now) {
  char buf[24];
  tft.setTextDatum(TL_DATUM);

  // Big time
  uint16_t col = colGrey;
  if (tState == T_RUNNING) {
    snprintf(buf, sizeof(buf), "%.2f", (now - tStartMs) / 1000.0);
    col = TFT_WHITE;
  } else if (tState == T_DONE && tResult > 0) {
    snprintf(buf, sizeof(buf), "%.2f", tResult);
    col = colGreen;
  } else if (tState == T_DONE) {
    snprintf(buf, sizeof(buf), "--.--");
  } else {
    snprintf(buf, sizeof(buf), "0.00");
  }
  tft.setTextSize(6);
  tft.setTextColor(col, TFT_BLACK);
  tft.setTextPadding(220);
  tft.drawString(buf, 8, 8);

  // Status line
  const char *status = "STOP TO ARM";
  uint16_t sCol = colGrey;
  char noFix[24];
  if (!sensorGpsHasFix() && tState != T_RUNNING) {
    snprintf(noFix, sizeof(noFix), "NO GPS FIX (%d)", sensorSatellites());
    status = noFix;
    sCol = TFT_RED;
  }
  else if (tState == T_ARMED)   { status = "READY - GO!"; sCol = TFT_YELLOW; }
  else if (tState == T_RUNNING) { status = "TIMING...";   sCol = colGreen; }
  else if (tState == T_DONE) {
    if (tResult < 0)    { status = "TIMED OUT"; sCol = TFT_RED; }
    else if (isNewBest) { status = "NEW BEST!"; sCol = colGreen; }
    else                { status = "DONE";      sCol = TFT_WHITE; }
  }
  tft.setTextSize(2);
  tft.setTextColor(sCol, TFT_BLACK);
  tft.setTextPadding(235);
  tft.drawString(status, 8, 66);

  // Live speed
  if (sensorGpsHasFix()) snprintf(buf, sizeof(buf), "%3d km/h", (int)roundf(tState == T_RUNNING ? vFused : lastSpd));
  else                   snprintf(buf, sizeof(buf), "--- km/h");
  tft.setTextSize(3);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextPadding(225);
  tft.drawString(buf, 250, 40);
  tft.setTextPadding(0);
}


// =================================================================
// Timer logic
// =================================================================
static void armTimer() {
  tState = T_ARMED;
  launchCount = 0;
  tResult = -1;
  isNewBest = false;
}

static void startRun(unsigned long now) {
  tState = T_RUNNING;
  tStartMs = firstLaunchMs;
  vFused = lastSpd;
  nSamples = 0;
  setGraphScale();
  drawGraphFrame();
  addSample(0, vFused, sensorGLong());
  lastSampleMs = now;
}

static void finishRun(float t) {
  tResult = t;
  tState = T_DONE;
  isNewBest = (bestTime[targetIdx] < 0 || t < bestTime[targetIdx]);
  if (isNewBest) bestTime[targetIdx] = t;
  addSample(t, targetKmh(), sensorGLong());   // end the line exactly on the target
  drawResultMarker();
  drawTargetInfo();
  addRun(t);
}


// =================================================================
// Public functions
// =================================================================

void timerBegin() {
  colGreen  = tft.color565(0, 220, 0);
  colGrey   = tft.color565(140, 140, 140);
  colGrid   = tft.color565(40, 40, 40);
  colOrange = tft.color565(255, 140, 0);
  for (int i = 0; i < NUM_TARGETS; i++) bestTime[i] = -1;
}

void timerEnter() {
  tft.fillScreen(TFT_BLACK);
  tft.drawFastHLine(0, 96, 480, colGrid);

  lastSpd   = sensorSpeedKmh();
  lastSpdMs = sensorSpeedTimeMs();
  vFused    = lastSpd;
  stillSinceMs = 0;

  drawTargetInfo();
  setGraphScale();
  drawGraphFrame();

  // Bring the last finished run's graph back
  if (tState == T_DONE && nSamples > 1) {
    for (int i = 1; i < nSamples; i++) {
      if (sampT[i] > graphSpan) { while (sampT[i] > graphSpan) graphSpan *= 2; drawGraphFrame(); i = 0; continue; }
      plotSegment(i);
    }
    if (tResult > 0) drawResultMarker();
  }
  drawRunTable();
  drawInfo(millis());
}

void timerExit() {
  // Leaving the mode cancels an armed or running run (finished results stay)
  if (tState == T_RUNNING) nSamples = 0;
  if (tState == T_ARMED || tState == T_RUNNING) tState = T_IDLE;
}

void timerOnImu(unsigned long nowMs) {
  float rawLong = sensorRawGLong();

  // Fill in speed between GPS readings (graph only)
  if (tState == T_RUNNING) vFused += rawLong * 9.80665 * sensorImuDt() * 3.6;

  // Launch detection
  if (tState == T_ARMED && rawLong > LAUNCH_G) {
    if (launchCount == 0) firstLaunchMs = nowMs;
    if (++launchCount >= LAUNCH_SAMPLES) startRun(nowMs);
  } else {
    launchCount = 0;
  }
}

void timerOnSpeed(float spd, unsigned long t) {
  float target = targetKmh();

  if (tState == T_RUNNING && lastSpd < target && spd >= target) {
    // Interpolate the moment it crossed the target between the last two readings
    float frac = (target - lastSpd) / (spd - lastSpd);
    float tCross = lastSpdMs + frac * (float)(t - lastSpdMs);
    if (tCross < tStartMs) tCross = t;
    finishRun((tCross - tStartMs) / 1000.0);
  }

  // Graph speed: pull the IMU-filled value halfway to each GPS reading
  if (tState == T_RUNNING) vFused += 0.5 * (spd - vFused);
  else                     vFused = spd;

  lastSpd = spd;
  lastSpdMs = t;
}

void timerUpdate(unsigned long now) {
  // ---- Graph samples (10Hz while running) ----
  if (tState == T_RUNNING && now - lastSampleMs >= 100) {
    lastSampleMs = now;
    addSample((now - tStartMs) / 1000.0, vFused, sensorGLong());
  }

  // ---- Auto-arm: stopped with a fix for ARM_STILL_MS ----
  if (sensorGpsHasFix() && lastSpd < STILL_KMH) {
    if (stillSinceMs == 0) stillSinceMs = now;
    if ((tState == T_IDLE || tState == T_DONE) && now - stillSinceMs >= ARM_STILL_MS) armTimer();
  } else {
    stillSinceMs = 0;
    if (tState == T_ARMED) tState = T_IDLE;       // crept off without a launch
  }

  // ---- Timeout ----
  if (tState == T_RUNNING && now - tStartMs > RUN_TIMEOUT_MS) {
    tState = T_DONE;
    tResult = -1;
    isNewBest = false;
  }

  if (now - lastInfo >= 100) { lastInfo = now; drawInfo(now); }
}

// Knob 0..1 -> one of TARGETS. Locked during a run; needs >0.6 of a step.
// If 0-100 ends up at the wrong end of the knob, reverse TARGETS[].
void timerSetKnob(float u, bool active) {
  if (tState == T_RUNNING) return;
  float pos = u * (NUM_TARGETS - 1);
  if (fabs(pos - targetIdx) <= 0.6) return;

  targetIdx = constrain((int)roundf(pos), 0, NUM_TARGETS - 1);
  if (tState == T_DONE) tState = T_IDLE;
  nSamples = 0;

  if (active) {
    setGraphScale();
    drawGraphFrame();
    drawTargetInfo();
  }
}
