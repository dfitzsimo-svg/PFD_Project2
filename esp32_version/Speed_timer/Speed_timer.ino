// 0-XX km/h TIMER
// ESP32 + ILI9488 (TFT_eSPI) + MPU-6050 (I2C) + NEO-6M (UART2)
// Pot (GPIO34) picks the target speed.
// Auto-arms after being stopped for 2s with a GPS fix; launch starts the timer,
// GPS stops it at the target speed.

#include <TFT_eSPI.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_MPU6050.h>
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>

TFT_eSPI tft;
Adafruit_MPU6050 mpu;
TinyGPSPlus gps;
HardwareSerial gpsSerial(2);         // UART2 - GPIO16 RX, GPIO17 TX

struct Vec3 { float x, y, z; };
float dot3(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

const Vec3 FWD_AXIS = { 1, 0, 0 };   // same as the G-meter
const float SMOOTHING = 0.35;
const float GRAVITY = 9.80665;

// ---- Targets (pot selects) ----
struct Target { const char *label; float kmh; };
const Target TARGETS[] = {
  { "0-50",   50.0 },
  { "0-60",   60.0 },
  { "0-80",   80.0 },
  { "0-100", 100.0 }
};
const int NUM_TARGETS = sizeof(TARGETS) / sizeof(TARGETS[0]);
int targetIdx = NUM_TARGETS - 1;     // 0-100 until the pot is read
float bestTime[NUM_TARGETS];         // seconds, -1 = none yet
const int POT_PIN = 34;

// ---- Timer ----
const float LAUNCH_G       = 0.10;   // forward G that counts as "launched"
const int   LAUNCH_SAMPLES = 2;      // consecutive IMU samples above it (40ms)
const float STILL_KMH      = 3.0;    // must be below this to arm / launch
const unsigned long ARM_STILL_MS   = 2000;
const unsigned long RUN_TIMEOUT_MS = 60000;

enum TimerState { T_IDLE, T_ARMED, T_RUNNING, T_DONE };
TimerState tState = T_IDLE;
int launchCount = 0;
unsigned long firstLaunchMs = 0, tStartMs = 0, stillSinceMs = 0;
float tResult = -1;
bool isNewBest = false;

// ---- Run history (side table) ----
struct RunRec { float t; int target; };
const int NUM_RUNS = 4;
RunRec runs[NUM_RUNS];               // [0] = newest
int nRuns = 0;

// ---- Speed / IMU ----
float lastSpd = 0;                   // last GPS speed, km/h
unsigned long lastSpdMs = 0;
float vFused = 0;                    // GPS + IMU-filled speed, for the graph
float gLong = 0;                     // smoothed forward G
Vec3 fwd;

// ---- Graph (left) + run table (right) ----
const int GR_X = 40, GR_Y = 110, GR_W = 300, GR_H = 195;
const int TB_X = 380;
const float G_AXIS_MAX = 1.0;        // right-hand axis top
const int MAX_SAMPLES = 600;         // 60s at 10Hz
float sampT[MAX_SAMPLES], sampV[MAX_SAMPLES], sampG[MAX_SAMPLES];
int nSamples = 0;
float graphSpan = 12;                // seconds across the graph (doubles if exceeded)
float speedMax = 120;                // km/h at top of graph
int speedStep = 20;

uint16_t colGreen, colGrey, colGrid, colOrange;
unsigned long lastImu = 0, lastInfo = 0, lastPot = 0, lastSampleMs = 0;

float targetKmh() { return TARGETS[targetIdx].kmh; }

// ============================================================
//  IMU
// ============================================================
Vec3 readAccel() {
  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);
  return { a.acceleration.x, a.acceleration.y, a.acceleration.z };
}

// Boot zeroing: average gravity = "up", flatten FWD_AXIS to horizontal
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
}

// ============================================================
//  GPS - 5Hz, only RMC + GGA
// ============================================================
void sendPUBX(const char *body) {
  uint8_t cs = 0;
  for (const char *p = body; *p; p++) cs ^= *p;
  gpsSerial.printf("$%s*%02X\r\n", body, cs);
}

void sendUBX(const uint8_t *msg, int len) {
  uint8_t ckA = 0, ckB = 0;
  for (int i = 0; i < len; i++) { ckA += msg[i]; ckB += ckA; }
  gpsSerial.write(0xB5);
  gpsSerial.write(0x62);
  gpsSerial.write(msg, len);
  gpsSerial.write(ckA);
  gpsSerial.write(ckB);
}

void setupGps() {
  gpsSerial.setRxBufferSize(1024);
  gpsSerial.begin(9600, SERIAL_8N1, 16, 17);
  delay(100);
  sendPUBX("PUBX,40,GLL,0,0,0,0,0,0"); delay(50);
  sendPUBX("PUBX,40,GSA,0,0,0,0,0,0"); delay(50);
  sendPUBX("PUBX,40,GSV,0,0,0,0,0,0"); delay(50);
  sendPUBX("PUBX,40,VTG,0,0,0,0,0,0"); delay(50);
  const uint8_t cfgRate[] = { 0x06, 0x08, 0x06, 0x00, 0xC8, 0x00, 0x01, 0x00, 0x01, 0x00 };  // 200ms
  sendUBX(cfgRate, sizeof(cfgRate));
  delay(50);
}

bool gpsHasFix() {
  return gps.location.isValid() && gps.location.age() < 2000;
}

// ============================================================
//  GRAPH
// ============================================================
int mapX(float t) { return GR_X + (int)(t / graphSpan * GR_W); }
int mapY(float v) { v = constrain(v, 0.0f, speedMax);   return GR_Y + GR_H - (int)(v / speedMax * GR_H); }
int mapG(float g) { g = constrain(g, 0.0f, G_AXIS_MAX); return GR_Y + GR_H - (int)(g / G_AXIS_MAX * GR_H); }

// Axis ranges from the current target
void setGraphScale() {
  float kmh = targetKmh();
  speedStep = (kmh <= 60) ? 10 : 20;
  speedMax  = ceil(kmh * 1.15 / speedStep) * speedStep;
  graphSpan = (kmh <= 60) ? 8 : (kmh <= 80) ? 10 : 12;
}

void drawGraphFrame() {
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
void plotSegment(int i) {
  if (i < 1) return;
  tft.drawLine(mapX(sampT[i - 1]), mapG(sampG[i - 1]), mapX(sampT[i]), mapG(sampG[i]), colOrange);
  int x0 = mapX(sampT[i - 1]), y0 = mapY(sampV[i - 1]);
  int x1 = mapX(sampT[i]),     y1 = mapY(sampV[i]);
  tft.drawLine(x0, y0,     x1, y1,     colGreen);
  tft.drawLine(x0, y0 - 1, x1, y1 - 1, colGreen);
}

void addSample(float t, float v, float g) {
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

void drawResultMarker() {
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

// ============================================================
//  RUN TABLE (right side)
// ============================================================
void drawRunTable() {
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

void addRun(float t) {
  for (int i = min(nRuns, NUM_RUNS - 1); i > 0; i--) runs[i] = runs[i - 1];
  runs[0] = { t, targetIdx };
  if (nRuns < NUM_RUNS) nRuns++;
  drawRunTable();
}

// ============================================================
//  INFO AREA (top of screen)
// ============================================================

// Target label + best time - only redrawn when they change
void drawTargetInfo() {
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
void drawInfo(unsigned long now) {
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
  if (!gpsHasFix() && tState != T_RUNNING) {
    snprintf(noFix, sizeof(noFix), "NO GPS FIX (%d)", (int)gps.satellites.value());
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
  if (gpsHasFix()) snprintf(buf, sizeof(buf), "%3d km/h", (int)roundf(tState == T_RUNNING ? vFused : lastSpd));
  else             snprintf(buf, sizeof(buf), "--- km/h");
  tft.setTextSize(3);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextPadding(225);
  tft.drawString(buf, 250, 40);
  tft.setTextPadding(0);
}

// ============================================================
//  TIMER LOGIC
// ============================================================
void armTimer() {
  tState = T_ARMED;
  launchCount = 0;
  tResult = -1;
  isNewBest = false;
}

void startRun(unsigned long now) {
  tState = T_RUNNING;
  tStartMs = firstLaunchMs;
  vFused = lastSpd;
  nSamples = 0;
  setGraphScale();
  drawGraphFrame();
  addSample(0, vFused, gLong);
  lastSampleMs = now;
}

void finishRun(float t) {
  tResult = t;
  tState = T_DONE;
  isNewBest = (bestTime[targetIdx] < 0 || t < bestTime[targetIdx]);
  if (isNewBest) bestTime[targetIdx] = t;
  addSample(t, targetKmh(), gLong);    // end the line exactly on the target
  drawResultMarker();
  drawTargetInfo();
  addRun(t);
}

// Called for every new GPS speed
void handleSpeed(float spd, unsigned long t) {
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

// ============================================================
//  POT - target selection
// ============================================================
float readPotIndex() {
  long raw = 0;
  for (int i = 0; i < 8; i++) raw += analogRead(POT_PIN);
  raw /= 8;
  return raw / 4095.0 * (NUM_TARGETS - 1);
}

// Locked during a run; >0.6 of a step needed to change, so it doesn't flicker
void readTargetPot() {
  if (tState == T_RUNNING) return;
  float pos = readPotIndex();
  if (fabs(pos - targetIdx) > 0.6) {
    targetIdx = constrain((int)roundf(pos), 0, NUM_TARGETS - 1);
    if (tState == T_DONE) tState = T_IDLE;
    nSamples = 0;
    setGraphScale();
    drawGraphFrame();
    drawTargetInfo();
  }
}

// ============================================================
//  SETUP
// ============================================================
void setup() {
  tft.init();
  tft.setRotation(1);
  tft.fillScreen(TFT_BLACK);

  colGreen  = tft.color565(0, 220, 0);
  colGrey   = tft.color565(140, 140, 140);
  colGrid   = tft.color565(40, 40, 40);
  colOrange = tft.color565(255, 140, 0);

  analogReadResolution(12);
  analogSetPinAttenuation(POT_PIN, ADC_11db);
  targetIdx = constrain((int)roundf(readPotIndex()), 0, NUM_TARGETS - 1);
  for (int i = 0; i < NUM_TARGETS; i++) bestTime[i] = -1;

  setupGps();

  Wire.begin();
  mpu.begin();
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

  tft.setTextSize(2);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawString("KEEP STILL", 180, 150);
  delay(200);
  calibrate();
  tft.fillScreen(TFT_BLACK);

  // Static parts
  tft.drawFastHLine(0, 96, 480, colGrid);
  drawTargetInfo();
  setGraphScale();
  drawGraphFrame();
  drawRunTable();
}

// ============================================================
//  LOOP
// ============================================================
void loop() {
  unsigned long now = millis();

  // ---- GPS: drain the UART every loop, act on each new speed ----
  while (gpsSerial.available() > 0) gps.encode(gpsSerial.read());
  if (gps.speed.isUpdated()) handleSpeed(gps.speed.kmph(), millis());

  // ---- IMU (50Hz) ----
  unsigned long dtMs = now - lastImu;
  if (dtMs >= 20) {
    float dt = dtMs / 1000.0;
    lastImu = now;

    float rawLong = dot3(readAccel(), fwd) / GRAVITY;
    gLong += SMOOTHING * (rawLong - gLong);

    // Fill in speed between GPS readings (graph only)
    if (tState == T_RUNNING) vFused += rawLong * GRAVITY * dt * 3.6;

    // Launch detection
    if (tState == T_ARMED && rawLong > LAUNCH_G) {
      if (launchCount == 0) firstLaunchMs = now;
      if (++launchCount >= LAUNCH_SAMPLES) startRun(now);
    } else {
      launchCount = 0;
    }
  }

  // ---- Graph samples (10Hz while running) ----
  if (tState == T_RUNNING && now - lastSampleMs >= 100) {
    lastSampleMs = now;
    addSample((now - tStartMs) / 1000.0, vFused, gLong);
  }

  // ---- Auto-arm: stopped with a fix for ARM_STILL_MS ----
  if (gpsHasFix() && lastSpd < STILL_KMH) {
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

  if (now - lastPot  >= 100) { lastPot  = now; readTargetPot(); }
  if (now - lastInfo >= 100) { lastInfo = now; drawInfo(now); }
}