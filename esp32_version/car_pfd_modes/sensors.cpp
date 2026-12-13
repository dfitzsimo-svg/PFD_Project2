// sensors.cpp

#include "sensors.h"
#include "config.h"
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_MPU6050.h>
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>

// ---- Small vector helpers ----
struct Vec3 { float x, y, z; };
static float dot3(Vec3 a, Vec3 b)   { return a.x * b.x + a.y * b.y + a.z * b.z; }
static Vec3  cross3(Vec3 a, Vec3 b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
static Vec3  norm3(Vec3 a)          { float l = sqrt(dot3(a, a)); return { a.x / l, a.y / l, a.z / l }; }

// ---- Hardware objects ----
static Adafruit_BMP280  bmp;
static Adafruit_MPU6050 mpu;
static TinyGPSPlus      gps;
static HardwareSerial   gpsSerial(2);   // UART2

static bool bmpOK = false;
static bool mpuOK = false;

// ---- IMU: car directions in sensor coordinates (set by boot zeroing) ----
static Vec3 upVec    = { 0, 0, 1 };
static Vec3 fwdVec   = { 1, 0, 0 };
static Vec3 rightVec = { 0, 1, 0 };

static float pitchDeg = 0.0;      // what the PFD shows
static Vec3  gyroBiasDeg = { 0, 0, 0 };   // gyro reading at rest (deg/s), measured at boot
static float gLong    = 0.0;      // smoothed
static float gLat     = 0.0;      // smoothed
static float rawGLong = 0.0;
static float imuDt    = 0.02;
static bool  imuInitialised = false;

// ---- Baro ----
static float altitudeFt = 0.0;
static float qnhHpa     = QNH_STD;
static float baroHpa    = 0.0;          // latest corrected pressure (0 = none yet)

// ---- GPS ----
static float gpsSpeedKmh = 0.0;          // keeps last value if fix is lost
static unsigned long gpsSpeedMs = 0;

// GPS forward acceleration (m/s^2), worked out from the change in GPS speed.
// Used to take the car's own acceleration out of the pitch calculation.
static float gpsAccel = 0.0;
static unsigned long gpsAccelMs = 0;     // millis() of the last update (0 = never)
static float prevSpeedMps = 0.0;
static double prevSpeedTimeS = -1.0;     // GPS time of day of that speed (-1 = none)

// The accelerometer readings averaged over the same windows as the GPS
// speed changes, and smoothed the same way, so the two line up in time
// when one is subtracted from the other. (GPS acceleration arrives a few
// hundred ms late - subtracting it from an up-to-the-moment accelerometer
// reading gives a big wrong angle whenever the acceleration changes.)
// Last ~1.3s of accelerometer readings (forward and up), so a window
// can be picked out that lines up with each GPS speed change.
struct ImuHist { unsigned long ms; float fwd, up; };
static const int IMU_HIST_LEN = 64;      // 64 x 20ms = 1.28s
static ImuHist imuHist[IMU_HIST_LEN];
static int imuHistNext = 0;
static float imuFwdMatched = 0.0, imuUpMatched = 0.0;
static bool  imuMatchedInit = false;
static float accelPitchGpsDeg = 0.0;     // accelerometer pitch with GPS acceleration removed (5Hz)

// GPS-suggested QNH
static double gpsQnhSum = 0.0;           // running total while collecting the first samples
static float  gpsQnh = 0.0;              // current estimate (hPa)
static int    gpsQnhSamples = 0;
static unsigned long lastGpsQnhMs = 0;

// ---- Read timers ----
static unsigned long lastImuReadMs  = 0;
static unsigned long lastBaroReadMs = 0;
static unsigned long lastGpsDebugMs = 0;


// =================================================================
// IMU (MPU-6050) - pitch for the PFD, G for the G-meter and timer
// =================================================================

// Reads accelerometer (m/s^2) and gyro (converted to deg/s)
static void readImu(Vec3 &acc, Vec3 &gyroDeg) {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

#if DEBUG_IMU
  static int n = 0;
  if (++n >= 10) {   // every 10th read = 5 times a second
    n = 0;
    Serial.print("ax "); Serial.print(a.acceleration.x, 2);
    Serial.print("   ay "); Serial.print(a.acceleration.y, 2);
    Serial.print("   az "); Serial.println(a.acceleration.z, 2);
  }
#endif

  acc     = { a.acceleration.x, a.acceleration.y, a.acceleration.z };
  gyroDeg = { g.gyro.x * 180.0f / (float)PI, g.gyro.y * 180.0f / (float)PI, g.gyro.z * 180.0f / (float)PI };
}
//static Vec3 readAccel() { ... return { a.acceleration.x, ... }; }   // old - accel only

// Boot zeroing - replaces the old pitch-only level-on-boot.
// Averages 1 second of readings: that's gravity, so it tells us which
// way is "up" however the board is mounted. FWD_AXIS is flattened to
// horizontal to get "forward", and "right" = forward x up.
// Pitch 0 = whatever angle the unit is at now (same as before).
static void zeroImu() {
  delay(200);   // let the 21Hz filter settle

  Vec3 s  = { 0, 0, 0 };
  Vec3 gs = { 0, 0, 0 };
  for (int i = 0; i < CAL_SAMPLES; i++) {
    Vec3 a, g;
    readImu(a, g);
    s.x  += a.x; s.y  += a.y; s.z  += a.z;
    gs.x += g.x; gs.y += g.y; gs.z += g.z;   // gyro should read 0 at rest - whatever it reads is its offset
    delay(CAL_SAMPLE_DELAY_MS);
  }
  upVec = norm3(s);
  gyroBiasDeg = { gs.x / CAL_SAMPLES, gs.y / CAL_SAMPLES, gs.z / CAL_SAMPLES };

  Vec3 f = { FWD_AXIS_X, FWD_AXIS_Y, FWD_AXIS_Z };
  float d = dot3(f, upVec);
  if (fabs(d) > 0.9) {
    Serial.println("WARNING: FWD_AXIS is nearly vertical - unit lying flat, or wrong axis in config.h");
  }
  fwdVec   = norm3({ f.x - d * upVec.x, f.y - d * upVec.y, f.z - d * upVec.z });
  rightVec = cross3(fwdVec, upVec);

  Serial.print("IMU zeroed - up vector: ");
  Serial.print(upVec.x, 2); Serial.print(", ");
  Serial.print(upVec.y, 2); Serial.print(", ");
  Serial.println(upVec.z, 2);
}

static void beginImu() {
  mpuOK = mpu.begin();
  if (!mpuOK) {
    Serial.println("MPU6050 NOT found - pitch and G will stay at 0.");
    return;
  }
  Serial.println("MPU6050 found OK");
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);   // was 2G - G-meter needs the headroom
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  // Don't call mpu.begin() again - it resets the settings above.

  zeroImu();
}

// Returns true when a new sample was taken
static bool updateImu(unsigned long nowMs) {
  if (!mpuOK || nowMs - lastImuReadMs < IMU_READ_INTERVAL_MS) return false;
  imuDt = (lastImuReadMs == 0) ? IMU_READ_INTERVAL_MS / 1000.0 : (nowMs - lastImuReadMs) / 1000.0;
  lastImuReadMs = nowMs;

  Vec3 a, g;
  readImu(a, g);
  float aUp    = dot3(a, upVec);
  float aFwd   = dot3(a, fwdVec);
  float aRight = dot3(a, rightVec);

  // Pitch: angle of the forward axis above horizontal
  float rawPitchDeg = atan2(aFwd, aUp) * 180.0 / PI;
  rawGLong = aFwd / GRAVITY;
  float rawGLat = aRight / GRAVITY;

#if PITCH_FUSION
  // ---- Pitch = gyro + accelerometer (complementary filter) ----
  // The accelerometer can't tell tilt from acceleration: speeding up at
  // 0.3g looks exactly like a 17 degree nose-up tilt. So:
  //  1. Take the car's real forward acceleration (from GPS speed) out of
  //     the accelerometer's forward reading before working out the angle.
  //  2. Follow the gyro (rotation rate - not fooled by acceleration) and
  //     only let that corrected accelerometer angle pull it in slowly,
  //     to stop the gyro drifting.
  bool gpsAccelOK = sensorGpsHasFix() && gpsAccelMs != 0 &&
                    (nowMs - gpsAccelMs) < GPS_ACCEL_MAX_AGE_MS;

  // Keep a history for the time-matched average (see updateGpsAccel)
  imuHist[imuHistNext] = { nowMs, aFwd, aUp };
  imuHistNext = (imuHistNext + 1) % IMU_HIST_LEN;

  // With GPS: the time-matched, acceleration-free angle (updated 5x a second).
  // Without: the plain accelerometer angle, acceleration and all.
  float accelPitchDeg = gpsAccelOK ? accelPitchGpsDeg : rawPitchDeg;
  //float aFwdCorr = gpsAccelOK ? aFwd - gpsAccel : aFwd;   // first try - not time-matched
  //float accelPitchDeg = atan2(aFwdCorr, aUp) * 180.0 / PI;

  // Nose-up rotation rate = rotation about the car's side-to-side axis
  Vec3 gc = { g.x - gyroBiasDeg.x, g.y - gyroBiasDeg.y, g.z - gyroBiasDeg.z };
  float pitchRateDeg = GYRO_PITCH_SIGN * dot3(gc, rightVec);

  // Without GPS the accelerometer still contains the acceleration, so
  // trust it even less (longer time constant)
  float tau   = gpsAccelOK ? PITCH_ACCEL_TAU_S : PITCH_ACCEL_TAU_NOGPS_S;
  float alpha = tau / (tau + imuDt);

#if DEBUG_PITCH
  static int dn = 0;
  if (++dn >= 10) {   // 5 times a second
    dn = 0;
    Serial.print("pitch "); Serial.print(pitchDeg, 1);
    Serial.print("  accel-only "); Serial.print(rawPitchDeg, 1);
    Serial.print("  accel-corrected "); Serial.print(accelPitchDeg, 1);
    Serial.print("  gyro rate "); Serial.print(pitchRateDeg, 1);
    Serial.print("  gpsAccel "); Serial.print(gpsAccelOK ? gpsAccel : 0.0, 2);
    Serial.println(gpsAccelOK ? "" : " (no GPS)");
  }
#endif
#else
  (void)g;
#endif

  if (!imuInitialised) {
    pitchDeg = rawPitchDeg;
    gLong = rawGLong;
    gLat  = rawGLat;
    imuInitialised = true;
  } else {
#if PITCH_FUSION
    pitchDeg = alpha * (pitchDeg + pitchRateDeg * imuDt) + (1.0 - alpha) * accelPitchDeg;
#else
    pitchDeg += PITCH_SMOOTHING * (rawPitchDeg - pitchDeg);   // old: accelerometer only
#endif
    gLong    += G_SMOOTHING * (rawGLong - gLong);
    gLat     += G_SMOOTHING * (rawGLat  - gLat);
  }
  return true;
}


// =================================================================
// Barometer (BMP280) - altitude
// =================================================================

static void beginBaro() {
  bmpOK = bmp.begin(0x76);
  if (!bmpOK) bmpOK = bmp.begin(0x77);

  if (!bmpOK) {
    Serial.println("BMP280 NOT found - check wiring. Altitude will read 0.");
    return;
  }
  Serial.println("BMP280 found OK");
  bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                  Adafruit_BMP280::SAMPLING_X2,
                  Adafruit_BMP280::SAMPLING_X16,
                  Adafruit_BMP280::FILTER_X16,
                  Adafruit_BMP280::STANDBY_MS_125);
}

static void updateBaro(unsigned long nowMs) {
  if (!bmpOK || nowMs - lastBaroReadMs < BARO_READ_INTERVAL_MS) return;
  lastBaroReadMs = nowMs;

  //float altM = bmp.readAltitude(qnhHpa);
  //if (!isnan(altM)) altitudeFt = altM * 3.28084;

  // Read the pressure ourselves so a calibration offset can be added
  // (BARO_OFFSET_HPA in config.h), then the same formula the Adafruit
  // library uses inside readAltitude().
  float rawHpa = bmp.readPressure() / 100.0;          // Pa -> hPa
  if (isnan(rawHpa) || rawHpa <= 0) return;
  float hpa  = rawHpa + BARO_OFFSET_HPA;
  baroHpa    = hpa;                                    // kept for the GPS QNH estimate
  float altM = 44330.0 * (1.0 - pow(hpa / qnhHpa, 0.1903));
  altitudeFt = altM * 3.28084;

#if DEBUG_BARO
  Serial.print("Baro raw: ");    Serial.print(rawHpa, 2);
  Serial.print(" hPa  corrected: "); Serial.print(hpa, 2);
  Serial.print(" hPa  QNH: ");   Serial.print(qnhHpa, 2);
  Serial.print("  alt: ");       Serial.print(altitudeFt, 0);
  Serial.println(" ft");
#endif
}


// =================================================================
// GPS (NEO-6M) - speed, set to 5Hz
// =================================================================

// u-blox NMEA "PUBX" command - works out the checksum itself
static void sendPUBX(const char *body) {
  uint8_t cs = 0;
  for (const char *p = body; *p; p++) cs ^= *p;
  gpsSerial.printf("$%s*%02X\r\n", body, cs);
}

// Binary UBX message (class, id, length, payload) - adds header + checksum
static void sendUBX(const uint8_t *msg, int len) {
  uint8_t ckA = 0, ckB = 0;
  for (int i = 0; i < len; i++) { ckA += msg[i]; ckB += ckA; }
  gpsSerial.write(0xB5);
  gpsSerial.write(0x62);
  gpsSerial.write(msg, len);
  gpsSerial.write(ckA);
  gpsSerial.write(ckB);
}

static void beginGps() {
  gpsSerial.setRxBufferSize(1024);   // margin for long PFD frames
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  delay(100);

  // Turn off sentences we don't use so 5Hz fits in 9600 baud.
  // TinyGPSPlus only needs RMC (speed) and GGA (fix / sats).
  sendPUBX("PUBX,40,GLL,0,0,0,0,0,0"); delay(50);
  sendPUBX("PUBX,40,GSA,0,0,0,0,0,0"); delay(50);
  sendPUBX("PUBX,40,GSV,0,0,0,0,0,0"); delay(50);
  sendPUBX("PUBX,40,VTG,0,0,0,0,0,0"); delay(50);

  // CFG-RATE: measure every 200ms (5Hz)
  const uint8_t cfgRate[] = { 0x06, 0x08, 0x06, 0x00, 0xC8, 0x00, 0x01, 0x00, 0x01, 0x00 };
  sendUBX(cfgRate, sizeof(cfgRate));
  delay(50);

  Serial.println("GPS started on UART2 (RX=16, TX=17), 5Hz");
}

// ---- GPS forward acceleration ----
// Change in speed / change in time. The time comes from the GPS's own
// clock (in the same RMC sentence as the speed) rather than millis(),
// because a long PFD frame can delay when we read it by tens of ms,
// which would be a big error over a 200ms gap.
static void updateGpsAccel() {
  if (!gps.time.isValid() || !sensorGpsHasFix()) {
    prevSpeedTimeS = -1.0;
    imuMatchedInit = false;
    return;
  }

  double t = gps.time.hour() * 3600.0 + gps.time.minute() * 60.0 +
             gps.time.second() + gps.time.centisecond() / 100.0;
  float v = gps.speed.mps();

  if (prevSpeedTimeS >= 0.0) {
    double dt = t - prevSpeedTimeS;
    if (dt < 0) dt += 86400.0;                 // midnight
    // Accelerometer averaged over the same stretch of time the GPS speed
    // change covers. GPS reports each speed a little after it was
    // measured (GPS_LATENCY_MS), so the window is shifted back by that.
    unsigned long winEnd   = millis() - GPS_LATENCY_MS;
    unsigned long winStart = winEnd - (unsigned long)(dt * 1000.0);
    float fwdSum = 0.0, upSum = 0.0;
    int n = 0;
    for (int i = 0; i < IMU_HIST_LEN; i++) {
      if (imuHist[i].ms == 0) continue;
      long fromStart = (long)(imuHist[i].ms - winStart);
      long fromEnd   = (long)(imuHist[i].ms - winEnd);
      if (fromStart > 0 && fromEnd <= 0) {
        fwdSum += imuHist[i].fwd;
        upSum  += imuHist[i].up;
        n++;
      }
    }

    if (dt > 0.05 && dt < 1.0 && n > 0) {
      float aRaw = (v - prevSpeedMps) / dt;

      float fwdAvg = fwdSum / n;
      float upAvg  = upSum  / n;
      if (!imuMatchedInit) {
        gpsAccel = aRaw;
        imuFwdMatched = fwdAvg;
        imuUpMatched  = upAvg;
        imuMatchedInit = true;
      } else {
        // ...and smoothed exactly like the GPS acceleration
        gpsAccel      += GPS_ACCEL_SMOOTHING * (aRaw   - gpsAccel);
        imuFwdMatched += GPS_ACCEL_SMOOTHING * (fwdAvg - imuFwdMatched);
        imuUpMatched  += GPS_ACCEL_SMOOTHING * (upAvg  - imuUpMatched);
      }
      // Forward reading minus the car's real acceleration = just the tilt
      accelPitchGpsDeg = atan2(imuFwdMatched - gpsAccel, imuUpMatched) * 180.0 / PI;
      gpsAccelMs = millis();
    }
  }
  prevSpeedMps   = v;
  prevSpeedTimeS = t;
}

// ---- GPS-suggested QNH ----
// The altimeter turns pressure + QNH into altitude. Run it backwards with
// the GPS altitude and you get the QNH that would make the altimeter
// agree with GPS. GPS height is noisy (+-10m or so = +-1.2 hPa), so only
// good fixes are used, one sample a second, averaged over a couple of
// minutes. Works while driving - each sample pairs pressure and GPS
// height from the same moment.
static void updateGpsQnh(unsigned long nowMs) {
  if (nowMs - lastGpsQnhMs < QNH_GPS_SAMPLE_MS) return;
  lastGpsQnhMs = nowMs;

  if (baroHpa <= 0) return;
  if (!sensorGpsHasFix() || !gps.altitude.isValid() || gps.altitude.age() > 1500) return;
  if ((int)gps.satellites.value() < QNH_GPS_MIN_SATS) return;
  if (!gps.hdop.isValid() || gps.hdop.hdop() > QNH_GPS_MAX_HDOP) return;

  float h = gps.altitude.meters();                         // above mean sea level
  float q = baroHpa / pow(1.0 - h / 44330.0, 1.0 / 0.1903);
  if (isnan(q) || q < QNH_MIN || q > QNH_MAX) return;      // nonsense - ignore

  gpsQnhSamples++;
  if (gpsQnhSamples <= QNH_GPS_AVG_SAMPLES) {
    gpsQnhSum += q;                                        // plain average at first...
    gpsQnh = gpsQnhSum / gpsQnhSamples;
  } else {
    gpsQnh += (q - gpsQnh) / QNH_GPS_AVG_SAMPLES;          // ...then a slow rolling average
  }

#if DEBUG_GPS_QNH
  Serial.print("GPS QNH sample "); Serial.print(q, 1);
  Serial.print("  avg "); Serial.print(gpsQnh, 1);
  Serial.print("  (n="); Serial.print(gpsQnhSamples);
  Serial.print(", GPS alt "); Serial.print(h, 1);
  Serial.print(" m, sats "); Serial.print(gps.satellites.value());
  Serial.print(", hdop "); Serial.print(gps.hdop.hdop(), 1);
  Serial.println(")");
#endif
}

// TinyGPSPlus needs to see every byte, so drain the buffer every loop.
// Returns true when a new speed arrived.
static bool updateGps(unsigned long nowMs) {
  while (gpsSerial.available() > 0) gps.encode(gpsSerial.read());

  bool newSpeed = false;
  if (gps.speed.isUpdated()) {
    gpsSpeedKmh = gps.speed.kmph();
    gpsSpeedMs  = millis();
    newSpeed = true;
    updateGpsAccel();
  }

  updateGpsQnh(nowMs);

#if DEBUG_GPS
  if (nowMs - lastGpsDebugMs >= 1000) {
    lastGpsDebugMs = nowMs;
    Serial.print("GPS chars: ");
    Serial.print(gps.charsProcessed());
    Serial.print("   sats: ");
    Serial.print(gps.satellites.value());
    Serial.print("   fix: ");
    Serial.print(gps.location.isValid() ? "YES" : "no");
    Serial.print("   speed: ");
    Serial.println(gpsSpeedKmh);
  }
#else
  (void)nowMs;
  (void)lastGpsDebugMs;
#endif

  return newSpeed;
}


// =================================================================
// Public functions
// =================================================================

void sensorsBegin() {
  Wire.begin();
  beginBaro();
  beginImu();
  beginGps();
}

SensorEvents sensorsUpdate(unsigned long nowMs) {
  SensorEvents ev;
  updateBaro(nowMs);
  ev.imu   = updateImu(nowMs);
  ev.speed = updateGps(nowMs);
  return ev;
}

float sensorPitchDeg()   { return pitchDeg; }
float sensorAltitudeFt() { return altitudeFt; }
float sensorQnhHpa()     { return qnhHpa; }

void sensorsSetQnh(float hpa) {
  qnhHpa = hpa;
  lastBaroReadMs = 0;   // re-read altitude straight away with the new QNH
}

float sensorSpeedKmh()             { return gpsSpeedKmh; }

bool  sensorGpsQnhReady()          { return gpsQnhSamples >= QNH_GPS_MIN_SAMPLES; }
bool  sensorGpsQnhCollecting()     { return gpsQnhSamples > 0 && gpsQnhSamples < QNH_GPS_MIN_SAMPLES; }
float sensorGpsQnhHpa()            { return gpsQnh; }
unsigned long sensorSpeedTimeMs()  { return gpsSpeedMs; }
bool  sensorGpsHasFix()            { return gps.location.isValid() && gps.location.age() < 2000; }
int   sensorSatellites()           { return (int)gps.satellites.value(); }

float sensorGLong()    { return gLong; }
float sensorGLat()     { return gLat; }
float sensorRawGLong() { return rawGLong; }
float sensorImuDt()    { return imuDt; }