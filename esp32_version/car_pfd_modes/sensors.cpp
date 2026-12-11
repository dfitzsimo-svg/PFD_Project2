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

static float pitchDeg = 0.0;      // smoothed
static float gLong    = 0.0;      // smoothed
static float gLat     = 0.0;      // smoothed
static float rawGLong = 0.0;
static float imuDt    = 0.02;
static bool  imuInitialised = false;

// ---- Baro ----
static float altitudeFt = 0.0;
static float qnhHpa     = QNH_STD;

// ---- GPS ----
static float gpsSpeedKmh = 0.0;          // keeps last value if fix is lost
static unsigned long gpsSpeedMs = 0;

// ---- Read timers ----
static unsigned long lastImuReadMs  = 0;
static unsigned long lastBaroReadMs = 0;
static unsigned long lastGpsDebugMs = 0;


// =================================================================
// IMU (MPU-6050) - pitch for the PFD, G for the G-meter and timer
// =================================================================

static Vec3 readAccel() {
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

  return { a.acceleration.x, a.acceleration.y, a.acceleration.z };
}

// Boot zeroing - replaces the old pitch-only level-on-boot.
// Averages 1 second of readings: that's gravity, so it tells us which
// way is "up" however the board is mounted. FWD_AXIS is flattened to
// horizontal to get "forward", and "right" = forward x up.
// Pitch 0 = whatever angle the unit is at now (same as before).
static void zeroImu() {
  delay(200);   // let the 21Hz filter settle

  Vec3 s = { 0, 0, 0 };
  for (int i = 0; i < CAL_SAMPLES; i++) {
    Vec3 a = readAccel();
    s.x += a.x; s.y += a.y; s.z += a.z;
    delay(CAL_SAMPLE_DELAY_MS);
  }
  upVec = norm3(s);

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

  Vec3 a = readAccel();
  float aUp    = dot3(a, upVec);
  float aFwd   = dot3(a, fwdVec);
  float aRight = dot3(a, rightVec);

  // Pitch: angle of the forward axis above horizontal
  float rawPitchDeg = atan2(aFwd, aUp) * 180.0 / PI;
  rawGLong = aFwd / GRAVITY;
  float rawGLat = aRight / GRAVITY;

  if (!imuInitialised) {
    pitchDeg = rawPitchDeg;
    gLong = rawGLong;
    gLat  = rawGLat;
    imuInitialised = true;
  } else {
    pitchDeg += PITCH_SMOOTHING * (rawPitchDeg - pitchDeg);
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

  float altM = bmp.readAltitude(qnhHpa);
  if (!isnan(altM)) altitudeFt = altM * 3.28084;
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

// TinyGPSPlus needs to see every byte, so drain the buffer every loop.
// Returns true when a new speed arrived.
static bool updateGps(unsigned long nowMs) {
  while (gpsSerial.available() > 0) gps.encode(gpsSerial.read());

  bool newSpeed = false;
  if (gps.speed.isUpdated()) {
    gpsSpeedKmh = gps.speed.kmph();
    gpsSpeedMs  = millis();
    newSpeed = true;
  }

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
unsigned long sensorSpeedTimeMs()  { return gpsSpeedMs; }
bool  sensorGpsHasFix()            { return gps.location.isValid() && gps.location.age() < 2000; }
int   sensorSatellites()           { return (int)gps.satellites.value(); }

float sensorGLong()    { return gLong; }
float sensorGLat()     { return gLat; }
float sensorRawGLong() { return rawGLong; }
float sensorImuDt()    { return imuDt; }
