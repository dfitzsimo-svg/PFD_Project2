// sensors.cpp

#include "sensors.h"
#include "config.h"
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_MPU6050.h>
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>

// ---- Hardware objects ----
static Adafruit_BMP280  bmp;
static Adafruit_MPU6050 mpu;
static TinyGPSPlus      gps;
static HardwareSerial   gpsSerial(2);   // UART2

static bool bmpOK = false;
static bool mpuOK = false;

// ---- Latest values ----
static float pitchOffsetDeg   = 0.0;
static float smoothedPitchDeg = 0.0;
static bool  pitchInitialised = false;

static float altitudeFt = 0.0;

static bool  gpsHasFix   = false;
static float gpsSpeedKmh = 0.0;   // keeps last value if fix is lost

static float qnhHpa = QNH_STD;
static bool  qnhChangedFlag = false;

// ---- Read timers ----
static unsigned long lastImuReadMs  = 0;
static unsigned long lastBaroReadMs = 0;
static unsigned long lastQnhReadMs  = 0;
static unsigned long lastGpsDebugMs = 0;


// =================================================================
// IMU (MPU-6050) - pitch
// =================================================================

// One raw pitch reading in degrees, before level offset or smoothing.
// Used by both the boot levelling and the 50Hz read so they match.
// NOTE: this is the one place to change for the sideways mounting.
static float readRawPitchDeg() {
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

  // Y axis as the tilt axis (rotated 90 deg from the original X).
  return atan2(a.acceleration.x,
                sqrt(a.acceleration.y * a.acceleration.y +
                     a.acceleration.z * a.acceleration.z))
         * 180.0 / PI;
}

static void beginImu() {
  mpuOK = mpu.begin();
  if (!mpuOK) {
    Serial.println("MPU6050 NOT found - pitch will stay at 0.");
    return;
  }
  Serial.println("MPU6050 found OK");
  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  // Don't call mpu.begin() again - it resets the settings above.

  // Level on boot: whatever angle the unit is at now is "level".
  // Short pause so the 21Hz filter settles, then average 1 second.
  delay(200);
  float sum = 0.0;
  for (int i = 0; i < LEVEL_SAMPLES; i++) {
    sum += readRawPitchDeg();
    delay(LEVEL_SAMPLE_DELAY_MS);
  }
  pitchOffsetDeg = sum / LEVEL_SAMPLES;
  Serial.print("Level set - pitch offset: ");
  Serial.print(pitchOffsetDeg);
  Serial.println(" deg");
}

static void updateImu(unsigned long nowMs) {
  if (!mpuOK || nowMs - lastImuReadMs < IMU_READ_INTERVAL_MS) return;
  lastImuReadMs = nowMs;

  float rawPitchDeg = readRawPitchDeg() - pitchOffsetDeg;

  if (!pitchInitialised) {
    smoothedPitchDeg = rawPitchDeg;
    pitchInitialised = true;
  } else {
    smoothedPitchDeg = PITCH_SMOOTHING * rawPitchDeg +
                       (1.0 - PITCH_SMOOTHING) * smoothedPitchDeg;
  }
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
// QNH potentiometer
// =================================================================

// Pot averaged over 8 samples, converted to hPa.
static float readPotHpa() {
  long raw = 0;
  for (int i = 0; i < 8; i++) raw += analogRead(QNH_POT_PIN);
  raw /= 8;
  return QNH_MIN + (QNH_MAX - QNH_MIN) * raw / 4095.0;
}

// Whole hPa, with 1013 snapped to exact standard.
static float roundToQnh(float hpa) {
  float q = roundf(hpa);
  return (q == 1013.0) ? QNH_STD : q;
}

static void beginQnhPot() {
  analogReadResolution(12);                         // 0..4095
  analogSetPinAttenuation(QNH_POT_PIN, ADC_11db);   // full 0..3.3V
  qnhHpa = roundToQnh(readPotHpa());
  Serial.print("QNH at startup: ");
  Serial.println(qnhHpa);
}

// Only changes the setting once the knob has moved more than 0.6 hPa,
// which stops it flickering between two values.
static void updateQnhPot(unsigned long nowMs) {
  if (nowMs - lastQnhReadMs < QNH_READ_INTERVAL_MS) return;
  lastQnhReadMs = nowMs;

  float val = readPotHpa();
  if (fabs(val - qnhHpa) > 0.6) {
    qnhHpa = roundToQnh(val);
    qnhChangedFlag = true;
    lastBaroReadMs = 0;   // re-read altitude straight away with new QNH

    Serial.print("QNH: ");
    Serial.println(qnhHpa);
  }
}


// =================================================================
// GPS (NEO-6M) - speed
// =================================================================

static void beginGps() {
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println("GPS serial started on UART2 (RX=16, TX=17)");
}

// TinyGPSPlus needs to see every byte, so drain the buffer every loop.
static void updateGps(unsigned long nowMs) {
  while (gpsSerial.available() > 0) {
    if (gps.encode(gpsSerial.read())) {
      if (gps.speed.isValid()) {
        gpsSpeedKmh = gps.speed.kmph();
        gpsHasFix = true;
      }
    }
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
    Serial.print("   speed valid: ");
    Serial.println(gps.speed.isValid() ? "YES" : "no");
  }
#endif
}


// =================================================================
// Public functions
// =================================================================

void sensorsBegin() {
  Wire.begin();
  beginBaro();
  beginImu();
  beginGps();
  beginQnhPot();
}

void sensorsUpdate(unsigned long nowMs) {
  updateQnhPot(nowMs);   // before the baro, so a new QNH is used next read
  updateBaro(nowMs);
  updateImu(nowMs);
  updateGps(nowMs);
}

float sensorPitchDeg()   { return smoothedPitchDeg; }
float sensorAltitudeFt() { return altitudeFt; }
float sensorSpeedKmh()   { return gpsHasFix ? gpsSpeedKmh : 0.0; }
float sensorQnhHpa()     { return qnhHpa; }

bool sensorQnhChanged() {
  bool changed = qnhChangedFlag;
  qnhChangedFlag = false;
  return changed;
}
