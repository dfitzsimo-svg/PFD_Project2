// sensors.h - everything that reads the outside world:
// MPU-6050 (pitch + G), BMP280 (altitude), NEO-6M (speed).
// Shared by all three modes - sensors keep running whatever is on screen.
// (The knob has its own file now: knob.h)

#pragma once

// What happened on this call to sensorsUpdate()
struct SensorEvents {
  bool imu;     // a new IMU sample was taken (50Hz)
  bool speed;   // a new GPS speed arrived (5Hz)
};

// Call once from setup(). Includes the ~1.2 second boot zeroing -
// keep the unit still.
void sensorsBegin();

// Call every loop(). Each sensor only reads when its own interval has
// passed, so this is cheap to call often.
SensorEvents sensorsUpdate(unsigned long nowMs);

// ---- PFD ----
float sensorPitchDeg();          // smoothed, 0 = attitude at boot
float sensorAltitudeFt();
float sensorQnhHpa();
void  sensorsSetQnh(float hpa);  // set by the knob in PFD mode

// ---- GPS ----
float sensorSpeedKmh();          // last GPS speed (0 until the first fix)
unsigned long sensorSpeedTimeMs();   // millis() when that speed arrived
bool  sensorGpsHasFix();
int   sensorSatellites();

// ---- GPS-suggested QNH ----
bool  sensorGpsQnhReady();       // enough good samples for a reliable suggestion
bool  sensorGpsQnhCollecting();  // has started, not ready yet
float sensorGpsQnhHpa();         // the suggestion (hPa)

// ---- G (G-meter / timer) ----
float sensorGLong();             // smoothed, + = accelerating, - = braking
float sensorGLat();              // smoothed, + = turning right
float sensorRawGLong();          // latest unsmoothed forward G (timer launch detect)
float sensorImuDt();             // seconds between the last two IMU samples