// sensors.h - everything that reads the outside world:
// MPU-6050 (pitch), BMP280 (altitude), NEO-6M (speed), QNH pot.

#pragma once

// Call once from setup(). Includes the 1-second level-on-boot.
void sensorsBegin();

// Call every loop(). Each sensor only actually reads when its own
// interval has passed, so this is cheap to call often.
void sensorsUpdate(unsigned long nowMs);

// Latest values
float sensorPitchDeg();      // smoothed, level-on-boot offset removed
float sensorAltitudeFt();
float sensorSpeedKmh();      // 0 until the first GPS fix
float sensorQnhHpa();

// True once after the QNH pot has moved to a new value, then false
// until it moves again. Used to redraw the baro label.
bool sensorQnhChanged();
