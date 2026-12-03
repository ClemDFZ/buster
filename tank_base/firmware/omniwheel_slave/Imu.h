#pragma once

#include <stdint.h>

namespace imu {

void begin();
void poll();
bool ok();
// Milliseconds since the IMU stopped being trustworthy, 0 when ok().
unsigned long faultAgeMs();
// Reload the DMP after a fault. Blocking; yaw restarts from a new reference.
void reload();

float yawRad();
float yawRate();
int16_t lastGyroZ();

// Side effect: consumes the yaw averager. Call once per outer step, only if ok().
float sampleAveragedRate();

void copyQuat(float q[4]);
void copySensors(float gyro[3], float accel[3], float quat[4]);

}  // namespace imu
