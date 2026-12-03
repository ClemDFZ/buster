#include "Telemetry.h"

#include "Car.h"
#include "Imu.h"
#include "cobs.h"
#include "config.h"
#include "crc16.h"
#include "frame.h"

#include <stddef.h>
#include <string.h>

static uint16_t g_telPeriodMs = cfg::kTelPeriodMs;
static unsigned long g_lastTelMs = 0;
static uint16_t g_binPeriodMs = cfg::kBinPeriodMs;
static unsigned long g_lastBinMs = 0;
static uint32_t g_frameSeq = 0;

static uint64_t monotonic_micros64() {
  static uint32_t last = 0;
  static uint64_t hi = 0;
  const uint32_t now = micros();
  if (now < last) {
    hi += 0x100000000ULL;
  }
  last = now;
  return hi | (uint64_t)now;
}

static void printTelemetryLine() {
  if (g_telPeriodMs == 0) {
    return;
  }
  unsigned long now = millis();
  if (now - g_lastTelMs < (unsigned long)g_telPeriodMs) {
    return;
  }
  g_lastTelMs = now;

  const float vx_sp = car.cmdX() * car.vMaxMps();
  const float vy_sp = car.cmdY() * car.vMaxMps();
  const float omega_sp = car.cmdYaw() * car.yawRateMax();

  Serial.print(F("OMNI,"));
  Serial.print(now);
  Serial.print(',');
  Serial.print(car.cmdX(), 4);
  Serial.print(',');
  Serial.print(car.cmdY(), 4);
  Serial.print(',');
  Serial.print(car.cmdYaw(), 4);
  Serial.print(',');
  Serial.print(vx_sp, 4);
  Serial.print(',');
  Serial.print(vy_sp, 4);
  Serial.print(',');
  Serial.print(omega_sp, 4);
  Serial.print(',');
  Serial.print(car.vxMeas(), 4);
  Serial.print(',');
  Serial.print(car.vyMeas(), 4);
  Serial.print(',');
  Serial.print(car.omegaOdo(), 4);
  Serial.print(',');
  Serial.print(imu::yawRate(), 4);
  Serial.print(',');
  Serial.print(imu::yawRad(), 4);
  Serial.print(',');
  Serial.print(car.yawSource() == YAW_IMU ? 1 : 0);
  Serial.print(',');
  Serial.print(imu::ok() ? 1 : 0);
  Serial.print(',');
  Serial.print(car.targetOmega(0), 4);
  Serial.print(',');
  Serial.print(car.targetOmega(1), 4);
  Serial.print(',');
  Serial.print(car.targetOmega(2), 4);
  Serial.print(',');
  Serial.print(car.targetOmega(3), 4);
  Serial.print(',');
  Serial.print(car.wheelOmega(0), 4);
  Serial.print(',');
  Serial.print(car.wheelOmega(1), 4);
  Serial.print(',');
  Serial.print(car.wheelOmega(2), 4);
  Serial.print(',');
  Serial.print(car.wheelOmega(3), 4);
  Serial.print(',');
  Serial.print(car.piVx().out, 4);
  Serial.print(',');
  Serial.print(car.piVy().out, 4);
  Serial.print(',');
  Serial.print(car.piYaw().out, 4);
  Serial.print(',');
  Serial.print(imu::lastGyroZ());
  Serial.println();
}

static void printBinaryFrame() {
  if (g_binPeriodMs == 0) {
    return;
  }
  const unsigned long now = millis();
  if (now - g_lastBinMs < (unsigned long)g_binPeriodMs) {
    return;
  }
  g_lastBinMs = now;

  DriveFrame fr;
  memset(&fr, 0, sizeof(fr));
  fr.magic = DRIVE_FRAME_MAGIC;
  fr.ver = DRIVE_FRAME_VER;
  fr.len = DRIVE_FRAME_PAYLOAD_LEN;
  fr.seq = ++g_frameSeq;
  fr.t_us = monotonic_micros64();

  float gyro[3];
  float accel[3];
  float quat[4];
  imu::copySensors(gyro, accel, quat);
  fr.gyro[0] = gyro[0];
  fr.gyro[1] = gyro[1];
  fr.gyro[2] = gyro[2];
  fr.accel[0] = accel[0];
  fr.accel[1] = accel[1];
  fr.accel[2] = accel[2];
  fr.quat[0] = quat[0];
  fr.quat[1] = quat[1];
  fr.quat[2] = quat[2];
  fr.quat[3] = quat[3];

  fr.wheel_omega[0] = car.wheelOmega(0);
  fr.wheel_omega[1] = car.wheelOmega(1);
  fr.wheel_omega[2] = car.wheelOmega(2);
  fr.wheel_omega[3] = car.wheelOmega(3);
  fr.v_x_enc = car.vxMeas();
  fr.v_y_enc = car.vyMeas();
  fr.omega_z_enc = car.omegaOdo();
  fr.odom_x = car.odomX();
  fr.odom_y = car.odomY();
  fr.yaw_rad = car.odomYaw();
  // IMU status: 0 = firmware without the check, 1 = ok, 2 = fault.
  fr.reserved = imu::ok() ? 1.0f : 2.0f;
  fr.crc16 = crc16_ccitt_false(reinterpret_cast<const uint8_t*>(&fr), offsetof(DriveFrame, crc16));

  uint8_t enc[192];
  const size_t n = cobs_encode(reinterpret_cast<const uint8_t*>(&fr), sizeof(fr), enc, sizeof(enc));
  if (n > 0) {
    Serial.write(enc, n);
    Serial.write((uint8_t)0);
  }
}

namespace telemetry {

void arm() {
  g_lastTelMs = millis();
  g_lastBinMs = millis();
}

void setTelPeriodMs(uint16_t periodMs) { g_telPeriodMs = periodMs; }
void setBinPeriodMs(uint16_t periodMs) { g_binPeriodMs = periodMs; }
uint16_t telPeriodMs() { return g_telPeriodMs; }
uint16_t binPeriodMs() { return g_binPeriodMs; }

void emit() {
  printTelemetryLine();
  printBinaryFrame();
}

}  // namespace telemetry
