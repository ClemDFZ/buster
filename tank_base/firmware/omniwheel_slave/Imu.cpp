#include "Imu.h"

#include "MPU_handler.h"
#include "Simple_MPU6050.h"
#include "config.h"

#include <Wire.h>
#include <math.h>
#include <stdlib.h>

static Simple_MPU6050 g_mpu;
static MPU_handler g_mpu_handler;
static bool g_imu_ok = false;
static int16_t g_last_gyro_z = 0;
static float g_imu_yaw_rad = 0.0f;
static float g_imu_yaw_rate = 0.0f;
static volatile float g_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
static volatile float g_gyro_f[3] = {0.0f, 0.0f, 0.0f};
static volatile float g_accel_f[3] = {0.0f, 0.0f, 0.0f};

// Sample gate. Same limits as tank_base/heading.py on the host.
static const int16_t kAccelRail = 32000;          // all three axes at the rail
static const int16_t kGyroImpossible = 9400;      // ~10 rad/s at 16.4 LSB/dps
static const float kStepBaseRad = 0.20f;
static const float kStepRateRadS = 6.0f;
static const uint8_t kMaxSpikeRejects = 3;        // then the new attitude is real
static const uint8_t kFaultSamples = 10;
static const uint8_t kRecoverSamples = 10;
static const unsigned long kStaleMs = 500;

static float g_prev_q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
static bool g_have_prev = false;
static bool g_fault = false;
static uint8_t g_bad_count = 0;
static uint8_t g_good_count = 0;
static uint8_t g_spike_count = 0;
static unsigned long g_last_good_ms = 0;
static unsigned long g_fault_since_ms = 0;

static bool sampleSane(const int16_t* gyro, const int16_t* accel, const float* q) {
  if (abs(accel[0]) > kAccelRail && abs(accel[1]) > kAccelRail && abs(accel[2]) > kAccelRail) {
    return false;
  }
  for (uint8_t i = 0; i < 3; i++) {
    if (abs(gyro[i]) > kGyroImpossible) {
      return false;
    }
  }
  const float n = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
  return n > 0.9f && n < 1.1f;
}

/** True when the sample may be used. Drops single-sample spikes and tracks faults. */
static bool acceptSample(const int16_t* gyro, const int16_t* accel, const float* q) {
  const unsigned long now = millis();
  if (!sampleSane(gyro, accel, q)) {
    g_good_count = 0;
    if (!g_fault && ++g_bad_count >= kFaultSamples) {
      g_fault = true;
      g_have_prev = false;  // an isolated bad sample keeps the spike reference
      g_fault_since_ms = now;
    }
    return false;
  }
  g_bad_count = 0;
  if (g_have_prev) {
    float dot = fabsf(q[0] * g_prev_q[0] + q[1] * g_prev_q[1] + q[2] * g_prev_q[2] + q[3] * g_prev_q[3]);
    if (dot > 1.0f) {
      dot = 1.0f;
    }
    const float step = 2.0f * acosf(dot);
    const float limit = kStepBaseRad + kStepRateRadS * 0.001f * (float)(now - g_last_good_ms);
    if (step > limit && g_spike_count < kMaxSpikeRejects) {
      g_spike_count++;
      return false;
    }
  }
  g_spike_count = 0;
  for (uint8_t i = 0; i < 4; i++) {
    g_prev_q[i] = q[i];
  }
  g_have_prev = true;
  g_last_good_ms = now;
  if (g_fault) {
    if (++g_good_count < kRecoverSamples) {
      return false;
    }
    g_fault = false;
  }
  return true;
}

/** Yaw from DMP: Euler psi in degrees — matches rc_control::get_yaw */
static float getYawEulerDeg(int32_t* quat) {
  Quaternion q;
  float euler[3];
  float eulerDEG[3];
  g_mpu.GetQuaternion(&q, quat);
  g_mpu.GetEuler(euler, &q);
  g_mpu.ConvertToDegrees(euler, eulerDEG);
  return eulerDEG[0];
}

static void onMpuFifo(int16_t* gyro, int16_t* accel, int32_t* quat) {
  // Same DMP scale as mega_drive (raw counts into DriveFrame floats)
  const float scale_q = 1.0f / 1073741824.0f;  // 1/(1<<30)
  float q[4];
  for (uint8_t i = 0; i < 4; i++) {
    q[i] = ((float)quat[i]) * scale_q;
  }
  // Raw gyro and accel are always forwarded so the host can see a fault.
  for (uint8_t i = 0; i < 3; i++) {
    g_gyro_f[i] = (float)gyro[i];
    g_accel_f[i] = (float)accel[i];
  }
  g_last_gyro_z = gyro[2];
  if (!acceptSample(gyro, accel, q)) {
    return;  // keep the last good attitude
  }
  const float yaw_deg = getYawEulerDeg(quat);
  g_mpu_handler.update_measure(yaw_deg);
  g_imu_yaw_rad = -yaw_deg * (float)(M_PI / 180.0f);
  for (uint8_t i = 0; i < 4; i++) {
    g_quat[i] = q[i];
  }
}

namespace imu {

void begin() {
  g_mpu.begin();
  g_mpu.Set_DMP_Output_Rate_Hz(cfg::kDmpRateHz);
  g_mpu.SetAddress(MPU6050_DEFAULT_ADDRESS);
  g_mpu.CalibrateMPU();
  g_mpu.load_DMP_Image();
  g_mpu.on_FIFO(onMpuFifo);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(25000, true);
#endif
  g_imu_ok = true;
  g_last_good_ms = millis();
}

void reload() {
  g_mpu.load_DMP_Image();  // blocks; the caller must have stopped the wheels
  g_have_prev = false;
  g_bad_count = g_good_count = g_spike_count = 0;
  g_fault = true;  // cleared by kRecoverSamples good samples
  g_fault_since_ms = g_last_good_ms = millis();
}

unsigned long faultAgeMs() { return ok() ? 0 : millis() - (g_fault ? g_fault_since_ms : g_last_good_ms); }

void poll() {
  if (g_imu_ok) {
    (void)g_mpu.dmp_read_fifo();
  }
}

bool ok() { return g_imu_ok && !g_fault && (millis() - g_last_good_ms) < kStaleMs; }

float yawRad() { return g_imu_yaw_rad; }

float yawRate() { return g_imu_yaw_rate; }

int16_t lastGyroZ() { return g_last_gyro_z; }

float sampleAveragedRate() {
  const float w = -g_mpu_handler.get_averaged_speed();
  g_imu_yaw_rate = w;
  return w;
}

void copyQuat(float q[4]) {
  noInterrupts();
  q[0] = g_quat[0];
  q[1] = g_quat[1];
  q[2] = g_quat[2];
  q[3] = g_quat[3];
  interrupts();
}

void copySensors(float gyro[3], float accel[3], float quat[4]) {
  noInterrupts();
  gyro[0] = g_gyro_f[0];
  gyro[1] = g_gyro_f[1];
  gyro[2] = g_gyro_f[2];
  accel[0] = g_accel_f[0];
  accel[1] = g_accel_f[1];
  accel[2] = g_accel_f[2];
  quat[0] = g_quat[0];
  quat[1] = g_quat[1];
  quat[2] = g_quat[2];
  quat[3] = g_quat[3];
  interrupts();
}

}  // namespace imu
