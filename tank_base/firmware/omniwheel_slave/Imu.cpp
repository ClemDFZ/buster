#include "Imu.h"

#include "MPU_handler.h"
#include "Simple_MPU6050.h"
#include "config.h"

#include <math.h>

static Simple_MPU6050 g_mpu;
static MPU_handler g_mpu_handler;
static bool g_imu_ok = false;
static int16_t g_last_gyro_z = 0;
static float g_imu_yaw_rad = 0.0f;
static float g_imu_yaw_rate = 0.0f;
static volatile float g_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
static volatile float g_gyro_f[3] = {0.0f, 0.0f, 0.0f};
static volatile float g_accel_f[3] = {0.0f, 0.0f, 0.0f};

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
  const float yaw_deg = getYawEulerDeg(quat);
  g_mpu_handler.update_measure(yaw_deg);
  g_imu_yaw_rad = -yaw_deg * (float)(M_PI / 180.0f);
  g_last_gyro_z = gyro[2];
  // Same DMP scale as mega_drive (raw counts into DriveFrame floats)
  const float scale_q = 1.0f / 1073741824.0f;  // 1/(1<<30)
  g_quat[0] = ((float)quat[0]) * scale_q;
  g_quat[1] = ((float)quat[1]) * scale_q;
  g_quat[2] = ((float)quat[2]) * scale_q;
  g_quat[3] = ((float)quat[3]) * scale_q;
  g_gyro_f[0] = (float)gyro[0];
  g_gyro_f[1] = (float)gyro[1];
  g_gyro_f[2] = (float)gyro[2];
  g_accel_f[0] = (float)accel[0];
  g_accel_f[1] = (float)accel[1];
  g_accel_f[2] = (float)accel[2];
}

namespace imu {

void begin() {
  g_mpu.begin();
  g_mpu.Set_DMP_Output_Rate_Hz(cfg::kDmpRateHz);
  g_mpu.SetAddress(MPU6050_DEFAULT_ADDRESS);
  g_mpu.CalibrateMPU();
  g_mpu.load_DMP_Image();
  g_mpu.on_FIFO(onMpuFifo);
  g_imu_ok = true;
}

void poll() {
  if (g_imu_ok) {
    (void)g_mpu.dmp_read_fifo();
  }
}

bool ok() { return g_imu_ok; }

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
