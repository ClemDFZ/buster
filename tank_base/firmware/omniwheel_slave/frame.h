#pragma once
#include <stdint.h>

#define DRIVE_FRAME_MAGIC 0xA5u
#define DRIVE_FRAME_VER 0x03u
#define DRIVE_FRAME_PAYLOAD_LEN 96u

typedef struct __attribute__((packed)) {
  uint8_t magic;
  uint8_t ver;
  uint16_t len;
  uint32_t seq;
  uint64_t t_us;
  float gyro[3];
  float accel[3];
  float quat[4];
  float wheel_omega[4];
  float v_x_enc;
  float v_y_enc;
  float omega_z_enc;
  float odom_x;
  float odom_y;
  float yaw_rad;
  float reserved;
  uint16_t crc16;
} DriveFrame;

#ifdef __cplusplus
static_assert(sizeof(DriveFrame) == 102, "DriveFrame size");
#endif
