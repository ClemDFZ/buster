/**
 * Omniwheel slave (Arduino Mega): cascaded control
 * - Inner: 4x Motor PID + feedforward @ 100 Hz (same logic as JGA_PID Motor class)
 * - Outer: body PI (vx, vy, yaw rate) @ 10 Hz
 * - Serial 115200: VEL, STOP, STATUS, DEBUG, PI, YAW_SRC, LIMITS, GEOM, TEL, BIN, MOTPID
 * - MPU6050 DMP (Simple_MPU6050): yaw angle + yaw rate estimate vs wheel odometry
 * - BIN:ms → DriveFrame v3 COBS telemetry (pose Mega: vx/vy roues + yaw DMP)
 * - TEL:ms → ASCII OMNI CSV
 */
#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>
#include <string.h>
#include <stddef.h>
#include <PinChangeInterrupt.h>
#include "Motor.h"
#include "Simple_MPU6050.h"
#include "MPU_handler.h"
#include "frame.h"
#include "cobs.h"
#include "crc16.h"

#define MPU6050_ADDRESS_AD0_LOW 0x68
#define MPU6050_ADDRESS_AD0_HIGH 0x69
#define MPU6050_DEFAULT_ADDRESS MPU6050_ADDRESS_AD0_LOW

// --- H-bridge PWM (same as legacy) ------------------------------------------
static const int FL_A = 10;
static const int FL_B = 11;
static const int FR_A = 46;
static const int FR_B = 44;
static const int RL_A = 6;
static const int RL_B = 5;
static const int RR_A = 7;
static const int RR_B = 9;

// --- Encoders (JGA_PID / banc) ----------------------------------------------
static const int FL_ENC_A = 52;
static const int FL_ENC_B = 53;
static const int FR_ENC_A = 50;
static const int FR_ENC_B = 51;
static const int RL_ENC_A = 64;
static const int RL_ENC_B = 65;
static const int RR_ENC_A = 62;
static const int RR_ENC_B = 63;

static Motor m_fl(FL_A, FL_B, FL_ENC_A, FL_ENC_B, 1);
static Motor m_fr(FR_A, FR_B, FR_ENC_A, FR_ENC_B, -1);
static Motor m_rl(RL_A, RL_B, RL_ENC_A, RL_ENC_B, 1);
static Motor m_rr(RR_A, RR_B, RR_ENC_A, RR_ENC_B, -1);
static Motor* motors[4] = {&m_fl, &m_fr, &m_rl, &m_rr};

static void isrFl() { m_fl.increase_tachy(); }
static void isrFr() { m_fr.increase_tachy(); }
static void isrRl() { m_rl.increase_tachy(); }
static void isrRr() { m_rr.increase_tachy(); }
static void isrFlB() { m_fl.increase_tachy(); }
static void isrFrB() { m_fr.increase_tachy(); }
static void isrRlB() { m_rl.increase_tachy(); }
static void isrRrB() { m_rr.increase_tachy(); }

// --- LCD --------------------------------------------------------------------
static const uint8_t LCD_I2C_ADDR = 0x27;
static const uint8_t LCD_COLS = 16;
static const uint8_t LCD_ROWS = 2;
LiquidCrystal_I2C lcd(LCD_I2C_ADDR, LCD_COLS, LCD_ROWS);

// --- Timing -----------------------------------------------------------------
static const unsigned long SAMPLING_PERIOD_US = 10000UL;
static unsigned long g_lastSampleUs = 0;
static uint8_t g_outerDivider = 0;

// --- Serial / command state -------------------------------------------------
static char lineBuf[120];
static uint8_t lineLen = 0;
static unsigned long lastCommandMs = 0;
static const unsigned long COMMAND_TIMEOUT_MS = 300;
static bool timeoutActive = false;
static bool debugMode = false;

static float cmdX = 0.0f;
static float cmdY = 0.0f;
static float cmdYaw = 0.0f;

// --- Geometry & limits (SI: m, rad/s) — aligned with sim / mega_drive -------
static float g_wheelRadius_m = 0.0485f;
static float g_halfB_m = 0.21f;
static float g_vMax_m_s = 0.40f;
static float g_yawRateMax_rad_s = 1.5f;

// --- Outer PI --------------------------------------------------------------
enum YawSource : uint8_t { YAW_ODO = 0, YAW_IMU = 1 };

struct PiAxis {
  float kp = 0.0f;
  float ki = 0.0f;
  float imax = 5.0f;
  float sum = 0.0f;
  float out = 0.0f;
};

static PiAxis g_piVx;
static PiAxis g_piVy;
static PiAxis g_piYaw;
static YawSource g_yawSrc = YAW_IMU;

// Measured / estimated (for telemetry & PI)
static float g_vx_meas = 0.0f;
static float g_vy_meas = 0.0f;
static float g_omega_odo = 0.0f;
static float g_imu_yaw_rad = 0.0f;
static float g_imu_yaw_rate = 0.0f;
static float g_odom_x = 0.0f;
static float g_odom_y = 0.0f;
static float g_odom_yaw = 0.0f;
static const float kOdomDt = 1.0e-6f * (float)SAMPLING_PERIOD_US;
static bool g_imu_ok = false;
static int16_t g_last_gyro_z = 0;
static volatile float g_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
static volatile float g_gyro_f[3] = {0.0f, 0.0f, 0.0f};
static volatile float g_accel_f[3] = {0.0f, 0.0f, 0.0f};

// Wheel omega targets (rad/s) after outer loop
static float g_tgt_fl = 0.0f;
static float g_tgt_fr = 0.0f;
static float g_tgt_rl = 0.0f;
static float g_tgt_rr = 0.0f;

// Telemetry: ASCII OMNI (TEL) and/or binary DriveFrame v3 COBS (BIN)
static uint16_t g_telPeriodMs = 0;
static unsigned long g_lastTelMs = 0;
static uint16_t g_binPeriodMs = 20;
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

// MPU global (callback needs instance) — same init/callback pattern as rc_control.ino
Simple_MPU6050 g_mpu;
MPU_handler g_mpu_handler;

enum RobotState : uint8_t { STATE_BOOTING = 0, STATE_SERIAL_OK = 1, STATE_RUNNING = 2 };
static RobotState robotState = STATE_BOOTING;
static unsigned long serialOkSinceMs = 0;
static unsigned long lastLcdUpdateMs = 0;
static const unsigned long LCD_UPDATE_PERIOD_MS = 120;
static const unsigned long SERIAL_OK_DISPLAY_MS = 1200;

// --- Helpers ----------------------------------------------------------------
static const char* robotStateStr(uint8_t s) {
  if (s == (uint8_t)STATE_BOOTING) {
    return "Booting";
  }
  if (s == (uint8_t)STATE_SERIAL_OK) {
    return "Serial ok";
  }
  return "Running";
}

static bool streqi(const char* a, const char* b) {
  while (*a != '\0' && *b != '\0') {
    char ca = *a;
    char cb = *b;
    if (ca >= 'A' && ca <= 'Z') {
      ca = (char)(ca - 'A' + 'a');
    }
    if (cb >= 'A' && cb <= 'Z') {
      cb = (char)(cb - 'A' + 'a');
    }
    if (ca != cb) {
      return false;
    }
    a++;
    b++;
  }
  return *a == *b;
}

static float clampUnit(float v) {
  if (v > 1.0f) {
    return 1.0f;
  }
  if (v < -1.0f) {
    return -1.0f;
  }
  return v;
}

static void resetOuterPi() {
  g_piVx.sum = g_piVx.out = 0.0f;
  g_piVy.sum = g_piVy.out = 0.0f;
  g_piYaw.sum = g_piYaw.out = 0.0f;
}

static void stopAllMotorsHW() {
  for (int i = 0; i < 4; i++) {
    motors[i]->sendPWM(0);
    motors[i]->setSpeed(0.0f);
  }
}

static void forwardKinematics(float w_fl, float w_fr, float w_rl, float w_rr,
                             float R, float Lb,
                             float* vx, float* vy, float* omega) {
  const float v_fl = R * w_fl;
  const float v_fr = R * w_fr;
  const float v_rl = R * w_rl;
  const float v_rr = R * w_rr;
  *vx = (v_fl + v_fr + v_rl + v_rr) * 0.25f;
  *vy = (-v_fl + v_fr + v_rl - v_rr) * 0.25f;
  *omega = (-v_fl - v_fr + v_rl + v_rr) / (4.0f * Lb);
}

/** Pose world: vx/vy body (FK) tournés par yaw DMP (même atan2 que mega_bridge). dt = 10 ms nominal. */
static void integrateOdom() {
  float qw, qx, qy, qz;
  noInterrupts();
  qw = g_quat[0];
  qx = g_quat[1];
  qy = g_quat[2];
  qz = g_quat[3];
  interrupts();
  g_odom_yaw = atan2f(2.0f * (qw * qz + qx * qy), 1.0f - 2.0f * (qy * qy + qz * qz));
  const float c = cosf(g_odom_yaw);
  const float s = sinf(g_odom_yaw);
  g_odom_x += (g_vx_meas * c - g_vy_meas * s) * kOdomDt;
  g_odom_y += (g_vx_meas * s + g_vy_meas * c) * kOdomDt;
}

static void inverseKinematics(float vx, float vy, float omega, float R, float Lb,
                              float* w_fl, float* w_fr, float* w_rl, float* w_rr) {
  const float v_fl = vx - vy - Lb * omega;
  const float v_fr = vx + vy + Lb * omega;
  const float v_rl = vx + vy - Lb * omega;
  const float v_rr = vx - vy + Lb * omega;
  *w_fl = v_fl / R;
  *w_fr = v_fr / R;
  *w_rl = v_rl / R;
  *w_rr = v_rr / R;
}

static void normalizeWheelOmegas(float* w_fl, float* w_fr, float* w_rl, float* w_rr, float omegaLim) {
  float m = fabsf(*w_fl);
  if (fabsf(*w_fr) > m) {
    m = fabsf(*w_fr);
  }
  if (fabsf(*w_rl) > m) {
    m = fabsf(*w_rl);
  }
  if (fabsf(*w_rr) > m) {
    m = fabsf(*w_rr);
  }
  if (m > omegaLim && m > 1e-6f) {
    const float s = omegaLim / m;
    *w_fl *= s;
    *w_fr *= s;
    *w_rl *= s;
    *w_rr *= s;
  }
}

static void updateOuterPiAndTargets() {
  if (fabsf(cmdX) < 1e-5f && fabsf(cmdY) < 1e-5f && fabsf(cmdYaw) < 1e-5f) {
    resetOuterPi();
    g_tgt_fl = g_tgt_fr = g_tgt_rl = g_tgt_rr = 0.0f;
    m_fl.setSpeed(0.0f);
    m_fr.setSpeed(0.0f);
    m_rl.setSpeed(0.0f);
    m_rr.setSpeed(0.0f);
    return;
  }

  const float dt = 0.1f;
  const float vx_sp = cmdX * g_vMax_m_s;
  const float vy_sp = cmdY * g_vMax_m_s;
  const float omega_sp = cmdYaw * g_yawRateMax_rad_s;

  // IMU yaw rate: same pipeline as rc_control (MPU_handler + Car.cpp sign)
  float imu_omega_z = 0.0f;
  if (g_imu_ok) {
    imu_omega_z = -g_mpu_handler.get_averaged_speed();
    g_imu_yaw_rate = imu_omega_z;
  }

  float omega_fb = g_omega_odo;
  if (g_yawSrc == YAW_IMU && g_imu_ok) {
    omega_fb = imu_omega_z;
  }

  const float evx = vx_sp - g_vx_meas;
  const float evy = vy_sp - g_vy_meas;
  const float eyaw = omega_sp - omega_fb;

  auto stepPi = [&](PiAxis& p, float e) {
    p.sum += e * dt;
    p.sum = constrain(p.sum, -p.imax, p.imax);
    p.out = p.kp * e + p.ki * p.sum;
  };

  stepPi(g_piVx, evx);
  stepPi(g_piVy, evy);
  stepPi(g_piYaw, eyaw);

  float vx_cmd = vx_sp + g_piVx.out;
  float vy_cmd = vy_sp + g_piVy.out;
  float omega_cmd = omega_sp + g_piYaw.out;

  const float omegaLim = (g_vMax_m_s + g_halfB_m * g_yawRateMax_rad_s) / g_wheelRadius_m * 1.25f;

  inverseKinematics(vx_cmd, vy_cmd, omega_cmd, g_wheelRadius_m, g_halfB_m, &g_tgt_fl, &g_tgt_fr,
                      &g_tgt_rl, &g_tgt_rr);
  normalizeWheelOmegas(&g_tgt_fl, &g_tgt_fr, &g_tgt_rl, &g_tgt_rr, omegaLim);

  m_fl.setSpeed(g_tgt_fl);
  m_fr.setSpeed(g_tgt_fr);
  m_rl.setSpeed(g_tgt_rl);
  m_rr.setSpeed(g_tgt_rr);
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

// --- LCD --------------------------------------------------------------------
void writeLcdLinePadded(uint8_t row, const char* text) {
  lcd.setCursor(0, row);
  char out[LCD_COLS + 1];
  snprintf(out, sizeof(out), "%-16s", text);
  lcd.print(out);
}

void updateLcd(bool force) {
  const unsigned long now = millis();
  if (!force && (now - lastLcdUpdateMs) < LCD_UPDATE_PERIOD_MS) {
    return;
  }
  lastLcdUpdateMs = now;
  writeLcdLinePadded(0, robotStateStr((uint8_t)robotState));
  char sx[6];
  char sy[6];
  char sz[6];
  dtostrf(cmdX, 4, 1, sx);
  dtostrf(cmdY, 4, 1, sy);
  dtostrf(cmdYaw, 4, 1, sz);
  char line2[LCD_COLS + 1];
  snprintf(line2, sizeof(line2), "X%sY%sZ%s", sx, sy, sz);
  writeLcdLinePadded(1, line2);
}

void printStatus() {
  Serial.print(F("> status x="));
  Serial.print(cmdX, 3);
  Serial.print(F(" y="));
  Serial.print(cmdY, 3);
  Serial.print(F(" yaw="));
  Serial.print(cmdYaw, 3);
  Serial.print(F(" imu="));
  Serial.print(g_imu_ok ? "ok" : "no");
  Serial.print(F(" yawsrc="));
  Serial.print(g_yawSrc == YAW_IMU ? "IMU" : "ODO");
  Serial.print(F(" R="));
  Serial.print(g_wheelRadius_m, 3);
  Serial.print(F(" L="));
  Serial.print(g_halfB_m, 3);
  Serial.print(F(" vmax="));
  Serial.print(g_vMax_m_s, 2);
  Serial.print(F(" wmax="));
  Serial.print(g_yawRateMax_rad_s, 2);
  Serial.print(F(" PI_vx kp,ki,imax="));
  Serial.print(g_piVx.kp, 4);
  Serial.print(",");
  Serial.print(g_piVx.ki, 4);
  Serial.print(",");
  Serial.print(g_piVx.imax, 2);
  Serial.print(F(" age_ms="));
  Serial.println((unsigned long)(millis() - lastCommandMs));
}

void handleVel(float x, float y, float yaw) {
  cmdX = -clampUnit(x);
  cmdY = clampUnit(y);
  cmdYaw = clampUnit(yaw);
  g_outerDivider = 9;
  if (debugMode) {
    Serial.print(F("> dbg vel rx="));
    Serial.print(x, 3);
    Serial.print(F(" ry="));
    Serial.print(y, 3);
    Serial.print(F(" ryaw="));
    Serial.print(yaw, 3);
    Serial.print(F(" | cx="));
    Serial.print(cmdX, 3);
    Serial.print(F(" cy="));
    Serial.print(cmdY, 3);
    Serial.print(F(" cyaw="));
    Serial.println(cmdYaw, 3);
  }
  lastCommandMs = millis();
  timeoutActive = false;
}

bool parseVelCommand(const char* line, float* x, float* y, float* yaw) {
  if (strncmp(line, "VEL:", 4) != 0) {
    return false;
  }
  const char* payload = line + 4;
  const char* c1 = strchr(payload, ',');
  if (c1 == nullptr) {
    return false;
  }
  const char* c2 = strchr(c1 + 1, ',');
  if (c2 == nullptr) {
    return false;
  }
  if (strchr(c2 + 1, ',') != nullptr) {
    return false;
  }
  char sx[24];
  char sy[24];
  char syaw[24];
  const size_t lx = (size_t)(c1 - payload);
  const size_t ly = (size_t)(c2 - (c1 + 1));
  const size_t lyaw = strlen(c2 + 1);
  if (lx == 0 || ly == 0 || lyaw == 0 || lx >= sizeof(sx) || ly >= sizeof(sy) || lyaw >= sizeof(syaw)) {
    return false;
  }
  memcpy(sx, payload, lx);
  sx[lx] = '\0';
  memcpy(sy, c1 + 1, ly);
  sy[ly] = '\0';
  memcpy(syaw, c2 + 1, lyaw);
  syaw[lyaw] = '\0';
  *x = (float)atof(sx);
  *y = (float)atof(sy);
  *yaw = (float)atof(syaw);
  return true;
}

static int motorIndexFromName(const char* name) {
  if (!strncmp(name, "FL", 2)) {
    return 0;
  }
  if (!strncmp(name, "FR", 2)) {
    return 1;
  }
  if (!strncmp(name, "RL", 2)) {
    return 2;
  }
  if (!strncmp(name, "RR", 2)) {
    return 3;
  }
  return -1;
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

  const float vx_sp = cmdX * g_vMax_m_s;
  const float vy_sp = cmdY * g_vMax_m_s;
  const float omega_sp = cmdYaw * g_yawRateMax_rad_s;

  Serial.print(F("OMNI,"));
  Serial.print(now);
  Serial.print(',');
  Serial.print(cmdX, 4);
  Serial.print(',');
  Serial.print(cmdY, 4);
  Serial.print(',');
  Serial.print(cmdYaw, 4);
  Serial.print(',');
  Serial.print(vx_sp, 4);
  Serial.print(',');
  Serial.print(vy_sp, 4);
  Serial.print(',');
  Serial.print(omega_sp, 4);
  Serial.print(',');
  Serial.print(g_vx_meas, 4);
  Serial.print(',');
  Serial.print(g_vy_meas, 4);
  Serial.print(',');
  Serial.print(g_omega_odo, 4);
  Serial.print(',');
  Serial.print(g_imu_yaw_rate, 4);
  Serial.print(',');
  Serial.print(g_imu_yaw_rad, 4);
  Serial.print(',');
  Serial.print(g_yawSrc == YAW_IMU ? 1 : 0);
  Serial.print(',');
  Serial.print(g_imu_ok ? 1 : 0);
  Serial.print(',');
  Serial.print(g_tgt_fl, 4);
  Serial.print(',');
  Serial.print(g_tgt_fr, 4);
  Serial.print(',');
  Serial.print(g_tgt_rl, 4);
  Serial.print(',');
  Serial.print(g_tgt_rr, 4);
  Serial.print(',');
  Serial.print(m_fl.getRotationSpeed(), 4);
  Serial.print(',');
  Serial.print(m_fr.getRotationSpeed(), 4);
  Serial.print(',');
  Serial.print(m_rl.getRotationSpeed(), 4);
  Serial.print(',');
  Serial.print(m_rr.getRotationSpeed(), 4);
  Serial.print(',');
  Serial.print(g_piVx.out, 4);
  Serial.print(',');
  Serial.print(g_piVy.out, 4);
  Serial.print(',');
  Serial.print(g_piYaw.out, 4);
  Serial.print(',');
  Serial.print(g_last_gyro_z);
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

  noInterrupts();
  fr.gyro[0] = g_gyro_f[0];
  fr.gyro[1] = g_gyro_f[1];
  fr.gyro[2] = g_gyro_f[2];
  fr.accel[0] = g_accel_f[0];
  fr.accel[1] = g_accel_f[1];
  fr.accel[2] = g_accel_f[2];
  fr.quat[0] = g_quat[0];
  fr.quat[1] = g_quat[1];
  fr.quat[2] = g_quat[2];
  fr.quat[3] = g_quat[3];
  interrupts();

  fr.wheel_omega[0] = m_fl.getRotationSpeed();
  fr.wheel_omega[1] = m_fr.getRotationSpeed();
  fr.wheel_omega[2] = m_rl.getRotationSpeed();
  fr.wheel_omega[3] = m_rr.getRotationSpeed();
  fr.v_x_enc = g_vx_meas;
  fr.v_y_enc = g_vy_meas;
  fr.omega_z_enc = g_omega_odo;
  fr.odom_x = g_odom_x;
  fr.odom_y = g_odom_y;
  fr.yaw_rad = g_odom_yaw;
  fr.reserved = 0.0f;
  fr.crc16 = crc16_ccitt_false(reinterpret_cast<const uint8_t*>(&fr), offsetof(DriveFrame, crc16));

  uint8_t enc[192];
  const size_t n = cobs_encode(reinterpret_cast<const uint8_t*>(&fr), sizeof(fr), enc, sizeof(enc));
  if (n > 0) {
    Serial.write(enc, n);
    Serial.write((uint8_t)0);
  }
}

void parseLine(const char* line) {
  float x = 0.0f;
  float y = 0.0f;
  float yaw = 0.0f;

  if (strcmp(line, "STOP") == 0) {
    cmdX = cmdY = cmdYaw = 0.0f;
    g_outerDivider = 0;
    resetOuterPi();
    stopAllMotorsHW();
    lastCommandMs = millis();
    timeoutActive = false;
    Serial.println(F("> ok stop"));
    return;
  }

  if (strcmp(line, "STATUS") == 0) {
    printStatus();
    return;
  }

  if (strcmp(line, "DEBUG:ON") == 0 || strcmp(line, "DEBUG:1") == 0) {
    debugMode = true;
    Serial.println(F("> ok debug on"));
    return;
  }

  if (strcmp(line, "DEBUG:OFF") == 0 || strcmp(line, "DEBUG:0") == 0) {
    debugMode = false;
    Serial.println(F("> ok debug off"));
    return;
  }

  if (strncmp(line, "TEL:", 4) == 0) {
    int v = atoi(line + 4);
    g_telPeriodMs = (v < 0) ? 0 : (uint16_t)constrain(v, 0, 2000);
    Serial.print(F("> ok tel "));
    Serial.println(g_telPeriodMs);
    return;
  }

  if (strncmp(line, "BIN:", 4) == 0) {
    int v = atoi(line + 4);
    g_binPeriodMs = (v < 0) ? 0 : (uint16_t)constrain(v, 0, 2000);
    Serial.print(F("> ok bin "));
    Serial.println(g_binPeriodMs);
    return;
  }

  if (strncmp(line, "LIMITS:", 7) == 0) {
    const char* p = line + 7;
    const char* c1 = strchr(p, ',');
    if (!c1) {
      Serial.println(F("ERR:LIMITS"));
      return;
    }
    char b1[20], b2[20];
    size_t n1 = (size_t)(c1 - p);
    if (n1 >= sizeof(b1)) {
      Serial.println(F("ERR:LIMITS"));
      return;
    }
    memcpy(b1, p, n1);
    b1[n1] = '\0';
    strncpy(b2, c1 + 1, sizeof(b2) - 1);
    b2[sizeof(b2) - 1] = '\0';
    g_vMax_m_s = fabsf((float)atof(b1));
    g_yawRateMax_rad_s = fabsf((float)atof(b2));
    Serial.print(F("> ok limits vmax="));
    Serial.print(g_vMax_m_s, 3);
    Serial.print(F(" yawmax="));
    Serial.println(g_yawRateMax_rad_s, 3);
    return;
  }

  if (strncmp(line, "GEOM:", 5) == 0) {
    const char* p = line + 5;
    const char* c1 = strchr(p, ',');
    if (!c1) {
      Serial.println(F("ERR:GEOM"));
      return;
    }
    char b1[20], b2[20];
    size_t n1 = (size_t)(c1 - p);
    if (n1 >= sizeof(b1)) {
      Serial.println(F("ERR:GEOM"));
      return;
    }
    memcpy(b1, p, n1);
    b1[n1] = '\0';
    strncpy(b2, c1 + 1, sizeof(b2) - 1);
    b2[sizeof(b2) - 1] = '\0';
    g_wheelRadius_m = fabsf((float)atof(b1));
    g_halfB_m = fabsf((float)atof(b2));
    if (g_wheelRadius_m < 0.001f) {
      g_wheelRadius_m = 0.04f;
    }
    if (g_halfB_m < 0.001f) {
      g_halfB_m = 0.20f;
    }
    Serial.print(F("> ok geom R="));
    Serial.print(g_wheelRadius_m, 4);
    Serial.print(F(" L="));
    Serial.println(g_halfB_m, 4);
    return;
  }

  if (strncmp(line, "YAW_SRC:", 8) == 0) {
    const char* p = line + 8;
    if (streqi(p, "imu") || !strcmp(p, "1")) {
      g_yawSrc = YAW_IMU;
      Serial.println(F("> ok yawsrc IMU"));
    } else if (streqi(p, "odo") || !strcmp(p, "0")) {
      g_yawSrc = YAW_ODO;
      Serial.println(F("> ok yawsrc ODO"));
    } else {
      Serial.println(F("ERR:YAW_SRC"));
    }
    return;
  }

  if (strncmp(line, "PI:", 3) == 0) {
    const char* p = line + 3;
    const char* c0 = strchr(p, ',');
    if (!c0) {
      Serial.println(F("ERR:PI"));
      return;
    }
    char axis[8];
    size_t na = (size_t)(c0 - p);
    if (na >= sizeof(axis)) {
      Serial.println(F("ERR:PI"));
      return;
    }
    memcpy(axis, p, na);
    axis[na] = '\0';
    const char* c1 = strchr(c0 + 1, ',');
    const char* c2 = c1 ? strchr(c1 + 1, ',') : nullptr;
    if (!c1 || !c2) {
      Serial.println(F("ERR:PI"));
      return;
    }
    char b1[20], b2[20], b3[20];
    size_t n1 = (size_t)(c1 - (c0 + 1));
    size_t n2 = (size_t)(c2 - (c1 + 1));
    if (n1 >= sizeof(b1) || n2 >= sizeof(b2)) {
      Serial.println(F("ERR:PI"));
      return;
    }
    memcpy(b1, c0 + 1, n1);
    b1[n1] = '\0';
    memcpy(b2, c1 + 1, n2);
    b2[n2] = '\0';
    strncpy(b3, c2 + 1, sizeof(b3) - 1);
    b3[sizeof(b3) - 1] = '\0';
    float kp = (float)atof(b1);
    float ki = (float)atof(b2);
    float imax = (float)atof(b3);
    PiAxis* target = nullptr;
    if (streqi(axis, "vx")) {
      target = &g_piVx;
    } else if (streqi(axis, "vy")) {
      target = &g_piVy;
    } else if (streqi(axis, "yaw")) {
      target = &g_piYaw;
    }
    if (!target) {
      Serial.println(F("ERR:PI axis"));
      return;
    }
    target->kp = kp;
    target->ki = ki;
    target->imax = imax;
    target->sum = 0.0f;
    Serial.print(F("> ok pi "));
    Serial.print(axis);
    Serial.print(' ');
    Serial.print(kp, 4);
    Serial.print(' ');
    Serial.print(ki, 4);
    Serial.print(' ');
    Serial.println(imax, 4);
    return;
  }

  if (strncmp(line, "MOTPID:", 7) == 0) {
    const char* p = line + 7;
    const char* c0 = strchr(p, ',');
    if (!c0) {
      Serial.println(F("ERR:MOTPID"));
      return;
    }
    char name[8];
    size_t nn = (size_t)(c0 - p);
    if (nn >= sizeof(name)) {
      Serial.println(F("ERR:MOTPID"));
      return;
    }
    memcpy(name, p, nn);
    name[nn] = '\0';
    int idx = motorIndexFromName(name);
    if (idx < 0) {
      Serial.println(F("ERR:MOTPID name"));
      return;
    }
    const char* c1 = strchr(c0 + 1, ',');
    const char* c2 = c1 ? strchr(c1 + 1, ',') : nullptr;
    if (!c1 || !c2) {
      Serial.println(F("ERR:MOTPID"));
      return;
    }
    char b1[20], b2[20], b3[20];
    size_t n1 = (size_t)(c1 - (c0 + 1));
    size_t n2 = (size_t)(c2 - (c1 + 1));
    if (n1 >= sizeof(b1) || n2 >= sizeof(b2)) {
      Serial.println(F("ERR:MOTPID"));
      return;
    }
    memcpy(b1, c0 + 1, n1);
    b1[n1] = '\0';
    memcpy(b2, c1 + 1, n2);
    b2[n2] = '\0';
    strncpy(b3, c2 + 1, sizeof(b3) - 1);
    b3[sizeof(b3) - 1] = '\0';
    motors[idx]->set_Kp((float)atof(b1));
    motors[idx]->set_Ki((float)atof(b2));
    motors[idx]->set_Kd((float)atof(b3));
    Serial.print(F("> ok motpid "));
    Serial.print(name);
    Serial.print(' ');
    Serial.print(b1);
    Serial.print(' ');
    Serial.print(b2);
    Serial.print(' ');
    Serial.println(b3);
    return;
  }

  if (parseVelCommand(line, &x, &y, &yaw)) {
    handleVel(x, y, yaw);
    return;
  }

  Serial.print(F("> err "));
  Serial.println(line);
}

void pollSerial() {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        parseLine(lineBuf);
        lineLen = 0;
      }
      continue;
    }
    if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;
      Serial.println(F("> err line too long"));
    }
  }
}

void setup() {
  Wire.begin();
  lcd.init();
  lcd.backlight();
  updateLcd(true);

  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(FL_ENC_A), isrFl, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(FL_ENC_B), isrFlB, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(FR_ENC_A), isrFr, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(FR_ENC_B), isrFrB, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(RL_ENC_A), isrRl, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(RL_ENC_B), isrRlB, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(RR_ENC_A), isrRr, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(RR_ENC_B), isrRrB, CHANGE);

  stopAllMotorsHW();

  Serial.begin(115200);
  delay(200);
  robotState = STATE_SERIAL_OK;
  serialOkSinceMs = millis();
  lastCommandMs = millis();
  g_lastSampleUs = micros();
  g_lastTelMs = millis();
  g_lastBinMs = millis();

  Serial.println(F("> OMNIWHEEL_SLAVE_READY"));
  Serial.println(
      F("> VEL:x,y,yaw | STOP | STATUS | DEBUG:ON/OFF | TEL:ms | BIN:ms | LIMITS:vmax_m_s,yawrate_rad_s | GEOM:R_m,L_m"));
  Serial.println(F("> PI:VX|VY|YAW,kp,ki,imax | YAW_SRC:IMU|ODO | MOTPID:FL|FR|RL|RR,kp,ki,kd"));
  Serial.println(F("> BIN:ms DriveFrame v3 COBS (default 20); TEL:ms ASCII OMNI (default 0)"));
  Serial.println(F("> IMU: same CalibrateMPU+load_DMP as rc_control; INT pin -> dmp_read_fifo() in loop"));

  lcd.clear();
  lcd.setCursor(2, 0);
  lcd.print(F("Calibrating"));
  lcd.setCursor(5, 1);
  lcd.print(F("IMU"));

  // --- MPU6050 DMP — same sequence as rc_control.ino setup -----------------
  g_mpu.begin();
  g_mpu.Set_DMP_Output_Rate_Hz(100);
  g_mpu.SetAddress(MPU6050_DEFAULT_ADDRESS);
  g_mpu.CalibrateMPU();
  g_mpu.load_DMP_Image();
  g_mpu.on_FIFO(onMpuFifo);

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(F("Running"));
  g_imu_ok = true;

  updateLcd(true);
}

void loop() {
  pollSerial();
  if (g_imu_ok) {
    (void)g_mpu.dmp_read_fifo();
  }

  const unsigned long mnow = millis();
  updateLcd(false);

  if (robotState == STATE_SERIAL_OK && (mnow - serialOkSinceMs) > SERIAL_OK_DISPLAY_MS) {
    robotState = STATE_RUNNING;
    updateLcd(true);
  }

  if ((mnow - lastCommandMs) > COMMAND_TIMEOUT_MS) {
    if (!timeoutActive) {
      timeoutActive = true;
      cmdX = cmdY = cmdYaw = 0.0f;
      g_outerDivider = 0;
      resetOuterPi();
      stopAllMotorsHW();
      Serial.println(F("> timeout stop"));
      updateLcd(true);
    }
  }

  unsigned long us = micros();
  if (us - g_lastSampleUs < SAMPLING_PERIOD_US) {
    printTelemetryLine();
    printBinaryFrame();
    return;
  }
  g_lastSampleUs += SAMPLING_PERIOD_US;

  for (int i = 0; i < 4; i++) {
    motors[i]->update_rotation_speed();
  }

  const float w_fl = m_fl.getRotationSpeed();
  const float w_fr = m_fr.getRotationSpeed();
  const float w_rl = m_rl.getRotationSpeed();
  const float w_rr = m_rr.getRotationSpeed();
  forwardKinematics(w_fl, w_fr, w_rl, w_rr, g_wheelRadius_m, g_halfB_m, &g_vx_meas, &g_vy_meas, &g_omega_odo);
  integrateOdom();

  g_outerDivider++;
  if (g_outerDivider >= 10) {
    g_outerDivider = 0;
    updateOuterPiAndTargets();
  }

  for (int i = 0; i < 4; i++) {
    motors[i]->PID_controller();
    motors[i]->send_PID_input();
  }

  printTelemetryLine();
  printBinaryFrame();
}
