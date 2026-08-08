/**
 * Omniwheel slave (Arduino Mega): cascaded control
 * - Inner: 4x Motor PID + feedforward @ 100 Hz (same logic as JGA_PID Motor class)
 * - Outer: body PI (vx, vy, yaw rate) @ 10 Hz
 * - Serial 115200: VEL, STOP, STATUS, DEBUG, PI, YAW_SRC, LIMITS, GEOM, TEL, BIN, MOTPID
 * - CRSF Serial1: défaut slave. Remote seulement si lien RF (LQ>0) et CH6 haut.
 * - MPU6050 DMP (Simple_MPU6050): yaw angle + yaw rate estimate vs wheel odometry
 * - BIN:ms → DriveFrame v3 COBS telemetry (pose Mega: vx/vy roues + yaw DMP), dans les deux modes
 * - TEL:ms → ASCII OMNI CSV
 *
 * setup/loop only. The cycle is robot::update() in Robot.cpp
 * (RcLink, Console, Imu, Display, Car, Telemetry).
 */
#include "Robot.h"

void setup() { robot::begin(); }

void loop() { robot::update(); }
