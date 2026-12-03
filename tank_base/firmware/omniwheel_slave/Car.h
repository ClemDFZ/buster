#ifndef CAR_H
#define CAR_H

#include "Motor.h"

#include <Arduino.h>
#include <stdint.h>

enum YawSource : uint8_t { YAW_ODO = 0, YAW_IMU = 1 };

struct PiAxis {
  float kp = 0.0f;
  float ki = 0.0f;
  float imax = 5.0f;
  float sum = 0.0f;
  float out = 0.0f;
};

/** Moteurs, cinématique et PI de corps. Même place que rc_control/Car. */
class Car {
public:
  Car();

  static float clampUnit(float v);

  void tachy_front_left();
  void tachy_front_right();
  void tachy_rear_left();
  void tachy_rear_right();

  void attachEncoders();
  void stopHardware();
  void zeroMotion();

  void set_car_setpoints(float x, float y, float yaw);
  void nudgeOuterLoop();
  float cmdX();
  float cmdY();
  float cmdYaw();

  void setLimits(float vMax_m_s, float yawRateMax_rad_s);
  void setGeometry(float radius_m, float halfB_m);
  float wheelRadiusM();
  float halfBM();
  float vMaxMps();
  float yawRateMax();

  void setYawSource(YawSource src);
  YawSource yawSource();

  void setPi(uint8_t axis, float kp, float ki, float imax);
  const PiAxis& piVx();
  const PiAxis& piVy();
  const PiAxis& piYaw();

  void setMotorGains(int index, float kp, float ki, float kd);

  void setLastCommandMs(unsigned long ms);
  void stampCommand(unsigned long ms);
  void markCommandStale(unsigned long ms);
  unsigned long lastCommandMs();

  void armClock(unsigned long us);
  bool takeSample(unsigned long us);
  bool applyCommandTimeout(unsigned long now, bool remote);

  void update_tachy();
  void forward_kinematics();
  void update_velocity_PID();
  void inverse_kinematics();
  void update_motor_PID();
  void update_motors_command();
  void controlStep();

  float vxMeas();
  float vyMeas();
  float omegaOdo();
  float targetOmega(int index);
  float wheelOmega(int index);
  float odomX();
  float odomY();
  float odomYaw();

private:
  void resetOuterPi();
  void integrateOdom();
  void set_motor_speed(float w_fl, float w_fr, float w_rl, float w_rr);
  void normalizeWheelOmegas(float omegaLim);

  Motor _FrontLeft_motor;
  Motor _FrontRight_motor;
  Motor _RearLeft_motor;
  Motor _RearRight_motor;
  Motor* _motors_list[4];

  float _cmdX = 0.0f;
  float _cmdY = 0.0f;
  float _cmdYaw = 0.0f;
  uint8_t _outerDivider = 0;
  unsigned long _lastSampleUs = 0;
  unsigned long _lastOdomUs = 0;
  unsigned long _lastCommandMs = 0;
  bool _timeoutActive = false;
  bool _skipInverse = false;

  float _wheelRadius_m;
  float _halfB_m;
  float _vMax_m_s;
  float _yawRateMax_rad_s;

  PiAxis _piVx;
  PiAxis _piVy;
  PiAxis _piYaw;
  YawSource _yawSrc = YAW_IMU;

  float _Vx_odo = 0.0f;
  float _Vy_odo = 0.0f;
  float _omegaZ_odo = 0.0f;
  float _Vx_corrected = 0.0f;
  float _Vy_corrected = 0.0f;
  float _omegaZ_corrected = 0.0f;
  float _odom_x = 0.0f;
  float _odom_y = 0.0f;
  float _odom_yaw = 0.0f;

  float _tgt_fl = 0.0f;
  float _tgt_fr = 0.0f;
  float _tgt_rl = 0.0f;
  float _tgt_rr = 0.0f;
};

extern Car car;

#endif  // CAR_H
