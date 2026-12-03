#include "Car.h"

#include "Imu.h"
#include "config.h"

#include <PinChangeInterrupt.h>
#include <math.h>

static const float kOdomMaxDtS = 0.2f;
static const float kCmdDeadband = 1e-5f;
static const float kOmegaHeadroom = 1.25f;

static void isrFl() { car.tachy_front_left(); }
static void isrFr() { car.tachy_front_right(); }
static void isrRl() { car.tachy_rear_left(); }
static void isrRr() { car.tachy_rear_right(); }

static void stepPi(PiAxis& p, float e, float dt) {
  p.sum += e * dt;
  p.sum = constrain(p.sum, -p.imax, p.imax);
  p.out = p.kp * e + p.ki * p.sum;
}

Car car;

Car::Car()
    : _FrontLeft_motor(cfg::FL_A, cfg::FL_B, cfg::FL_ENC_A, cfg::FL_ENC_B, 1),
      _FrontRight_motor(cfg::FR_A, cfg::FR_B, cfg::FR_ENC_A, cfg::FR_ENC_B, -1),
      _RearLeft_motor(cfg::RL_A, cfg::RL_B, cfg::RL_ENC_A, cfg::RL_ENC_B, 1),
      _RearRight_motor(cfg::RR_A, cfg::RR_B, cfg::RR_ENC_A, cfg::RR_ENC_B, -1),
      _wheelRadius_m(cfg::kWheelRadiusM),
      _halfB_m(cfg::kHalfBM),
      _vMax_m_s(cfg::kVMaxMps),
      _yawRateMax_rad_s(cfg::kYawRateMaxRadS) {
  _motors_list[0] = &_FrontLeft_motor;
  _motors_list[1] = &_FrontRight_motor;
  _motors_list[2] = &_RearLeft_motor;
  _motors_list[3] = &_RearRight_motor;
}

float Car::clampUnit(float v) {
  if (v > 1.0f) {
    return 1.0f;
  }
  if (v < -1.0f) {
    return -1.0f;
  }
  return v;
}

void Car::tachy_front_left() { _FrontLeft_motor.increase_tachy(); }
void Car::tachy_front_right() { _FrontRight_motor.increase_tachy(); }
void Car::tachy_rear_left() { _RearLeft_motor.increase_tachy(); }
void Car::tachy_rear_right() { _RearRight_motor.increase_tachy(); }

void Car::attachEncoders() {
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(cfg::FL_ENC_A), isrFl, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(cfg::FL_ENC_B), isrFl, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(cfg::FR_ENC_A), isrFr, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(cfg::FR_ENC_B), isrFr, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(cfg::RL_ENC_A), isrRl, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(cfg::RL_ENC_B), isrRl, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(cfg::RR_ENC_A), isrRr, CHANGE);
  attachPinChangeInterrupt(digitalPinToPinChangeInterrupt(cfg::RR_ENC_B), isrRr, CHANGE);
}

void Car::stopHardware() {
  for (int i = 0; i < 4; i++) {
    _motors_list[i]->sendPWM(0);
    _motors_list[i]->setSpeed(0.0f);
  }
}

void Car::resetOuterPi() {
  _piVx.sum = _piVx.out = 0.0f;
  _piVy.sum = _piVy.out = 0.0f;
  _piYaw.sum = _piYaw.out = 0.0f;
}

void Car::zeroMotion() {
  _cmdX = _cmdY = _cmdYaw = 0.0f;
  _outerDivider = 0;
  resetOuterPi();
  stopHardware();
}

void Car::set_car_setpoints(float x, float y, float yaw) {
  _cmdX = x;
  _cmdY = y;
  _cmdYaw = yaw;
}

void Car::nudgeOuterLoop() { _outerDivider = (uint8_t)(cfg::kOuterDividerPeriod - 1); }

float Car::cmdX() { return _cmdX; }
float Car::cmdY() { return _cmdY; }
float Car::cmdYaw() { return _cmdYaw; }

void Car::setLimits(float vMax_m_s, float yawRateMax_rad_s) {
  _vMax_m_s = fabsf(vMax_m_s);
  _yawRateMax_rad_s = fabsf(yawRateMax_rad_s);
}

void Car::setGeometry(float radius_m, float halfB_m) {
  _wheelRadius_m = fabsf(radius_m);
  _halfB_m = fabsf(halfB_m);
  if (_wheelRadius_m < cfg::kGeomMinM) {
    _wheelRadius_m = cfg::kGeomRadiusFallbackM;
  }
  if (_halfB_m < cfg::kGeomMinM) {
    _halfB_m = cfg::kGeomHalfBFallbackM;
  }
}

float Car::wheelRadiusM() { return _wheelRadius_m; }
float Car::halfBM() { return _halfB_m; }
float Car::vMaxMps() { return _vMax_m_s; }
float Car::yawRateMax() { return _yawRateMax_rad_s; }

void Car::setYawSource(YawSource src) { _yawSrc = src; }
YawSource Car::yawSource() { return _yawSrc; }

void Car::setPi(uint8_t axis, float kp, float ki, float imax) {
  PiAxis* target = nullptr;
  if (axis == 0) {
    target = &_piVx;
  } else if (axis == 1) {
    target = &_piVy;
  } else if (axis == 2) {
    target = &_piYaw;
  } else {
    return;
  }
  target->kp = kp;
  target->ki = ki;
  target->imax = imax;
  target->sum = 0.0f;
}

const PiAxis& Car::piVx() { return _piVx; }
const PiAxis& Car::piVy() { return _piVy; }
const PiAxis& Car::piYaw() { return _piYaw; }

void Car::setMotorGains(int index, float kp, float ki, float kd) {
  if (index < 0 || index > 3) {
    return;
  }
  _motors_list[index]->set_Kp(kp);
  _motors_list[index]->set_Ki(ki);
  _motors_list[index]->set_Kd(kd);
}

void Car::setLastCommandMs(unsigned long ms) { _lastCommandMs = ms; }

void Car::stampCommand(unsigned long ms) {
  _lastCommandMs = ms;
  _timeoutActive = false;
}

void Car::markCommandStale(unsigned long ms) {
  _lastCommandMs = ms;
  _timeoutActive = true;
}

unsigned long Car::lastCommandMs() { return _lastCommandMs; }

void Car::armClock(unsigned long us) { _lastSampleUs = us; }

bool Car::takeSample(unsigned long us) {
  if (us - _lastSampleUs < cfg::kSamplingPeriodUs) {
    return false;
  }
  _lastSampleUs += cfg::kSamplingPeriodUs;
  return true;
}

bool Car::applyCommandTimeout(unsigned long now, bool remote) {
  if (remote || (now - _lastCommandMs) <= cfg::kCommandTimeoutMs || _timeoutActive) {
    return false;
  }
  _timeoutActive = true;
  _cmdX = _cmdY = _cmdYaw = 0.0f;
  _outerDivider = 0;
  resetOuterPi();
  stopHardware();
  return true;
}

void Car::update_tachy() {
  for (int i = 0; i < 4; i++) {
    _motors_list[i]->update_rotation_speed();
  }
}

void Car::forward_kinematics() {
  const float w_fl = _FrontLeft_motor.getRotationSpeed();
  const float w_fr = _FrontRight_motor.getRotationSpeed();
  const float w_rl = _RearLeft_motor.getRotationSpeed();
  const float w_rr = _RearRight_motor.getRotationSpeed();
  const float v_fl = _wheelRadius_m * w_fl;
  const float v_fr = _wheelRadius_m * w_fr;
  const float v_rl = _wheelRadius_m * w_rl;
  const float v_rr = _wheelRadius_m * w_rr;
  _Vx_odo = (v_fl + v_fr + v_rl + v_rr) * 0.25f;
  _Vy_odo = (-v_fl + v_fr + v_rl - v_rr) * 0.25f;
  _omegaZ_odo = (-v_fl + v_fr - v_rl + v_rr) / (4.0f * _halfB_m);
}

/** Pose world: vx/vy body (FK) tournés par yaw DMP (même atan2 que mega_bridge). dt mesuré : la boucle tourne sous 100 Hz. */
void Car::integrateOdom() {
  const unsigned long now = micros();
  float dt = 1.0e-6f * (float)(now - _lastOdomUs);
  _lastOdomUs = now;
  if (dt > kOdomMaxDtS) {
    dt = kOdomMaxDtS;
  }
  float q[4];
  imu::copyQuat(q);
  const float qw = q[0];
  const float qx = q[1];
  const float qy = q[2];
  const float qz = q[3];
  _odom_yaw = atan2f(2.0f * (qw * qz + qx * qy), 1.0f - 2.0f * (qy * qy + qz * qz));
  const float c = cosf(_odom_yaw);
  const float s = sinf(_odom_yaw);
  _odom_x += (_Vx_odo * c - _Vy_odo * s) * dt;
  _odom_y += (_Vx_odo * s + _Vy_odo * c) * dt;
}

void Car::set_motor_speed(float w_fl, float w_fr, float w_rl, float w_rr) {
  _FrontLeft_motor.setSpeed(w_fl);
  _FrontRight_motor.setSpeed(w_fr);
  _RearLeft_motor.setSpeed(w_rl);
  _RearRight_motor.setSpeed(w_rr);
}

void Car::normalizeWheelOmegas(float omegaLim) {
  float m = fabsf(_tgt_fl);
  if (fabsf(_tgt_fr) > m) {
    m = fabsf(_tgt_fr);
  }
  if (fabsf(_tgt_rl) > m) {
    m = fabsf(_tgt_rl);
  }
  if (fabsf(_tgt_rr) > m) {
    m = fabsf(_tgt_rr);
  }
  if (m > omegaLim && m > 1e-6f) {
    const float s = omegaLim / m;
    _tgt_fl *= s;
    _tgt_fr *= s;
    _tgt_rl *= s;
    _tgt_rr *= s;
  }
}

void Car::update_velocity_PID() {
  if (fabsf(_cmdX) < kCmdDeadband && fabsf(_cmdY) < kCmdDeadband && fabsf(_cmdYaw) < kCmdDeadband) {
    resetOuterPi();
    _tgt_fl = _tgt_fr = _tgt_rl = _tgt_rr = 0.0f;
    _Vx_corrected = _Vy_corrected = _omegaZ_corrected = 0.0f;
    set_motor_speed(0.0f, 0.0f, 0.0f, 0.0f);
    _skipInverse = true;
    return;
  }
  _skipInverse = false;

  const float dt = cfg::kOuterDtS;
  const float vx_sp = _cmdX * _vMax_m_s;
  const float vy_sp = _cmdY * _vMax_m_s;
  const float omega_sp = _cmdYaw * _yawRateMax_rad_s;

  // IMU yaw rate: same pipeline as rc_control (MPU_handler + Car.cpp sign)
  float imu_omega_z = 0.0f;
  if (imu::ok()) {
    imu_omega_z = imu::sampleAveragedRate();
  }

  float omega_fb = _omegaZ_odo;
  if (_yawSrc == YAW_IMU && imu::ok()) {
    omega_fb = imu_omega_z;
  }

  stepPi(_piVx, vx_sp - _Vx_odo, dt);
  stepPi(_piVy, vy_sp - _Vy_odo, dt);
  stepPi(_piYaw, omega_sp - omega_fb, dt);

  _Vx_corrected = vx_sp + _piVx.out;
  _Vy_corrected = vy_sp + _piVy.out;
  _omegaZ_corrected = omega_sp + _piYaw.out;
}

void Car::inverse_kinematics() {
  if (_skipInverse) {
    return;
  }
  const float vx = _Vx_corrected;
  const float vy = _Vy_corrected;
  const float omega = _omegaZ_corrected;
  const float v_fl = vx - vy - _halfB_m * omega;
  const float v_fr = vx + vy + _halfB_m * omega;
  const float v_rl = vx + vy - _halfB_m * omega;
  const float v_rr = vx - vy + _halfB_m * omega;
  _tgt_fl = v_fl / _wheelRadius_m;
  _tgt_fr = v_fr / _wheelRadius_m;
  _tgt_rl = v_rl / _wheelRadius_m;
  _tgt_rr = v_rr / _wheelRadius_m;

  const float omegaLim =
      (_vMax_m_s + _halfB_m * _yawRateMax_rad_s) / _wheelRadius_m * kOmegaHeadroom;
  normalizeWheelOmegas(omegaLim);
  set_motor_speed(_tgt_fl, _tgt_fr, _tgt_rl, _tgt_rr);
}

void Car::update_motor_PID() {
  for (int i = 0; i < 4; i++) {
    _motors_list[i]->PID_controller();
  }
}

void Car::update_motors_command() {
  for (int i = 0; i < 4; i++) {
    _motors_list[i]->send_PID_input();
  }
}

void Car::controlStep() {
  update_tachy();
  forward_kinematics();
  integrateOdom();

  _outerDivider++;
  if (_outerDivider >= cfg::kOuterDividerPeriod) {
    _outerDivider = 0;
    update_velocity_PID();
    inverse_kinematics();
  }

  update_motor_PID();
  update_motors_command();
}

float Car::vxMeas() { return _Vx_odo; }
float Car::vyMeas() { return _Vy_odo; }
float Car::omegaOdo() { return _omegaZ_odo; }

float Car::targetOmega(int index) {
  switch (index) {
    case 0:
      return _tgt_fl;
    case 1:
      return _tgt_fr;
    case 2:
      return _tgt_rl;
    default:
      return _tgt_rr;
  }
}

float Car::wheelOmega(int index) {
  if (index < 0 || index > 3) {
    return 0.0f;
  }
  return _motors_list[index]->getRotationSpeed();
}

float Car::odomX() { return _odom_x; }
float Car::odomY() { return _odom_y; }
float Car::odomYaw() { return _odom_yaw; }
