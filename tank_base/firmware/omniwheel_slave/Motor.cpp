#include <Arduino.h>
#include "Motor.h"
#include <math.h>

Motor::Motor(int pinA, int pinB, int pinEncoderA, int pinEncoderB, int tachy_sign)
  : _pinA(pinA), _pinB(pinB), _pinEncoderA(pinEncoderA), _pinEncoderB(pinEncoderB), _tachy_sign((tachy_sign >= 0) ? 1 : -1) {
  pinMode(_pinA, OUTPUT);
  pinMode(_pinB, OUTPUT);
  pinMode(_pinEncoderA, INPUT_PULLUP);
  pinMode(_pinEncoderB, INPUT_PULLUP);
  for (int i = 0; i < 10; i++) {
    _pwm_buffer[i] = 0;
  }
  for (int i = 0; i < _SPEED_MEAS_AVG_MAX; i++) {
    _rot_speed_list[i] = 0.0f;
  }
  _lastEncoderState = (uint8_t)((digitalRead(_pinEncoderA) << 1) | digitalRead(_pinEncoderB));
  _last_t_tachy = micros();
}

void Motor::increase_tachy() {
  const uint8_t a = (uint8_t)digitalRead(_pinEncoderA);
  const uint8_t b = (uint8_t)digitalRead(_pinEncoderB);
  const uint8_t currentState = (uint8_t)((a << 1) | b);
  const uint8_t transition = (uint8_t)((_lastEncoderState << 2) | currentState);
  // Gray transitions: +1/-1 for valid steps, 0 for invalid/bounce.
  static const int8_t kQuadratureDelta[16] = {
    0, -1, 1, 0,
    1, 0, 0, -1,
    -1, 0, 0, 1,
    0, 1, -1, 0
  };
  const int8_t delta = (int8_t)(kQuadratureDelta[transition] * _tachy_sign);
  _tachy += delta;
  _total_tachy += delta;
  _lastEncoderState = currentState;
}

void Motor::PID_controller() {
  if (_target_rotation_speed == 0.0f) {
    _pwm_corrected = 0;
    return;
  }
  else {
  float d_rpm = _target_rotation_speed - _rotationSpeed;
  float derivate_d_rpm = d_rpm - _previous_error;
  if (!isnan(d_rpm)) {
    _sum_d_rpm += d_rpm;
  }
  if ((d_rpm > 0.0f && _previous_error < 0.0f) || (d_rpm < 0.0f && _previous_error > 0.0f)) {
    _sum_d_rpm = 0.0f;
  }

  float target_pwm = linear_pwm_command(_target_rotation_speed);
  _last_target_pwm = target_pwm;

  float P = d_rpm * _Kp;
  float I = constrain(_Ki * _sum_d_rpm, -50.0f, 50.0f);
  float D = -_Kd * derivate_d_rpm;
  _lastP = P;
  _lastI = I;
  _lastD = D;

  _pwm_corrected = (int)lroundf(P + I + D + target_pwm);
  _pwm_corrected = constrain(_pwm_corrected, -255, 255);
  _previous_error = d_rpm;
  }
}

float Motor::linear_pwm_command(float target_radpersec) {
  const float w = fabsf(target_radpersec);
  float p = kPwmA5 * powf(w, 5.0f) +
            kPwmA4 * powf(w, 4.0f) +
            kPwmA3 * powf(w, 3.0f) +
            kPwmA2 * powf(w, 2.0f) +
            kPwmA1 * w +
            kPwmA0;

  // Kickoff friction: if current omega is zero and target is non-zero, add +/-30 pwm.
  if (_rotationSpeed == 0.0f && target_radpersec != 0.0f) {
    p += kStartupKickPwm;
  }

  p = constrain(p, 0.0f, 255.0f);
  return (target_radpersec >= 0.0f) ? p : -p;
}

void Motor::print_commands() {
  Serial.print(_target_rotation_speed);
  Serial.print(',');
  Serial.println(_rotationSpeed, 4);
}

void Motor::send_PID_input() {
  if (abs((int)_previous_pwm - _pwm_corrected) <= _MAX_PWM_DIFF) {
    sendPWM(_pwm_corrected);
    _previous_pwm = (float)_pwm_corrected;
  } else {
    float pwm2send;
    if (_previous_pwm >= (float)_pwm_corrected) {
      pwm2send = _previous_pwm - (float)_MAX_PWM_DIFF;
    } else {
      pwm2send = _previous_pwm + (float)_MAX_PWM_DIFF;
    }
    sendPWM(_pwm_corrected);
    _previous_pwm = pwm2send;
  }
}

int Motor::filterPWM(int PWM) {
  int max_diff = 0;
  for (int i = 0; i < _PWM_BUFFER_SIZE; i++) {
    int diff = abs(PWM - _pwm_buffer[i]);
    if (diff > _MAX_PWM_DIFF && diff >= max_diff) {
      if (PWM > _pwm_buffer[i]) {
        PWM = _pwm_buffer[i] + _MAX_PWM_DIFF;
      } else {
        PWM = _pwm_buffer[i] - _MAX_PWM_DIFF;
      }
      max_diff = diff;
    }
  }
  _pwm_buffer[_buffer_index] = PWM;
  _buffer_index = (_buffer_index + 1) % _PWM_BUFFER_SIZE;
  return PWM;
}

void Motor::sendPWM(int PWM) {
  PWM = constrain(PWM, -255, 255);
  if (PWM >= 0) {
    analogWrite(_pinA, PWM);
    analogWrite(_pinB, 0);
  } else {
    analogWrite(_pinA, 0);
    analogWrite(_pinB, -PWM);
  }
}

void Motor::update_rotation_speed() {
  unsigned long now = micros();
  unsigned long dt = now - _last_t_tachy;
  if (dt < 1) {
    dt = 1;
  }
  const float dt_s = (float)dt * kMicrosToSeconds;
  // rad/s = ticks / ticks_per_turn * 2pi / dt_s
  _rotationSpeed = ((float)_tachy / (float)tachy_per_turn) * (2.0f * (float)PI) / dt_s;
  _last_t_tachy = now;
  _tachy = 0;

  if (_rot_meas_cpt < (unsigned int)_SPEED_MEAS_AVG_MAX) {
    _rot_speed_list[_rot_meas_cpt] = _rotationSpeed;
    _rot_meas_cpt += 1;
  }
}

float Motor::getRotationSpeed() const {
  return _rotationSpeed;
}

float Motor::get_averaged_speed() {
  float avg_speed = 0.0f;
  if (_rot_meas_cpt != 0) {
    for (unsigned int x = 0; x < _rot_meas_cpt; x++) {
      float meas_speed = _rot_speed_list[x];
      avg_speed += meas_speed;
      _rot_speed_list[x] = 0.0f;
    }
    avg_speed = avg_speed / (float)_rot_meas_cpt;
  } else {
    avg_speed = _rotationSpeed;
  }
  _rot_meas_cpt = 0;
  return avg_speed;
}

float Motor::get_rev_counter() const {
  return (float)_total_tachy / (float)tachy_per_turn * 2.0f * (float)PI;
}
