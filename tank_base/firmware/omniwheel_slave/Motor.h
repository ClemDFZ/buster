#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

/**
 * Même logique que rc_control/arduino/rc_control/Motor, mais H-bridge en double
 * PWM (pinA, pinB) style omniwheel_slave::setMotor.
 */
class Motor {
public:
  Motor(int pinA, int pinB, int pinEncoderA, int pinEncoderB, int tachy_sign = 1);

  void increase_tachy();
  void setSpeed(float target_rotation_speed) { _target_rotation_speed = target_rotation_speed; }
  void PID_controller();
  void print_commands();

  void send_PID_input();

  void set_Ki(float Ki) { _Ki = Ki; }
  void set_Kp(float Kp) { _Kp = Kp; }
  void set_Kd(float Kd) { _Kd = Kd; }

  void set_buffer_size(int buffer_size) { _PWM_BUFFER_SIZE = buffer_size; }
  void set_max_pwm(int max_pwm) { _MAX_PWM_DIFF = max_pwm; }

  int filterPWM(int PWM);
  void sendPWM(int PWM);
  void update_rotation_speed();
  float getRotationSpeed() const;
  float get_averaged_speed();
  float get_rev_counter() const;

  float getLastP() const { return _lastP; }
  float getLastI() const { return _lastI; }
  float getLastD() const { return _lastD; }
  float getLastTargetPwm() const { return _last_target_pwm; }
  int getPwmCommanded() const { return _pwm_corrected; }
  float getTargetRotationSpeed() const { return _target_rotation_speed; }
  long getTotalTachy() const { return _total_tachy; }

  int encoderAPin() const { return _pinEncoderA; }

private:
  float linear_pwm_command(float target_radpersec);
  // User law:
  // pwm = sign(x) * (4e-07*x^5 - 7e-05*x^4 + 0.0043*x^3 - 0.0875*x^2 + 0.6089*x + 30.025)
  // with x = |omega_cible|, then sign reapplied.
  static constexpr float kPwmA5 = 1e-5f;
  static constexpr float kPwmA4 = -0.001f;
  static constexpr float kPwmA3 = 0.0344f;
  static constexpr float kPwmA2 = -0.4736f;
  static constexpr float kPwmA1 = 3.5485f;
  static constexpr float kPwmA0 = 21.364f;
  static constexpr float kStartupKickPwm = 20.0f;
  const int tachy_per_turn = 1640;
  int _tachy = 0;
  long int _total_tachy = 0;
  float _rotationSpeed = 0.0f;

  int _pinA;
  int _pinB;
  int _pinEncoderA;
  int _pinEncoderB;

  static const int _SPEED_MEAS_AVG_MAX = 10;
  float _rot_speed_list[_SPEED_MEAS_AVG_MAX];
  unsigned int _rot_meas_cpt = 0;

  int _PWM_BUFFER_SIZE = 10;
  int _pwm_buffer[10];
  int _MAX_PWM_DIFF = 200;
  int _buffer_index = 0;

  unsigned long _last_t_tachy = 0;
  static constexpr float kMicrosToSeconds = 1e-6f;
  float _target_rotation_speed = 0.0f;
  int _pwm_corrected = 0;
  float _previous_pwm = 0.0f;
  float _Kp = 20.0f;
  float _Ki = 0.25;
  float _Kd = 0.0f;
  float _sum_d_rpm = 0.0f;
  float _previous_error = 0.0f;
  float _last_avg_target = 0.0f;
  float _pwm_sum = 0.0f;
  int _pwm_count = 0;
  float _error_threshold = 1.5f;
  const int _avg_window_size = 5;

  float _lastP = 0.0f;
  float _lastI = 0.0f;
  float _lastD = 0.0f;
  float _last_target_pwm = 0.0f;

  volatile uint8_t _lastEncoderState = 0;
  int _tachy_sign = 1;
};

#endif
