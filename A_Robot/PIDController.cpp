#include "PIDController.h"

PIDController::PIDController(float kp, float ki, float kd) {
  _kp = kp;
  _ki = ki;
  _kd = kd;

  _prev_error = 0;
  _integral = 0;
}

float PIDController::compute(float setpoint, float measurement) {

  float error = setpoint - measurement;

  _integral += error;
  float derivative = error - _prev_error;

  _prev_error = error;

  return _kp*error + _ki*_integral + _kd*derivative;
}

void PIDController::reset(){
  _prev_error = 0;
  _integral = 0;
}