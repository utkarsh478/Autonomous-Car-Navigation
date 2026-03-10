#include <Arduino.h>
#include "Navigation.h"
#include "PIDController.h"

PIDController distPID(1.0, 0.01, 0.1);
PIDController anglePID(3.0, 0.0, 0.2);

Navigation::Navigation(float gx, float gy){
  _goal_x = gx;
  _goal_y = gy;
}

void Navigation::computeControl(float x, float y, float theta, float &v, float &w){

  float dx = _goal_x - x;
  float dy = _goal_y - y;

  float distance = sqrt(dx*dx + dy*dy);

  float target_angle = atan2(dy, dx);

  float angle_error = target_angle - theta;

  v = distPID.compute(distance, 0);

  w = anglePID.compute(angle_error, 0);
}