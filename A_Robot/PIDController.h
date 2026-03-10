#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

class PIDController {

  private:
    float _kp, _ki, _kd;
    float _prev_error;
    float _integral;

  public:
    PIDController(float kp, float ki, float kd);

    float compute(float setpoint, float measurement);

    void reset();
};

#endif