#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

class MotorDriver {

  private:
    int _pwmPin;
    int _in1;
    int _in2;

  public:
    MotorDriver(int pwm, int in1, int in2);

    void setSpeed(int speed);
};

#endif