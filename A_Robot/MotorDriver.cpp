#include <Arduino.h>
#include "MotorDriver.h"

MotorDriver::MotorDriver(int pwm, int in1, int in2){

  _pwmPin = pwm;
  _in1 = in1;
  _in2 = in2;

  pinMode(_pwmPin, OUTPUT);
  pinMode(_in1, OUTPUT);
  pinMode(_in2, OUTPUT);
}

void MotorDriver::setSpeed(int speed){

  if(speed > 0){
    digitalWrite(_in1, HIGH);
    digitalWrite(_in2, LOW);
  }
  else{
    digitalWrite(_in1, LOW);
    digitalWrite(_in2, HIGH);
  }

  analogWrite(_pwmPin, abs(speed));
}