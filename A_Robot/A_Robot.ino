#include "PIDController.h"
#include "MotorDriver.h"
#include "Navigation.h"

#include <Wire.h>
#include <MPU6050_light.h>

#define WHEEL_BASE 0.15



MPU6050 mpu(Wire);

MotorDriver leftMotor(5,6,7);
MotorDriver rightMotor(9,10,11);

PIDController leftPID(2.0,0.5,0.1);
PIDController rightPID(2.0,0.5,0.1);

Navigation navigator(1.0,1.0);


float theta = 0;

float x = 0;
float y = 0;

void initIMU(){

  Wire.begin();

  byte status = mpu.begin();

  while(status != 0){
    Serial.println("MPU6050 not detected");
    delay(1000);
  }

  Serial.println("MPU6050 connected");

  delay(1000);

  mpu.calcOffsets(); 
}


float getHeading(){

  mpu.update();

  float angle = mpu.getAngleZ();

  return angle * PI / 180.0; 
}


void setup(){

  Serial.begin(9600);

  initIMU();
}


void loop(){

  float theta = getHeading();

  float v,w;

  navigator.computeControl(x,y,theta,v,w);

  float vr = v + (WHEEL_BASE/2)*w;
  float vl = v - (WHEEL_BASE/2)*w;

  int pwm_r = rightPID.compute(vr,0);
  int pwm_l = leftPID.compute(vl,0);

  rightMotor.setSpeed(pwm_r);
  leftMotor.setSpeed(pwm_l);
}