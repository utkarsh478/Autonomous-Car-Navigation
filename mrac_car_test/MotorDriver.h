#ifndef MOTORDRIVER_H
#define MOTORDRIVER_H

#include <Arduino.h>

class MotorDriver
{
private:
    int IN1, IN2, ENA;
    int IN3, IN4, ENB;

    int deadzone = 70;

    float leftScale  = 1.00;
    float rightScale = 1.00;

    int applyDeadzone(int pwm)
    {
        if(pwm == 0) return 0;

        int sign = (pwm > 0) ? 1 : -1;
        pwm = abs(pwm);

        if(pwm < deadzone) pwm = deadzone;

        if(pwm > 255) pwm = 255;

        return sign * pwm;
    }

public:

    MotorDriver(int in1,int in2,int ena,int in3,int in4,int enb)
    {
        IN1=in1; IN2=in2; ENA=ena;
        IN3=in3; IN4=in4; ENB=enb;
    }

    void begin()
    {
        pinMode(IN1,OUTPUT);
        pinMode(IN2,OUTPUT);
        pinMode(ENA,OUTPUT);

        pinMode(IN3,OUTPUT);
        pinMode(IN4,OUTPUT);
        pinMode(ENB,OUTPUT);
    }

    void setTrim(float l,float r)
    {
        leftScale=l;
        rightScale=r;
    }

    void drive(int leftPWM,int rightPWM)
    {
        leftPWM  = (int)(leftPWM  * leftScale);
        rightPWM = (int)(rightPWM * rightScale);

        leftPWM  = applyDeadzone(leftPWM);
        rightPWM = applyDeadzone(rightPWM);

        // LEFT MOTOR
        if(leftPWM >= 0)
        {
            digitalWrite(IN1,HIGH);
            digitalWrite(IN2,LOW);
            analogWrite(ENA,leftPWM);
        }
        else
        {
            digitalWrite(IN1,LOW);
            digitalWrite(IN2,HIGH);
            analogWrite(ENA,abs(leftPWM));
        }

        // RIGHT MOTOR
        if(rightPWM >= 0)
        {
            digitalWrite(IN3,HIGH);
            digitalWrite(IN4,LOW);
            analogWrite(ENB,rightPWM);
        }
        else
        {
            digitalWrite(IN3,LOW);
            digitalWrite(IN4,HIGH);
            analogWrite(ENB,abs(rightPWM));
        }
    }

    void forward(int l,int r)
    {
        drive(l,r);
    }

    void rotateLeft(int pwm)
    {
        drive(pwm,-pwm);
    }

    void rotateRight(int pwm)
    {
        drive(-pwm,pwm);
    }

    void stop()
    {
        analogWrite(ENA,0);
        analogWrite(ENB,0);

        digitalWrite(IN1,LOW);
        digitalWrite(IN2,LOW);
        digitalWrite(IN3,LOW);
        digitalWrite(IN4,LOW);
    }
};

#endif