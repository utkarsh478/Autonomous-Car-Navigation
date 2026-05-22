#ifndef PID_H
#define PID_H

#include <Arduino.h>

/*
====================================================
PID CONTROLLER FOR ARDUINO ROBOT
----------------------------------------------------
Use for:
1. Heading control
2. Distance / speed control

Standard PID law:
u = Kp*e + Ki*integral(e) + Kd*(de/dt)

Features:
- Derivative on measurement (avoids derivative kick)
- Anti-windup on integral term
- Output filter for smooth PWM
- Clamped output limits
====================================================
*/

class PID
{
private:

    // PID gains
    float Kp;
    float Ki;
    float Kd;

    // Output limits
    float maxPWM;

    // Anti-windup: max integral accumulation
    float maxIntegral;

    // State
    float integral;
    float prevY;       // previous measurement (for derivative on measurement)
    float prevError;   // previous error (alternative derivative source)

    // Output filter
    float uFilt;

    // Internal clamp
    float clamp(float val, float low, float high)
    {
        if(val < low) return low;
        if(val > high) return high;
        return val;
    }

public:

    /*
    Constructor

    kp, ki, kd   = PID gains
    pwmLimit     = max absolute output
    intLimit     = max integral accumulation (anti-windup)
    */

    PID(float kp = 2.0,
        float ki = 0.1,
        float kd = 0.5,
        float pwmLimit = 255,
        float intLimit = 500)
    {
        Kp = kp;
        Ki = ki;
        Kd = kd;

        maxPWM = pwmLimit;
        maxIntegral = intLimit;

        integral  = 0;
        prevY     = 0;
        prevError = 0;
        uFilt     = 0;
    }

    void reset()
    {
        integral  = 0;
        prevY     = 0;
        prevError = 0;
        uFilt     = 0;
    }

    /*
    Main update

    ref = desired value
    y   = measured output
    dt  = loop time in seconds

    Returns: control output (PWM value)
    */

    float compute(float ref, float y, float dt)
    {
        if(dt <= 0) dt = 0.02;

        // Tracking error
        float e = ref - y;

        // --- Proportional ---
        float P = Kp * e;

        // --- Integral with anti-windup ---
        integral += e * dt;
        integral = clamp(integral, -maxIntegral, maxIntegral);
        float I = Ki * integral;

        // --- Derivative on measurement (avoids derivative kick) ---
        float dMeas = -(y - prevY) / dt;
        float D = Kd * dMeas;

        // Raw output
        float u = P + I + D;

        // Output filter (smooth PWM)
        uFilt = 0.8 * uFilt + 0.2 * u;

        // Limit output
        uFilt = clamp(uFilt, -maxPWM, maxPWM);

        // Save state
        prevY     = y;
        prevError = e;

        return uFilt;
    }

    // Debug / tuning helpers
    float getKp() { return Kp; }
    float getKi() { return Ki; }
    float getKd() { return Kd; }
    float getIntegral() { return integral; }

    void setKp(float val) { Kp = val; }
    void setKi(float val) { Ki = val; }
    void setKd(float val) { Kd = val; }

    void setGains(float kp, float ki, float kd)
    {
        Kp = kp;
        Ki = ki;
        Kd = kd;
    }
};

#endif
