#ifndef MRAC_H
#define MRAC_H

#include <Arduino.h>

/*
====================================================
INDIRECT MRAC CONTROLLER WITH σ-MODIFICATION
(ADAPTIVE ROBUST CONTROL)
----------------------------------------------------
Use for:
1. Heading control
2. Distance / speed control

Plant model:
y(k+1) = aHat*y(k) + bHat*u(k)

Adaptive estimation with robustness:
aHat += gammaA * (ePred*y_prev  - sigma*(aHat - a0))
bHat += gammaB * (ePred*u_prev  - sigma*(bHat - b0))

The σ-modification term pulls estimates back toward
their initial values, preventing parameter drift
under persistent unmodelled disturbances.

Control law:
u = (-aHat*y + lambda*(ref-y)) / bHat
====================================================
*/

class MRAC
{
private:

    // Estimated plant parameters
    float aHat;
    float bHat;

    // Initial estimates (anchors for σ-modification)
    float a0_init;
    float b0_init;

    // Adaptation gains
    float gammaA;
    float gammaB;

    // σ-modification gain (robustness term)
    float sigma;

    // Desired convergence speed
    float lambda;

    // Limits
    float minB;
    float maxB;
    float maxPWM;

    // Previous values
    float prevY;
    float prevU;

    // Optional output filter
    float uFilt;

    // Internal constrain
    float clamp(float val, float low, float high)
    {
        if(val < low) return low;
        if(val > high) return high;
        return val;
    }

public:

    /*
    Constructor

    a0,b0      = initial model estimate
    gA,gB      = adaptation speeds
    lam        = desired response speed
    pwmLimit   = max output
    */

    MRAC(float a0 = 0.90,
         float b0 = 0.40,
         float gA = 0.0005,
         float gB = 0.0005,
         float lam = 2.0,
         float pwmLimit = 255,
         float sig = 0.001)
    {
        aHat = a0;
        bHat = b0;

        a0_init = a0;
        b0_init = b0;

        gammaA = gA;
        gammaB = gB;

        sigma = sig;

        lambda = lam;

        minB = 0.05;
        maxB = 20.0;

        maxPWM = pwmLimit;

        prevY = 0;
        prevU = 0;
        uFilt = 0;
    }

    void reset()
    {
        prevY = 0;
        prevU = 0;
        uFilt = 0;
    }

    /*
    Main update

    ref = desired value
    y   = measured output
    dt  = loop time in seconds
    */

    float compute(float ref, float y, float dt)
    {
        if(dt <= 0) dt = 0.02;

        // Prediction
        float yPred = aHat * prevY + bHat * prevU;

        // Model error
        float ePred = y - yPred;

        // Parameter adaptation with σ-modification (Adaptive Robust)
        aHat += gammaA * (ePred * prevY - sigma * (aHat - a0_init));
        bHat += gammaB * (ePred * prevU - sigma * (bHat - b0_init));

        // Clamp parameters
        aHat = clamp(aHat, -5.0, 5.0);
        bHat = clamp(bHat, minB, maxB);

        // Tracking error
        float e = ref - y;

        // Indirect MRAC control law
        float u = (-aHat * y + lambda * e) / bHat;

        // Output filter (smooth PWM)
        uFilt = 0.8 * uFilt + 0.2 * u;

        // Limit PWM
        uFilt = clamp(uFilt, -maxPWM, maxPWM);

        // Save states
        prevY = y;
        prevU = uFilt;

        return uFilt;
    }

    // Debug helpers
    float getA() { return aHat; }
    float getB() { return bHat; }

    void setLambda(float val) { lambda = val; }

    void setSigma(float val) { sigma = val; }
    float getSigma() { return sigma; }

    void setGamma(float gA, float gB)
    {
        gammaA = gA;
        gammaB = gB;
    }
};

#endif