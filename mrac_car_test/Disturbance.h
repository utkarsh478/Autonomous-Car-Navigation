#ifndef DISTURBANCE_H
#define DISTURBANCE_H

#include <Arduino.h>

/*
====================================================
DISTURBANCE BASIS FUNCTION ESTIMATOR
----------------------------------------------------
Models unmodelled disturbances as a weighted sum of
known basis functions:

    d_hat = w0*phi0 + w1*phi1 + w2*phi2

Basis functions (chosen for a DC-motor car):
    phi0 = 1          (constant bias / static offset)
    phi1 = velocity   (viscous friction / drag)
    phi2 = sign(vel)  (Coulomb friction)

The weights w0, w1, w2 are adapted online using
gradient descent on the tracking error:

    wi += gammaD * e * phi_i * dt

The total estimate d_hat is subtracted from the
controller output to cancel the real disturbance.
====================================================
*/

class DisturbanceBasis
{
private:

    // Number of basis functions
    static const int N = 3;

    // Adaptive weights
    float w[N];

    // Adaptation gain
    float gammaD;

    // Weight limits (prevent wind-up)
    float wMax;

    float clamp(float val, float lo, float hi)
    {
        if(val < lo) return lo;
        if(val > hi) return hi;
        return val;
    }

public:

    /*
    Constructor

    gamma   = adaptation rate for weights
    maxW    = saturation limit per weight
    */
    DisturbanceBasis(float gamma = 0.005, float maxW = 50.0)
    {
        gammaD = gamma;
        wMax   = maxW;

        for(int i = 0; i < N; i++)
            w[i] = 0;
    }

    void reset()
    {
        for(int i = 0; i < N; i++)
            w[i] = 0;
    }

    /*
    Compute basis function values for current state.

    velocity = current measured speed of the car (cm/s)
    */
    void getBasis(float velocity, float phi[])
    {
        phi[0] = 1.0;                                     // constant bias
        phi[1] = velocity;                                 // viscous drag
        phi[2] = (velocity > 0.5) ? 1.0 :
                 (velocity < -0.5) ? -1.0 : 0.0;          // Coulomb friction
    }

    /*
    Update weights and return disturbance estimate.

    error    = tracking error (ref - y)
    velocity = measured speed (cm/s), used in basis
    dt       = loop period (seconds)

    Returns: d_hat — the disturbance compensation
             to ADD to your control output.
    */
    float compute(float error, float velocity, float dt)
    {
        if(dt <= 0) dt = 0.02;

        float phi[N];
        getBasis(velocity, phi);

        // Update weights: gradient descent on error
        for(int i = 0; i < N; i++)
        {
            w[i] += gammaD * error * phi[i] * dt;
            w[i]  = clamp(w[i], -wMax, wMax);
        }

        // Compute total disturbance estimate
        float dHat = 0;
        for(int i = 0; i < N; i++)
            dHat += w[i] * phi[i];

        return dHat;
    }

    // Debug helpers
    float getW(int i)
    {
        if(i >= 0 && i < N) return w[i];
        return 0;
    }

    void setGamma(float g) { gammaD = g; }
    float getGamma() { return gammaD; }
};

#endif
