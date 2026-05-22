#ifndef NAVIGATOR_H
#define NAVIGATOR_H

#include <Arduino.h>

class Navigator
{
private:
    float gridSize = 55.0;   // cm per unit

public:
    float targetX = 0;
    float targetY = 0;

    float targetAngle = 0;
    float targetDistance = 0;

    Navigator(float x, float y)
    {
        setTarget(x, y);
    }

    void setTarget(float x, float y)
    {
        targetX = x * gridSize;
        targetY = y * gridSize;
    }

    void compute(float currentX, float currentY)
    {
        float dx = targetX - currentX;
        float dy = targetY - currentY;

        targetDistance = sqrt(dx * dx + dy * dy);

        float angleRad = atan2(dy, dx);
        targetAngle = angleRad * 180.0 / PI;
    }

    float headingError(float currentHeading)
    {
        float err = targetAngle - currentHeading;

        while(err > 180) err -= 360;
        while(err < -180) err += 360;

        return err;
    }

    bool reached(float toleranceCM)
    {
        return targetDistance <= toleranceCM;
    }
};

#endif