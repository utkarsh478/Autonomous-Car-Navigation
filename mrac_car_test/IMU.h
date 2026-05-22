// ============================
// IMU.h
// ============================

#ifndef IMU_H
#define IMU_H

#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>

class IMU
{
private:
    MPU6050 mpu = MPU6050(Wire);

    float angleFiltered = 0.0;
    float lastAngle = 0.0;
    float yawOffset = 0.0;

    unsigned long lastTime = 0;

    const float alpha = 0.90;

    float wrap180(float ang)
    {
        while(ang > 180) ang -= 360;
        while(ang < -180) ang += 360;
        return ang;
    }

public:

    void begin()
    {
        Wire.begin();
        mpu.begin();

        delay(1000);

        // keep still
        mpu.calcOffsets();

        mpu.update();

        yawOffset = mpu.getAngleZ();

        angleFiltered = 0;
        lastAngle = 0;
        lastTime = millis();
    }

    void update()
    {
        mpu.update();

        float raw = mpu.getAngleZ() - yawOffset;

        raw = wrap180(raw);

        angleFiltered =
            alpha * angleFiltered +
            (1.0 - alpha) * raw;
    }

    float getAngle()
    {
        update();
        return wrap180(angleFiltered);
    }

    float getAngle360()
    {
        float ang = getAngle();

        if(ang < 0)
            ang += 360;

        return ang;
    }

    float getRate()
    {
        float angleNow = getAngle();

        unsigned long now = millis();
        float dt = (now - lastTime) / 1000.0;

        if(dt <= 0) return 0;

        float diff = wrap180(angleNow - lastAngle);

        float rate = diff / dt;

        lastAngle = angleNow;
        lastTime = now;

        return rate;
    }

    void recalibrate()
    {
        mpu.calcOffsets();

        mpu.update();

        yawOffset = mpu.getAngleZ();

        angleFiltered = 0;
        lastAngle = 0;
        lastTime = millis();
    }

    void resetYaw()
    {
        mpu.update();

        yawOffset = mpu.getAngleZ();

        angleFiltered = 0;
        lastAngle = 0;
        lastTime = millis();
    }
};

#endif