#ifndef ODOMETRY_H
#define ODOMETRY_H

#include <Arduino.h>

class Encoder;

class Odometry
{
private:
    Encoder* encoder;

    float totalDistance;
    float currentSpeed;

    long previousTicks;
    unsigned long previousTime;

public:
    Odometry(
        Encoder* encoderPtr
    );

    void begin();

    void update();

    float getDistance();

    float getSpeed();

    void reset();
};

#endif
