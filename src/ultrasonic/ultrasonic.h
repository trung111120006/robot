#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <Arduino.h>

class Ultrasonic
{
private:
    float frontDistance;
    float leftDistance;
    float rightDistance;

    uint8_t nextSensor;
    unsigned long lastReadTime;

    float readSensor(
        uint8_t trigPin,
        uint8_t echoPin
    );

public:
    Ultrasonic();

    void begin();

    void update();

    float getFrontDistance();

    float getLeftDistance();

    float getRightDistance();
};

#endif
