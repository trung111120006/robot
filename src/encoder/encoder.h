#ifndef ENCODER_H
#define ENCODER_H

#include <Arduino.h>

class Encoder
{
private:
    static volatile long leftTicks;
    static volatile long rightTicks;

    static void IRAM_ATTR leftISR();
    static void IRAM_ATTR rightISR();

public:
    void begin();

    long getLeftTicks();

    long getRightTicks();

    long getAverageTicks();

    void reset();
};
#endif
