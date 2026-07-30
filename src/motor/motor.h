#ifndef MOTOR_H
#define MOTOR_H

#include <Arduino.h>

class Encoder;

class Motor
{
private:
    int currentSpeed;
    Encoder* encoder;

    int clampSpeed(
        int speed
    );

    void writePwm();

public:
    Motor(
        Encoder* encoderPtr
    );

    void begin();

    void setSpeed(
        int speed
    );

    int getSpeed();

    void driveRaw(int leftPWM, int rightPWM);

    void forward();

    void backward();

    void left();

    void right();

    void stop();

    void brake();
};

#endif
