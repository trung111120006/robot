#ifndef JSON_SENDER_H
#define JSON_SENDER_H

#include <Arduino.h>

class Ultrasonic;
class Encoder;
class Odometry;
class WifiManager;
class RobotController;

class JsonSender
{
private:
    Ultrasonic* ultrasonic;
    Encoder* encoder;
    Odometry* odometry;
    WifiManager* wifi;
    RobotController* controller;

public:
    JsonSender(
        Ultrasonic* ultrasonicPtr,
        Encoder* encoderPtr,
        Odometry* odometryPtr,
        WifiManager* wifiPtr,
        RobotController* controllerPtr
    );

    String createTelemetryJson();
};

#endif
