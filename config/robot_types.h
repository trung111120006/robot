#ifndef ROBOT_TYPES_H
#define ROBOT_TYPES_H

struct SensorData
{
    float front;
    float left;
    float right;
};

struct EncoderData
{
    long leftTicks;
    long rightTicks;
};

struct OdomData
{
    float distance;
    float speed;
};

struct RobotTelemetry
{
    SensorData sensors;
    EncoderData encoder;
    OdomData odom;

    int wifiRSSI;
};

#endif