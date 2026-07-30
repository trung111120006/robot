#include "odometry.h"

#include "encoder/encoder.h"
#include "robot_config.h"

// =====================================================
// Odometry don gian
// Tinh quang duong va toc do tu tick trung binh cua 2 encoder.
// Luu y: FC-03 mot kenh khong biet chieu quay, nen day la uoc luong
// co ban cho telemetry, khong phai odometry ROS chuan.
// =====================================================

Odometry::Odometry(
    Encoder* encoderPtr
)
{
    encoder = encoderPtr;
    totalDistance = 0.0f;
    currentSpeed = 0.0f;
    previousTicks = 0;
    previousTime = 0;
}

void Odometry::begin()
{
    previousTicks =
        encoder->getAverageTicks();

    previousTime =
        millis();
}

void Odometry::update()
{
    long currentTicks =
        encoder->getAverageTicks();

    unsigned long currentTime =
        millis();

    long deltaTicks =
        currentTicks -
        previousTicks;

    unsigned long deltaTime =
        currentTime -
        previousTime;

    if(deltaTime == 0)
    {
        return;
    }

    float wheelCircumference =
        PI *
        WHEEL_DIAMETER;

    float distancePerTick =
        wheelCircumference /
        ENCODER_PPR;

    float deltaDistance =
        deltaTicks *
        distancePerTick;

    totalDistance +=
        deltaDistance;

    currentSpeed =
        deltaDistance /
        ((float)deltaTime / 1000.0f);

    previousTicks =
        currentTicks;

    previousTime =
        currentTime;
}

float Odometry::getDistance()
{
    return totalDistance;
}

float Odometry::getSpeed()
{
    return currentSpeed;
}

void Odometry::reset()
{
    totalDistance = 0.0f;
    currentSpeed = 0.0f;

    previousTicks =
        encoder->getAverageTicks();

    previousTime =
        millis();
}
