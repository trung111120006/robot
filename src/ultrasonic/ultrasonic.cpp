#include "ultrasonic.h"

#include "pins.h"
#include "robot_config.h"

// =====================================================
// Ultrasonic SRF-05
// Doc tung cam bien theo vong tron de giam nhieu va tranh
// viec 3 cam bien cung phat song sieu am mot luc.
// =====================================================

Ultrasonic::Ultrasonic()
{
    frontDistance = MAX_DISTANCE_CM;
    leftDistance = MAX_DISTANCE_CM;
    rightDistance = MAX_DISTANCE_CM;
    nextSensor = 0;
    lastReadTime = 0;
}

void Ultrasonic::begin()
{
    pinMode(FRONT_TRIG_PIN, OUTPUT);
    pinMode(FRONT_ECHO_PIN, INPUT);

    pinMode(LEFT_TRIG_PIN, OUTPUT);
    pinMode(LEFT_ECHO_PIN, INPUT);

    pinMode(RIGHT_TRIG_PIN, OUTPUT);
    pinMode(RIGHT_ECHO_PIN, INPUT);

    digitalWrite(FRONT_TRIG_PIN, LOW);
    digitalWrite(LEFT_TRIG_PIN, LOW);
    digitalWrite(RIGHT_TRIG_PIN, LOW);
}

float Ultrasonic::readSensor(
    uint8_t trigPin,
    uint8_t echoPin
)
{
    // Tao xung TRIG 10us theo datasheet SRF-05/HC-SR04.
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);

    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);

    digitalWrite(trigPin, LOW);

    unsigned long duration =
        pulseIn(
            echoPin,
            HIGH,
            ULTRASONIC_TIMEOUT_US
        );

    if(duration == 0)
    {
        return MAX_DISTANCE_CM;
    }

    // Toc do am thanh khoang 0.0343 cm/us, chia 2 vi song di va ve.
    float distance =
        duration * 0.0343f / 2.0f;

    if(distance < 2.0f)
    {
        distance = 2.0f;
    }

    if(distance > MAX_DISTANCE_CM)
    {
        distance = MAX_DISTANCE_CM;
    }

    return distance;
}

void Ultrasonic::update()
{
    unsigned long now =
        millis();

    if(
        now - lastReadTime <
        ULTRASONIC_READ_INTERVAL_MS
    )
    {
        return;
    }

    lastReadTime = now;

    if(nextSensor == 0)
    {
        frontDistance =
            readSensor(
                FRONT_TRIG_PIN,
                FRONT_ECHO_PIN
            );
    }
    else if(nextSensor == 1)
    {
        leftDistance =
            readSensor(
                LEFT_TRIG_PIN,
                LEFT_ECHO_PIN
            );
    }
    else
    {
        rightDistance =
            readSensor(
                RIGHT_TRIG_PIN,
                RIGHT_ECHO_PIN
            );
    }

    nextSensor =
        (
            nextSensor +
            1
        ) % 3;
}

float Ultrasonic::getFrontDistance()
{
    return frontDistance;
}

float Ultrasonic::getLeftDistance()
{
    return leftDistance;
}

float Ultrasonic::getRightDistance()
{
    return rightDistance;
}
