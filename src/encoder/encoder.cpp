#include "encoder.h"

#include "pins.h"
#include "robot_config.h"

// =====================================================
// Encoder FC-03
// Moi cam bien tang tick khi co canh xung.
// FC-03 chi cho biet so xung, khong biet chieu quay.
// =====================================================

volatile long Encoder::leftTicks = 0;
volatile long Encoder::rightTicks = 0;

void IRAM_ATTR Encoder::leftISR()
{
    leftTicks++;
}

void IRAM_ATTR Encoder::rightISR()
{
    rightTicks++;
}

void Encoder::begin()
{
    pinMode(
        LEFT_ENCODER_PIN,
        INPUT
    );

    pinMode(
        RIGHT_ENCODER_PIN,
        INPUT
    );

    attachInterrupt(
        digitalPinToInterrupt(
            LEFT_ENCODER_PIN
        ),
        leftISR,
        ENCODER_INTERRUPT_MODE
    );

    attachInterrupt(
        digitalPinToInterrupt(
            RIGHT_ENCODER_PIN
        ),
        rightISR,
        ENCODER_INTERRUPT_MODE
    );
}

long Encoder::getLeftTicks()
{
    noInterrupts();
    long value = leftTicks;
    interrupts();

    return value;
}

long Encoder::getRightTicks()
{
    noInterrupts();
    long value = rightTicks;
    interrupts();

    return value;
}

long Encoder::getAverageTicks()
{
    noInterrupts();

    long value =
        (
            leftTicks +
            rightTicks
        ) / 2;

    interrupts();

    return value;
}

void Encoder::reset()
{
    noInterrupts();

    leftTicks = 0;
    rightTicks = 0;

    interrupts();
}
