#include "motor.h"

#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

#include "pins.h"
#include "robot_config.h"

// =====================================================
// Motor
// Module nay chi dieu khien L298N o muc thap:
// - setSpeed(): dat PWM cho 2 motor.
// - forward/backward/left/right(): dat chieu quay.
// Phan auto tranh vat can va quay theo goc nam o RobotController.
// =====================================================

Motor::Motor(
    Encoder* encoderPtr
)
{
    encoder = encoderPtr;
    currentSpeed = MOTOR_DEFAULT_SPEED;
}

int Motor::clampSpeed(
    int speed
)
{
    if(speed < 0)
    {
        return 0;
    }

    if(speed > MOTOR_MAX_SPEED)
    {
        return MOTOR_MAX_SPEED;
    }

    return speed;
}

void Motor::writePwm()
{
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    // Arduino ESP32 core 3.x ghi PWM theo pin.
    ledcWrite(
        ENA,
        currentSpeed
    );

    ledcWrite(
        ENB,
        currentSpeed
    );
#else
    // Arduino ESP32 core 2.x ghi PWM theo channel.
    ledcWrite(
        LEFT_MOTOR_CHANNEL,
        currentSpeed
    );

    ledcWrite(
        RIGHT_MOTOR_CHANNEL,
        currentSpeed
    );
#endif
}

void Motor::begin()
{
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    // Core 3.x: gan pin vao channel bang ledcAttachChannel().
    ledcAttachChannel(
        ENA,
        PWM_FREQUENCY,
        PWM_RESOLUTION,
        LEFT_MOTOR_CHANNEL
    );

    ledcAttachChannel(
        ENB,
        PWM_FREQUENCY,
        PWM_RESOLUTION,
        RIGHT_MOTOR_CHANNEL
    );
#else
    // Core 2.x: tao channel truoc, sau do attach pin.
    ledcSetup(
        LEFT_MOTOR_CHANNEL,
        PWM_FREQUENCY,
        PWM_RESOLUTION
    );

    ledcSetup(
        RIGHT_MOTOR_CHANNEL,
        PWM_FREQUENCY,
        PWM_RESOLUTION
    );

    ledcAttachPin(
        ENA,
        LEFT_MOTOR_CHANNEL
    );

    ledcAttachPin(
        ENB,
        RIGHT_MOTOR_CHANNEL
    );
#endif

    setSpeed(
        currentSpeed
    );

    stop();
}

void Motor::setSpeed(
    int speed
)
{
    currentSpeed =
        clampSpeed(
            speed
        );

    writePwm();
}

int Motor::getSpeed()
{
    return currentSpeed;
}

void Motor::backward()
{
    // Hai motor cung quay tien.
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
}

void Motor::forward()
{
    // Hai motor cung quay lui.
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
}

void Motor::left()
{
    // Quay tai cho sang trai: banh trai lui, banh phai tien.
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
}

void Motor::right()
{
    // Quay tai cho sang phai: banh trai tien, banh phai lui.
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
}

void Motor::stop()
{
    // Tha troi motor. Neu can dung gap hon, dung brake().
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);

    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
}

void Motor::brake()
{
    // Phanh dien bang cach keo hai dau motor cung muc HIGH.
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, HIGH);

    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, HIGH);
}
void Motor::driveRaw(int leftPWM, int rightPWM)
{
    leftPWM  = constrain(leftPWM,  0, 255);
    rightPWM = constrain(rightPWM, 0, 255);
    // Chỉ điều chỉnh PWM, không đổi DIR – motor đang ở hướng nào giữ hướng đó
    ledcWrite(LEFT_MOTOR_CHANNEL,  leftPWM);
    ledcWrite(RIGHT_MOTOR_CHANNEL, rightPWM);
}
