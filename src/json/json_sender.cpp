#include "json_sender.h"

#include <ArduinoJson.h>

#include "controller/robot_controller.h"
#include "encoder/encoder.h"
#include "odometry/odometry.h"
#include "ultrasonic/ultrasonic.h"
#include "wifi/wifi_manager.h"

// =====================================================
// JsonSender
// Tao telemetry JSON gui ve web Next.js qua WebSocket.
// Giu cac field front/left/right o top-level de web ve UI de hon.
// =====================================================

JsonSender::JsonSender(
    Ultrasonic* ultrasonicPtr,
    Encoder* encoderPtr,
    Odometry* odometryPtr,
    WifiManager* wifiPtr,
    RobotController* controllerPtr
)
{
    ultrasonic = ultrasonicPtr;
    encoder = encoderPtr;
    odometry = odometryPtr;
    wifi = wifiPtr;
    controller = controllerPtr;
}

String JsonSender::createTelemetryJson()
{
    JsonDocument doc;

    doc["type"] = "telemetry";
    doc["mode"] = controller->getModeName();
    doc["running"] = controller->isRunning();

    doc["front"] =
        ultrasonic->getFrontDistance();

    doc["left"] =
        ultrasonic->getLeftDistance();

    doc["right"] =
        ultrasonic->getRightDistance();

    doc["leftTicks"] =
        encoder->getLeftTicks();

    doc["rightTicks"] =
        encoder->getRightTicks();

    doc["distance"] =
        odometry->getDistance();

    doc["speed"] =
        odometry->getSpeed();

    doc["speedCommand"] =
        controller->getSpeed();

    doc["turnTicks"] =
        controller->getTurnProgressTicks();

    doc["turnTargetTicks"] =
        controller->getTurnTargetTicks();

    doc["wifiRSSI"] =
        wifi->getRSSI();

    doc["ip"] =
        wifi->getIPAddress();

    doc["millis"] =
        millis();
    // Trong hàm gửi telemetry, thêm:
    doc["sub"]        = controller->getAutoSubStateName();    // "forward"/"slowing"/"choosing"
    doc["l_pwm"]      = controller->getPIDLeftPWM();          // PWM thực tế motor trái
    doc["r_pwm"]      = controller->getPIDRightPWM();         // PWM thực tế motor phải
    doc["back_prog"]  = controller->getBackProgressTicks();
    doc["back_target"]= controller->getBackTargetTicks();
    doc["stuck"]      = controller->getStuckCounter();
    String json;

    serializeJson(
        doc,
        json
    );

    return json;
}
