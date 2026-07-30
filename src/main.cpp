#include <Arduino.h>

#include "controller/robot_controller.h"
#include "controller/robot_controller_v2.h"
#include "encoder/encoder.h"
#include "json/json_sender.h"
#include "motor/motor.h"
#include "odometry/odometry.h"
#include "ultrasonic/ultrasonic.h"
#include "websocket/websocket_server.h"
#include "wifi/wifi_manager.h"

// =====================================================
// GLOBAL OBJECTS
// Moi module giu mot nhiem vu rieng de de sua va de copy code.
// =====================================================

Encoder encoder;

Motor motor(
    &encoder
);

Odometry odometry(
    &encoder
);

Ultrasonic ultrasonic;

WifiManager wifi;

RobotController controller(
    &motor,
    &ultrasonic,
    &encoder
);

JsonSender jsonSender(
    &ultrasonic,
    &encoder,
    &odometry,
    &wifi,
    &controller
);

WebsocketServer websocket(
    &controller,
    &jsonSender
);

void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println("=================================");
    Serial.println("ROBOT BOOTING...");
    Serial.println("=================================");

    encoder.begin();
    Serial.println("Encoder Ready");

    motor.begin();
    Serial.println("Motor Ready");

    ultrasonic.begin();
    Serial.println("Ultrasonic Ready");

    odometry.begin();
    Serial.println("Odometry Ready");

    controller.begin();
    Serial.println("Robot Controller Ready");

    wifi.begin();
    Serial.println("WiFi Ready");

    websocket.begin();
    Serial.println("WebSocket Ready");

    Serial.println();
    Serial.println("Robot Ready");
    Serial.print("IP Address: ");
    Serial.println(wifi.getIPAddress());
    Serial.print("WebSocket URL: ws://");
    Serial.print(wifi.getIPAddress());
    Serial.println(":81");
    Serial.println("=================================");
    initRobotV2(&motor, &ultrasonic, &encoder);
}

void loop()
{
    if(!wifi.isConnected())
    {
        wifi.reconnect();
    }

    ultrasonic.update();
    odometry.update();
    controller.update();
    websocket.loop();

    delay(5);
}
