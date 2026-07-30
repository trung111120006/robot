#include "websocket_server.h"

#include <ArduinoJson.h>

#include "controller/robot_controller.h"
#include "json/json_sender.h"
#include "robot_config.h"

// =====================================================
// WebsocketServer
// Lenh tu web:
// {"cmd":"start"}
// {"cmd":"stop"}
// {"cmd":"move","dir":"forward|backward|left|right|stop","speed":180}
// {"cmd":"turn","dir":"left|right","angle":90,"speed":170}
// {"cmd":"uturn","speed":170}
// =====================================================

WebsocketServer*
WebsocketServer::instance = nullptr;

WebsocketServer::WebsocketServer(
    RobotController* controllerPtr,
    JsonSender* jsonSenderPtr
)
:
webSocket(
    WEBSOCKET_PORT
)
{
    controller = controllerPtr;
    jsonSender = jsonSenderPtr;
    lastTelemetryTime = 0;

    instance = this;
}

void WebsocketServer::begin()
{
    webSocket.begin();

    webSocket.onEvent(
        onWebSocketEvent
    );

    Serial.println("WebSocket Started");
    Serial.print("Port: ");
    Serial.println(WEBSOCKET_PORT);
}

void WebsocketServer::loop()
{
    webSocket.loop();

    unsigned long now =
        millis();

    if(
        now - lastTelemetryTime >=
        TELEMETRY_INTERVAL_MS
    )
    {
        lastTelemetryTime = now;

        broadcast(
            jsonSender->createTelemetryJson()
        );
    }
}

void WebsocketServer::broadcast(
    String json
)
{
    webSocket.broadcastTXT(
        json
    );
}

bool WebsocketServer::hasClient()
{
    // Thu vien WebSockets khong can check client truoc khi broadcast.
    return true;
}

void WebsocketServer::onWebSocketEvent(
    uint8_t clientNum,
    WStype_t type,
    uint8_t* payload,
    size_t length
)
{
    if(instance == nullptr)
    {
        return;
    }

    switch(type)
    {
        case WStype_CONNECTED:
        {
            Serial.print("Client Connected: ");
            Serial.println(clientNum);

            String telemetry =
                instance->jsonSender->createTelemetryJson();

            instance->webSocket.sendTXT(
                clientNum,
                telemetry
            );

            break;
        }

        case WStype_DISCONNECTED:
        {
            Serial.print("Client Disconnected: ");
            Serial.println(clientNum);
            break;
        }

        case WStype_TEXT:
        {
            instance->handleText(
                clientNum,
                payload,
                length
            );

            break;
        }

        default:
            break;
    }
}

void WebsocketServer::handleText(
    uint8_t clientNum,
    uint8_t* payload,
    size_t length
)
{
    JsonDocument doc;

    DeserializationError err =
        deserializeJson(
            doc,
            payload,
            length
        );

    if(err)
    {
        Serial.print("JSON Parse Error: ");
        Serial.println(err.c_str());
        return;
    }

    String cmd =
        doc["cmd"] |
        "";

    cmd.toLowerCase();

    int speed =
        doc["speed"] |
        controller->getSpeed();
    if (cmd == "auto") {
        controller->startAuto();
    }
    if(cmd == "start")
    {
        controller->startAuto();
    }
    else if(cmd == "stop")
    {
        controller->stopRobot();
    }
    else if(cmd == "brake")
    {
        controller->brakeRobot();
    }
    else if(cmd == "move")
    {
        String dir =
            doc["dir"] |
            "stop";

        controller->move(
            dir,
            speed
        );
    }
    else if(
        cmd == "forward" ||
        cmd == "backward" ||
        cmd == "left" ||
        cmd == "right"
    )
    {
        // Ho tro kieu lenh cu: {"cmd":"forward"}.
        controller->move(
            cmd,
            speed
        );
    }
    else if(cmd == "turn")
    {
        String dir =
            doc["dir"] |
            "left";

        float angle =
            doc["angle"] |
            DEFAULT_TURN_DEGREES;

        controller->turn(
            dir,
            angle,
            speed
        );
    }
    else if(cmd == "uturn")
    {
        controller->uTurn(
            speed
        );
    }
    else if(cmd == "setSpeed")
    {
        controller->setSpeed(
            speed
        );
    }
    else
    {
        Serial.print("Unknown cmd: ");
        Serial.println(cmd);
    }

    String telemetry =
        jsonSender->createTelemetryJson();

    webSocket.sendTXT(
        clientNum,
        telemetry
    );
}
