#ifndef WEBSOCKET_SERVER_H
#define WEBSOCKET_SERVER_H

#include <Arduino.h>
#include <WebSocketsServer.h>

class JsonSender;
class RobotController;

class WebsocketServer
{
private:
    WebSocketsServer webSocket;

    RobotController* controller;
    JsonSender* jsonSender;

    unsigned long lastTelemetryTime;

    static WebsocketServer* instance;

    void handleText(
        uint8_t clientNum,
        uint8_t* payload,
        size_t length
    );

    static void onWebSocketEvent(
        uint8_t clientNum,
        WStype_t type,
        uint8_t* payload,
        size_t length
    );

public:
    WebsocketServer(
        RobotController* controllerPtr,
        JsonSender* jsonSenderPtr
    );

    void begin();

    void loop();

    bool hasClient();

    void broadcast(
        String json
    );
};

#endif
