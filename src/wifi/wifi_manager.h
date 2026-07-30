#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <Arduino.h>

class WifiManager
{
private:
    bool connected;

public:
    WifiManager();

    void begin();

    bool isConnected();

    String getIPAddress();

    int getRSSI();

    void reconnect();
};

#endif
