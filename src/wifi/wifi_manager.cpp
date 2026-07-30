#include "wifi_manager.h"

#include <WiFi.h>

#include "robot_config.h"

// =====================================================
// WifiManager
// Ket noi ESP32 vao cung mang WiFi voi web local.
// Khi chua dien WIFI_SSID/WIFI_PASSWORD, code van build duoc
// va se bao tren Serial Monitor.
// =====================================================

WifiManager::WifiManager()
{
    connected = false;
}

void WifiManager::begin()
{
    Serial.println();
    Serial.println("================================");
    Serial.println("Connecting to WiFi...");
    Serial.println("================================");

    if(
        String(WIFI_SSID) == "" ||
        String(WIFI_SSID) == "YOUR_WIFI_SSID"
    )
    {
        Serial.println(
            "WiFi SSID chua duoc cau hinh trong config/robot_config.h"
        );

        connected = false;
        return;
    }

    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);

    WiFi.begin(
        WIFI_SSID,
        WIFI_PASSWORD
    );

    unsigned long startTime =
        millis();

    while(
        WiFi.status() != WL_CONNECTED
    )
    {
        delay(500);
        Serial.print(".");

        if(
            millis() - startTime >
            15000
        )
        {
            Serial.println();
            Serial.println("WiFi Connection Timeout");

            connected = false;
            return;
        }
    }

    connected = true;

    Serial.println();
    Serial.println("WiFi Connected");
    Serial.print("IP Address: ");
    Serial.println(WiFi.localIP());
    Serial.print("RSSI: ");
    Serial.println(WiFi.RSSI());
}

bool WifiManager::isConnected()
{
    connected =
        (
            WiFi.status() ==
            WL_CONNECTED
        );

    return connected;
}

String WifiManager::getIPAddress()
{
    if(
        WiFi.status() ==
        WL_CONNECTED
    )
    {
        return
            WiFi.localIP()
            .toString();
    }

    return "0.0.0.0";
}

int WifiManager::getRSSI()
{
    if(
        WiFi.status() ==
        WL_CONNECTED
    )
    {
        return WiFi.RSSI();
    }

    return -999;
}

void WifiManager::reconnect()
{
    if(
        String(WIFI_SSID) == "" ||
        String(WIFI_SSID) == "YOUR_WIFI_SSID"
    )
    {
        return;
    }

    if(
        WiFi.status() ==
        WL_CONNECTED
    )
    {
        connected = true;
        return;
    }

    connected = false;

    Serial.println();
    Serial.println("WiFi Lost...");
    Serial.println("Reconnecting...");

    WiFi.disconnect();
    delay(300);

    WiFi.begin(
        WIFI_SSID,
        WIFI_PASSWORD
    );

    unsigned long startTime =
        millis();

    while(
        WiFi.status() !=
        WL_CONNECTED
    )
    {
        delay(500);
        Serial.print("*");

        if(
            millis() - startTime >
            10000
        )
        {
            Serial.println();
            Serial.println("Reconnect Failed");
            return;
        }
    }

    connected = true;

    Serial.println();
    Serial.println("Reconnect Success");
    Serial.print("New IP: ");
    Serial.println(WiFi.localIP());
}
