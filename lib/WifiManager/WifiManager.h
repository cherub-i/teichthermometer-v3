#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <Arduino.h>
#include <WiFi.h>
#include <ArduinoLog.h>

class WifiManager {
public:
    WifiManager(const char* ssid, const char* password, const char* hostname);
    bool connect(int maxWaitTimeMillis = 30000);
    void disconnect();
    int getRSSI();
    IPAddress getLocalIP();

private:
    const char* _ssid;
    const char* _password;
    const char* _hostname;
};

#endif
