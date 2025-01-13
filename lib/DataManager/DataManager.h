#ifndef DATA_MANAGER_H
#define DATA_MANAGER_H

#include <Arduino.h>
#include <ArduinoJson.h>

class DataManager {
public:
    DataManager(int numberOfSensors);
    void setRSSI(int rssi);
    void setTemperature(int sensorIndex, float temperature);
    void setBattery(float batteryLevel);
    void setBootcount(int bootcount);
    String getJsonString();

private:
    StaticJsonDocument<256> _jsonDoc;
    int _numberOfSensors;
    static double round2(double value);
};

#endif
