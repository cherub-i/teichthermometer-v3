#include "DataManager.h"

DataManager::DataManager(int numberOfSensors)
    : _numberOfSensors(numberOfSensors) {}

void DataManager::setRSSI(int rssi) { _jsonDoc["RSSI"] = rssi; }

void DataManager::setTemperature(int sensorIndex, float temperature) {
    if (sensorIndex < _numberOfSensors) {
        _jsonDoc["Temp_" + String(sensorIndex)] = round2(temperature);
    }
}

void DataManager::setBattery(float batteryLevel) {
    _jsonDoc["Battery"] = round2(batteryLevel);
}

void DataManager::setBootcount(int bootcount) {
    _jsonDoc["Bootcount"] = bootcount;
}

String DataManager::getJsonString() {
    String jsonString;
    serializeJson(_jsonDoc, jsonString);
    return jsonString;
}

double DataManager::round2(double value) {
    return (int)(value * 100 + 0.5) / 100.0;
}
