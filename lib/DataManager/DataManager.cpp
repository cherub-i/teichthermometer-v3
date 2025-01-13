#include "DataManager.h"
#include "SensorManager.h"

DataManager::DataManager(int numberOfSensors) : _numberOfSensors(numberOfSensors) {}

void DataManager::setRSSI(int rssi) {
    _jsonDoc["RSSI"] = rssi;
}

void DataManager::setTemperature(int sensorIndex, float temperature) {
    if (sensorIndex < _numberOfSensors) {
        _jsonDoc["Temp_" + String(sensorIndex)] = SensorManager::round2(temperature);
    }
}

String DataManager::getJsonString() {
    String jsonString;
    serializeJson(_jsonDoc, jsonString);
    return jsonString;
}
