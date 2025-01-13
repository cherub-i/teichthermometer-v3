#include "BatteryManager.h"

BatteryManager::BatteryManager(uint8_t batteryPin) : _batteryPin(batteryPin) {}

void BatteryManager::setup() {
    pinMode(_batteryPin, INPUT);
}

float BatteryManager::getBatteryLevel() {
    float voltage = getBatteryVoltage();
    float level = (voltage - _minVoltage) / (_maxVoltage - _minVoltage) * 100.0;
    return constrain(level, 0.0, 100.0);
}

float BatteryManager::getBatteryVoltage() {
    int adcValue = analogRead(_batteryPin);
    float voltage = (adcValue / static_cast<float>(_adcResolution)) * _referenceVoltage;
    return voltage;
}
