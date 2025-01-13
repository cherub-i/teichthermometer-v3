#include "SensorManager.h"

SensorManager::SensorManager(uint8_t oneWireBus, const DeviceAddress* sensorAddresses, int numberOfSensors)
    : _oneWire(oneWireBus), _sensors(&_oneWire), _sensorAddresses(sensorAddresses), _numberOfSensors(numberOfSensors) {}

void SensorManager::setup() {
    _sensors.begin();
}

void SensorManager::readTemperatures(float* temperatures) {
    _sensors.requestTemperatures();
    for (int i = 0; i < _numberOfSensors; i++) {
        temperatures[i] = _sensors.getTempC(_sensorAddresses[i]);
        if (temperatures[i] == DEVICE_DISCONNECTED_C) {
            Log.errorln("Error reading temperature from sensor %d", i);
        }
    }
}

double SensorManager::round2(double value) {
    return (int)(value * 100 + 0.5) / 100.0;
}
