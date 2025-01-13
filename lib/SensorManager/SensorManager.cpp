#include "SensorManager.h"

SensorManager::SensorManager(uint8_t oneWireBus,
                             const DeviceAddress* sensorAddresses,
                             int numberOfSensors)
    : _oneWire(oneWireBus),
      _sensors(&_oneWire),
      _sensorAddresses(sensorAddresses),
      _numberOfSensors(numberOfSensors) {}

void SensorManager::setup() { _sensors.begin(); }

bool SensorManager::readTemperatures(float* temperatures) {
    _sensors.requestTemperatures();
    bool allSensorsConnected = true;

    for (int i = 0; i < _numberOfSensors; i++) {
        float temp = _sensors.getTempC(_sensorAddresses[i]);
        if (temp == DEVICE_DISCONNECTED_C) {
            Log.errorln("Error reading temperature from sensor %d", i);
            allSensorsConnected = false;
        }
        temperatures[i] = temp;
    }

    return allSensorsConnected;
}
