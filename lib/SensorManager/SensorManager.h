#ifndef SENSOR_MANAGER_H
#define SENSOR_MANAGER_H

#include <Arduino.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <ArduinoLog.h>

class SensorManager {
public:
    SensorManager(uint8_t oneWireBus, const DeviceAddress* sensorAddresses, int numberOfSensors);
    void setup();
    bool readTemperatures(float* temperatures);

private:
    OneWire _oneWire;
    DallasTemperature _sensors;
    const DeviceAddress* _sensorAddresses;
    int _numberOfSensors;
};

#endif
