#ifndef BATTERY_MANAGER_H
#define BATTERY_MANAGER_H

#include <Arduino.h>

class BatteryManager {
public:
    BatteryManager(uint8_t batteryPin);
    void setup();
    float getBatteryLevel();
    float getBatteryVoltage();

private:
    uint8_t _batteryPin;
    const float _maxVoltage = 4.2;  // Maximale Batteriespannung
    const float _minVoltage = 3.0;  // Minimale Batteriespannung
    const float _referenceVoltage = 3.3;  // Referenzspannung des ADC
    const int _adcResolution = 4095;  // ADC-Auflösung (12-bit)
};

#endif
