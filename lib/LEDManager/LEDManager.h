#ifndef LED_MANAGER_H
#define LED_MANAGER_H

#include <Arduino.h>

class LEDManager {
public:
    LEDManager(uint8_t redPin, uint8_t greenPin, uint8_t bluePin);
    void setup();
    void off();
    void on(uint32_t red, uint32_t green, uint32_t blue);
    void blink(int times, uint32_t red, uint32_t green, uint32_t blue);
    void blinkGreen(int times);
    void blinkRed(int times);

private:
    uint8_t _redPin;
    uint8_t _greenPin;
    uint8_t _bluePin;
    const int _redChannel = 1;
    const int _greenChannel = 2;
    const int _blueChannel = 3;
};

#endif
