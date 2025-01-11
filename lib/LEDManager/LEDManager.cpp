#include "LEDManager.h"

LEDManager::LEDManager(uint8_t redPin, uint8_t greenPin, uint8_t bluePin)
    : _redPin(redPin), _greenPin(greenPin), _bluePin(bluePin) {}

void LEDManager::setup() {
    ledcAttachPin(_redPin, _redChannel);
    ledcAttachPin(_greenPin, _greenChannel);
    ledcAttachPin(_bluePin, _blueChannel);

    ledcSetup(_redChannel, 12000, 8);
    ledcSetup(_greenChannel, 12000, 8);
    ledcSetup(_blueChannel, 12000, 8);
}

void LEDManager::off() {
    ledcWrite(_redChannel, 255);
    ledcWrite(_greenChannel, 255);
    ledcWrite(_blueChannel, 255);
}

void LEDManager::on(uint32_t red, uint32_t green, uint32_t blue) {
    ledcWrite(_redChannel, 255 - red);
    ledcWrite(_greenChannel, 255 - green);
    ledcWrite(_blueChannel, 255 - blue);
}

void LEDManager::blink(int times, uint32_t red, uint32_t green, uint32_t blue) {
    for (int i = 0; i < times; i++) {
        on(red, green, blue);
        delay(150);
        off();
        delay(100);
    }
}

void LEDManager::blinkGreen(int times) { blink(times, 0, 255, 0); }

void LEDManager::blinkRed(int times) { blink(times, 255, 0, 0); }
