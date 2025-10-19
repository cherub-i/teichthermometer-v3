#include "LEDManager.h"

LEDManager::LEDManager(uint8_t redPin, uint8_t greenPin, uint8_t bluePin,
                       LEDMode mode)
    : _redPin(redPin), _greenPin(greenPin), _bluePin(bluePin), _mode(mode) {}

void LEDManager::setup() {
    ledcAttachPin(_redPin, _redChannel);
    ledcAttachPin(_greenPin, _greenChannel);
    ledcAttachPin(_bluePin, _blueChannel);

    ledcSetup(_redChannel, 12000, 8);
    ledcSetup(_greenChannel, 12000, 8);
    ledcSetup(_blueChannel, 12000, 8);
}

void LEDManager::off() {
    if (_shouldExecute()) {
        ledcWrite(_redChannel, 255);
        ledcWrite(_greenChannel, 255);
        ledcWrite(_blueChannel, 255);
    }
}

void LEDManager::on(uint32_t red, uint32_t green, uint32_t blue) {
    if (_shouldExecute()) {
        ledcWrite(_redChannel, 255 - red);
        ledcWrite(_greenChannel, 255 - green);
        ledcWrite(_blueChannel, 255 - blue);
    }
}

void LEDManager::blink(int times, uint32_t red, uint32_t green, uint32_t blue) {
    if (_shouldExecute()) {
        for (int i = 0; i < times; i++) {
            ledcWrite(_redChannel, 255 - red);
            ledcWrite(_greenChannel, 255 - green);
            ledcWrite(_blueChannel, 255 - blue);
            delay(150);
            ledcWrite(_redChannel, 255);
            ledcWrite(_greenChannel, 255);
            ledcWrite(_blueChannel, 255);
            delay(100);
        }
    }
}

// Neue semantische Methoden
void LEDManager::blinkInfo(int times) {
    if (_shouldExecute(false)) {
        blink(times, 0, 255, 0);
    }
}

void LEDManager::blinkError(int times) {
    if (_shouldExecute(true)) {
        blink(times, 255, 0, 0);
    }
}

void LEDManager::setMode(LEDMode mode) { _mode = mode; }

LEDMode LEDManager::getMode() const { return _mode; }

bool LEDManager::_shouldExecute(bool isError) const {
    switch (_mode) {
        case LEDMode::NONE:
            return false;
        case LEDMode::ERROR:
            return isError;
        case LEDMode::ALL:
            return true;
        default:
            return false;
    }
}
