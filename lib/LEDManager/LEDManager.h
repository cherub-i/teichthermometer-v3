#ifndef LED_MANAGER_H
#define LED_MANAGER_H

#include <Arduino.h>

enum class LEDMode {
    NONE,   // Alle LEDs deaktiviert
    ERROR,  // Nur Fehlermeldungen
    ALL     // Alle LED-Funktionen aktiv
};

class LEDManager {
   public:
    LEDManager(uint8_t redPin, uint8_t greenPin, uint8_t bluePin,
               LEDMode mode = LEDMode::ALL);
    void setup();
    void off();
    void on(uint32_t red, uint32_t green, uint32_t blue);
    void blink(int times, uint32_t red, uint32_t green, uint32_t blue);

    void blinkInfo(int times);
    void blinkError(int times);

    // Neue Funktionalität
    void setMode(LEDMode mode);
    LEDMode getMode() const;
    bool isEnabled() const;

   private:
    uint8_t _redPin;
    uint8_t _greenPin;
    uint8_t _bluePin;
    LEDMode _mode;
    const int _redChannel = 1;
    const int _greenChannel = 2;
    const int _blueChannel = 3;

    bool _shouldExecute(bool isError = false) const;
};

#endif
