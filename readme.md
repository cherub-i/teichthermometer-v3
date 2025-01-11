# Teichthermometer v3
This is an ESP32 based IoT application, written in C++. The goal is to collect temperatures and transfer them as MQTT messages.
Ideally, the application is so energy friendly, that it can be run off a battery with solar panels to charge that battery.
Temperatures are measured with two DS18X20 sensors.

## Learnings

- tbd.

## Hardware

### MCU ESP 32

https://www.ezsbc.com/product/esp32-breakout-and-development-board/

Identification of the current ESP Board in WIFI Logs:

- MAC `94:B9:7E:56:B0:0C`
- MAC `94:B9:7E:55:BC:D4` (for 2nd development board)

### DS18X20 temperature sensors

Addresses of my sensors are [see chapter "Getting the DS18B20 Sensor Address"](https://randomnerdtutorials.com/esp32-multiple-ds18b20-temperature-sensors/) (check the GPIO pin):

- `28 36 56 C4 17 20 6 53`
- `28 BF E0 CD 17 20 6 6F`


## Resources

- hardware
  - microprocessor
    - https://www.ezsbc.com/product/esp32-breakout-and-development-board/
    - solar power setup
      - https://randomnerdtutorials.com/power-esp32-esp8266-solar-panels-battery-level-monitoring/
- programming
  - deep sleep: https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/system/sleep_modes.html
  - DS18B20s on ESP32: https://lastminuteengineers.com/multiple-ds18b20-esp32-web-server-tutorial/
- eventual future inputs (not yet incorporated into the project)
  - https://www.youtube.com/watch?v=5JIJO1swQPE
