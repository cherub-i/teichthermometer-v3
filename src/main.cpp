#include <Arduino.h>
#include <ArduinoJson.h>
#include <ArduinoLog.h>
#include <esp_task_wdt.h>

#include "BatteryManager.h"
#include "DataManager.h"
#include "LEDManager.h"
#include "MQTTManager.h"
#include "SensorManager.h"
#include "WifiManager.h"
#include "secrets.h"

// Config
#define ONE_WIRE_BUS 4
#define BATTERY_VOLTAGE_ADC 35
#define LED_RED 16
#define LED_GREEN 17
#define LED_BLUE 18

#define WDT_TIMEOUT 60  // Watchdog-Timeout in Sekunden

#ifndef SECRETS_H
// WIFI access
const char* kHostname = "<hostname>";
const char* kWifiSsid = "<wifi-ssid>";
const char* kWifiPassword = "<wifi-pwd>>";

// MQTT access
const char* kMqttServer = "<mqtt.server.com>";
const int kMqttPort = 1883;
const char* kMqttClientId = "<client-id>";
const char* kMqttUser = "<user-name>";
const char* kMqttPassword = "<user-password>";
const char* kMqttTopic = "<topic/subtopic>";
#endif

// Energy saving
const boolean kDevelopmentMode = true;
const int kSleepTimeSeconds = (kDevelopmentMode) ? 10 : 10 * 60;
const int kRetrySleepTimeSeconds = 3;

// Sensor Byte-Adresses
const int kNumberOfSensors = 2;
const DeviceAddress kSensorAdresses[] = {
    {0x28, 0x36, 0x56, 0xC4, 0x17, 0x20, 0x6, 0x53},
    {0x28, 0xBF, 0xE0, 0xCD, 0x17, 0x20, 0x6, 0x6F}};

RTC_DATA_ATTR int bootCount = 0;
RTC_DATA_ATTR int lastResetReason = 0;

// globals
LEDManager ledManager(LED_RED, LED_GREEN, LED_BLUE);
BatteryManager batteryManager(BATTERY_VOLTAGE_ADC);
SensorManager sensorManager(ONE_WIRE_BUS, kSensorAdresses, kNumberOfSensors);
DataManager dataManager(kNumberOfSensors);
WifiManager wifiManager(kWifiSsid, kWifiPassword, kHostname);
MQTTManager mqttManager(kMqttServer, kMqttPort, kMqttClientId, kMqttUser,
                        kMqttPassword);

void log_reset_reason() {
    esp_reset_reason_t reason = esp_reset_reason();
    if (reason == ESP_RST_TASK_WDT) {
        Log.errorln("System wurde durch Watchdog-Timer zurückgesetzt!");
        lastResetReason = ESP_RST_TASK_WDT;
    } else {
        lastResetReason = reason;
    }
    Log.noticeln("Letzter Reset-Grund: %d", lastResetReason);
}

void setup_serial_and_log() {
    Serial.begin(9600);
    while (!Serial && !Serial.available()) {
    }
    Log.begin(LOG_LEVEL_VERBOSE, &Serial);
}

void deep_sleep(int sleepTimeSeconds) {
    Log.noticeln("Setting timer to %ds", sleepTimeSeconds);
    esp_sleep_enable_timer_wakeup(sleepTimeSeconds * 1000000);

    Log.noticeln("Deactivating watchdog timer");
    esp_task_wdt_delete(NULL);  // Watchdog deaktivieren vor dem Schlafengehen

    Log.noticeln("Starting deep sleep - Byebye ###");
    Serial.flush();
    esp_deep_sleep_start();
}

void setup() {
    ledManager.setup();
    ledManager.blinkGreen(1);

    ++bootCount;
    char mqttMessage[256];

    setup_serial_and_log();

    Log.noticeln("### Starting");
    Log.noticeln("Boot count: %d", bootCount);
    log_reset_reason();

    // Watchdog-Timer initialisieren
    esp_task_wdt_init(WDT_TIMEOUT,
                      true);  // true für Panic-Modus (Reset bei Timeout)
    esp_task_wdt_add(NULL);   // Aktuellen Task (CPU 0) zum Watchdog hinzufügen

    sensorManager.setup();
    float temperatures[kNumberOfSensors];
    bool sensorsConnected = sensorManager.readTemperatures(temperatures);
    esp_task_wdt_reset();  // Watchdog "füttern"

    batteryManager.setup();

    if (!wifiManager.connect()) {
        ledManager.blinkRed(2);
        deep_sleep(kRetrySleepTimeSeconds);
    }
    ledManager.blinkGreen(2);
    delay(200);
    esp_task_wdt_reset();  // Watchdog "füttern" nach erfolgreicher
                           // WiFi-Verbindung

    if (!mqttManager.connect()) {
        ledManager.blinkRed(3);
        deep_sleep(kRetrySleepTimeSeconds);
    }
    ledManager.blinkGreen(3);
    esp_task_wdt_reset();  // Watchdog "füttern" nach erfolgreicher
                           // MQTT-Verbindung

    // Daten sammeln
    if (sensorsConnected) {
        for (int i = 0; i < kNumberOfSensors; i++) {
            dataManager.setTemperature(i, temperatures[i]);
        }
    } else {
        Log.errorln("One or more sensors disconnected. Not sending temperature data.");
        // Optionally, you can set a special value or flag in dataManager to indicate sensor error
        // dataManager.setTemperatureError();
    }
    dataManager.setBattery(batteryManager.getBatteryLevel());
    dataManager.setRSSI(wifiManager.getRSSI());

    // JSON-String erstellen
    String jsonString = dataManager.getJsonString();

    // MQTT-Nachricht senden
    if (mqttManager.publish(kMqttTopic, jsonString.c_str())) {
        Log.noticeln("Sent MQTT Message: %s", jsonString.c_str());
    } else {
        Log.errorln("Failed to send MQTT message");
    }

    mqttManager.disconnect();
    wifiManager.disconnect();

    ledManager.blinkGreen(4);

    deep_sleep(kSleepTimeSeconds);
}

void loop() {
    // Diese Funktion sollte nie erreicht werden, da wir in den Deep Sleep gehen
    deep_sleep(kRetrySleepTimeSeconds);
}
