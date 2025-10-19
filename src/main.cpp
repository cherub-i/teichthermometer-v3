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
const boolean kDevelopmentMode = false;
const int kSleepTimeSeconds = (kDevelopmentMode) ? 10 : 10 * 60;
const int kRetrySleepTimeSeconds = 3;

// LED Signaling
const LEDMode kLedMode = (kDevelopmentMode) ? LEDMode::ALL : LEDMode::ERROR;

// Sensor Byte-Adresses
const int kNumberOfSensors = 2;
const DeviceAddress kSensorAdresses[] = {
    {0x28, 0x36, 0x56, 0xC4, 0x17, 0x20, 0x6, 0x53},
    {0x28, 0xBF, 0xE0, 0xCD, 0x17, 0x20, 0x6, 0x6F}};

RTC_DATA_ATTR int bootcount = 0;
RTC_DATA_ATTR int lastResetReason = 0;

// globals
LEDManager ledManager(LED_RED, LED_GREEN, LED_BLUE, kLedMode);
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
    ledManager.blinkInfo(1);

    ++bootcount;
    char mqttMessage[256];

    setup_serial_and_log();

    Log.noticeln("### Starting");
    Log.noticeln("Boot count: %d", bootcount);
    log_reset_reason();

    // Watchdog-Timer initialisieren
    esp_task_wdt_init(WDT_TIMEOUT,
                      true);  // true für Panic-Modus (Reset bei Timeout)
    esp_task_wdt_add(NULL);   // Aktuellen Task (CPU 0) zum Watchdog hinzufügen

    sensorManager.setup();
    float temperatures[kNumberOfSensors];
    bool temperaturesAvailable = sensorManager.readTemperatures(temperatures);
    esp_task_wdt_reset();  // Watchdog "füttern"

    batteryManager.setup();

    if (!wifiManager.connect()) {
        ledManager.blinkError(2);
        deep_sleep(kRetrySleepTimeSeconds);
    }
    ledManager.blinkInfo(2);
    delay(200);
    esp_task_wdt_reset();  // Watchdog "füttern" nach erfolgreicher
                           // WiFi-Verbindung

    if (!mqttManager.connect()) {
        ledManager.blinkError(3);
        deep_sleep(kRetrySleepTimeSeconds);
    }
    ledManager.blinkInfo(3);
    esp_task_wdt_reset();  // Watchdog "füttern" nach erfolgreicher
                           // MQTT-Verbindung

    // Daten sammeln
    dataManager.setBootcount(bootcount);
    if (temperaturesAvailable) {
        ledManager.blinkInfo(4);
        for (int i = 0; i < kNumberOfSensors; i++) {
            dataManager.setTemperature(i, temperatures[i]);
        }
    } else {
        ledManager.blinkError(4);
        Log.errorln(
            "One or more sensors disconnected. Not sending temperature data.");
    }
    dataManager.setBattery(batteryManager.getBatteryLevel());
    dataManager.setRSSI(wifiManager.getRSSI());

    // JSON-String erstellen
    String jsonString = dataManager.getJsonString();

    // MQTT-Nachricht senden
    if (mqttManager.publish(kMqttTopic, jsonString.c_str())) {
        ledManager.blinkInfo(5);
        Log.noticeln("Sent MQTT Message: %s", jsonString.c_str());
    } else {
        ledManager.blinkError(5);
        Log.errorln("Failed to send MQTT message");
    }

    mqttManager.disconnect();
    wifiManager.disconnect();

    ledManager.blinkInfo(6);

    deep_sleep(kSleepTimeSeconds);
}

void loop() {
    // Diese Funktion sollte nie erreicht werden, da wir in den Deep Sleep gehen
    deep_sleep(kRetrySleepTimeSeconds);
}
