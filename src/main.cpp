#include <Arduino.h>
#include <ArduinoJson.h>
#include <ArduinoLog.h>
#include <DallasTemperature.h>
#include <OneWire.h>
#include <PubSubClient.h>
#include <Wifi.h>

#include "secrets.h"

// Config
#define ONE_WIRE_BUS 4
#define LED_RED 16
#define LED_GREEN 17
#define LED_BLUE 18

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

// Sensor Byte-Adresses
const int kNumberOfSensors = 2;
const DeviceAddress kSensorAdresses[] = {
    {0x28, 0x36, 0x56, 0xC4, 0x17, 0x20, 0x6, 0x53},
    {0x28, 0xBF, 0xE0, 0xCD, 0x17, 0x20, 0x6, 0x6F}};

RTC_DATA_ATTR int bootCount = 0;

// globals
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
StaticJsonDocument<96> jsonOut;
WiFiClient espClient;
PubSubClient mqttClient(espClient);

void read_sensor_data(float* temperatures) {
    sensors.begin();
    sensors.requestTemperatures();
    for (int i = 0; i < kNumberOfSensors; i++) {
        temperatures[i] = sensors.getTempC(kSensorAdresses[i]);
    }
}

double round2(double value) { return (int)(value * 100 + 0.5) / 100.0; }

void setup_serial_and_log() {
    Serial.begin(9600);
    while (!Serial && !Serial.available()) {
    }
    Log.begin(LOG_LEVEL_VERBOSE, &Serial);
}

boolean setup_wifi() {
    int waitTimeIncrementMillis = 500;
    int waitTimeSumMillis = 0;
    int waitTimeMaxMillis = 30 * 1000;

    Log.noticeln("WiFi: connecting to %s ...", kWifiSsid);
    WiFi.disconnect();
    WiFi.setHostname(kHostname);
    WiFi.begin(kWifiSsid, kWifiPassword);
    while (WiFi.status() != WL_CONNECTED) {
        if (waitTimeSumMillis > waitTimeMaxMillis) {
            Log.errorln("... ERROR - no WiFi connection");
            return false;
        }
        delay(waitTimeIncrementMillis);
        waitTimeSumMillis += waitTimeIncrementMillis;
    }
    Log.noticeln("... SUCCESS");
    return true;
}

boolean setup_mqtt() {
    Log.noticeln("MQTT: connecting to %s as user %s with id %s ...",
                 kMqttServer, kMqttUser, kMqttClientId);
    mqttClient.setServer(kMqttServer, kMqttPort);
    mqttClient.connect(kMqttClientId, kMqttUser, kMqttPassword);
    if (mqttClient.connected()) {
        Log.noticeln("... SUCCESS");
        return true;
    } else {
        Log.errorln("MQTT client state: %d", mqttClient.state());
        Log.errorln("MQTT Connection failed");
        return false;
    }
}

void deep_sleep(int sleepTimeSeconds) {
    Log.noticeln("Setting timer to %ds", sleepTimeSeconds);
    esp_sleep_enable_timer_wakeup(sleepTimeSeconds * 1000000);

    Log.noticeln("Starting deep sleep - Byebye ###");
    Serial.flush();
    esp_deep_sleep_start();
}

void setup_led() {
    ledcAttachPin(LED_RED, 1);  // assign RGB led pins to channels
    ledcAttachPin(LED_GREEN, 2);
    ledcAttachPin(LED_BLUE, 3);

    ledcSetup(1, 12000, 8);  // 12 kHz PWM, 8-bit resolution
    ledcSetup(2, 12000, 8);
    ledcSetup(3, 12000, 8);
}

void led_off() {
    ledcWrite(1, 255);
    ledcWrite(2, 255);
    ledcWrite(3, 255);
}

void led_on(uint32_t red, uint32_t green, uint32_t blue) {
    ledcWrite(1, 255 - red);
    ledcWrite(2, 255 - green);
    ledcWrite(3, 255 - blue);
}

void blink_led(int times, uint32_t red, uint32_t green, uint32_t blue) {
    for (int i = 0; i < times; i++) {
        led_on(red, green, blue);
        delay(150);
        led_off();
        delay(100);
    }
}

void setup() {
    setup_led();
    blink_led(1, 0, 255, 0);

    ++bootCount;
    char mqttMessage[256];

    setup_serial_and_log();

    Log.noticeln("### Starting");
    Log.noticeln("Boot count: %d", bootCount);

    // Read sensors
    float temperatures[kNumberOfSensors];
    String changeType;
    read_sensor_data(&temperatures[0]);

    if (!setup_wifi()) {
        blink_led(2, 255, 0, 0);
        deep_sleep(kRetrySleepTimeSeconds);
    }
    blink_led(2, 0, 255, 0);
    delay(1000);

    if (!setup_mqtt()) {
        blink_led(3, 255, 0, 0);
        deep_sleep(kRetrySleepTimeSeconds);
    }
    blink_led(3, 0, 255, 0);

    jsonOut["RSSI"] = WiFi.RSSI();
    for (int i = 0; i < kNumberOfSensors; i++) {
        jsonOut["Temp_" + String(i)] = round2(temperatures[i]);
    }

    size_t n = serializeJson(jsonOut, mqttMessage);
    mqttClient.publish(kMqttTopic, mqttMessage, n);
    Log.noticeln("Sent MQTT Message: %s", mqttMessage);

    blink_led(4, 0, 255, 0);

    deep_sleep(kSleepTimeSeconds);
}

void loop() {
    // put your main code here, to run repeatedly:
}
