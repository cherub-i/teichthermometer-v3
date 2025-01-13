#ifndef MQTT_MANAGER_H
#define MQTT_MANAGER_H

#include <Arduino.h>
#include <PubSubClient.h>
#include <ArduinoLog.h>
#include <WiFiClient.h>

class MQTTManager {
public:
    MQTTManager(const char* server, int port, const char* clientId, const char* user, const char* password);
    bool connect();
    bool publish(const char* topic, const char* payload);
    bool publish(const char* topic, const uint8_t* payload, unsigned int plength);
    void disconnect();
    bool isConnected();

private:
    PubSubClient _client;
    WiFiClient _wifiClient;
    const char* _server;
    int _port;
    const char* _clientId;
    const char* _user;
    const char* _password;
};

#endif
