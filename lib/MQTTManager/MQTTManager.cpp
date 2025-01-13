#include "MQTTManager.h"

MQTTManager::MQTTManager(const char* server, int port, const char* clientId, const char* user, const char* password)
    : _server(server), _port(port), _clientId(clientId), _user(user), _password(password) {
    _client.setClient(_wifiClient);
    _client.setServer(_server, _port);
}

bool MQTTManager::connect() {
    Log.noticeln("MQTT: connecting to %s as user %s with id %s ...", _server, _user, _clientId);
    if (_client.connect(_clientId, _user, _password)) {
        Log.noticeln("... SUCCESS");
        return true;
    } else {
        Log.errorln("MQTT client state: %d", _client.state());
        Log.errorln("MQTT Connection failed");
        return false;
    }
}

bool MQTTManager::publish(const char* topic, const char* payload) {
    return _client.publish(topic, payload);
}

bool MQTTManager::publish(const char* topic, const uint8_t* payload, unsigned int plength) {
    return _client.publish(topic, payload, plength);
}

void MQTTManager::disconnect() {
    _client.disconnect();
    Log.noticeln("MQTT disconnected");
}

bool MQTTManager::isConnected() {
    return _client.connected();
}
