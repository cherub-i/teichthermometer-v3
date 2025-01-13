#include "WifiManager.h"

WifiManager::WifiManager(const char* ssid, const char* password, const char* hostname)
    : _ssid(ssid), _password(password), _hostname(hostname) {}

bool WifiManager::connect(int maxWaitTimeMillis) {
    int waitTimeIncrementMillis = 500;
    int waitTimeSumMillis = 0;

    Log.noticeln("WiFi: connecting to %s ...", _ssid);
    WiFi.disconnect();
    WiFi.setHostname(_hostname);
    WiFi.begin(_ssid, _password);
    
    while (WiFi.status() != WL_CONNECTED) {
        if (waitTimeSumMillis > maxWaitTimeMillis) {
            Log.errorln("... ERROR - no WiFi connection");
            return false;
        }
        delay(waitTimeIncrementMillis);
        waitTimeSumMillis += waitTimeIncrementMillis;
    }
    
    Log.noticeln("... SUCCESS");
    Log.noticeln("IP address: %s", WiFi.localIP().toString().c_str());
    return true;
}

void WifiManager::disconnect() {
    WiFi.disconnect();
    Log.noticeln("WiFi disconnected");
}

int WifiManager::getRSSI() {
    return WiFi.RSSI();
}

IPAddress WifiManager::getLocalIP() {
    return WiFi.localIP();
}
