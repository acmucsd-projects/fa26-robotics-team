#include <Arduino.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <WiFiClient.h>

extern WiFiClient espClient;
extern PubSubClient client;
extern float targetYaw;
extern float targetPitch;
extern bool newTarget;

// EMQX Public Broker settings
constexpr const char *MQTT_SERVER{"broker.emqx.io"};
constexpr int MQTT_PORT{1883};
constexpr const char *SUBS_TOPIC{"gimbal/commands"};

void callback(char *topic, byte *payload, unsigned int length) noexcept;

// Wifi Setup
void setupWifi() noexcept;

void reconnect() noexcept;
