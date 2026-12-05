#include <Arduino.h>
#include <PubSubClient.h>
#include <WiFi.h>

extern WiFiClient espClient;
extern PubSubClient client;
extern float targetYaw;
extern float targetPitch;

// EMQX Public Broker settings
constexpr const char *MQTT_SERVER = "broker.emqx.io";
constexpr int MQTT_PORT = 1883;
constexpr const char *SUBS_TOPIC = "gimbal/commands";

void callback(char *topic, byte *payload, unsigned int length);

// Wifi Setup
void setupWifi();

void reconnect();
