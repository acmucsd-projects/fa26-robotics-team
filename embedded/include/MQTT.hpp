#include <Arduino.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <motor.hpp>

extern WiFiClient espClient;
extern PubSubClient client;
extern float targetYaw;
extern float targetPitch;

// EMQX Public Broker settings
constexpr const char *mqtt_server = "broker.emqx.io";
constexpr int mqtt_port = 1883;
constexpr const char *subscribe_topic = "gimbal/commands";


void callback(char *topic, byte *payload, unsigned int length);

// Wifi Setup
void setup_wifi();

void reconnect();
