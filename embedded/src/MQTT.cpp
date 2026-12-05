#include "MQTT.hpp"
#include <Arduino.h>
#include <HardwareSerial.h>
#include <PubSubClient.h>
#include <WString.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <WiFiType.h>
#include <esp32-hal.h>

WiFiClient espClient;
PubSubClient client{espClient};
float targetYaw{};
float targetPitch{};
bool newTarget{};

namespace {
// Wi-Fi (hotspot) credentials

} // namespace

void callback(char * /*topic*/, byte *payload, unsigned int length) noexcept {
  String msg;
  msg.reserve(length);
  for (unsigned int i = 0; i < length; i++) {
    msg += (char)payload[i];
  }

  int commaIdx{msg.indexOf(',')};

  if (commaIdx == -1) {
    Serial.println("Invalid payload: missing comma");
    return;
  }
  targetYaw = msg.substring(0, commaIdx).toFloat();
  targetPitch = msg.substring(commaIdx + 1).toFloat();
  newTarget = true;
  Serial.printf("got %s -> yaw %.2f pitch %.2f\n", msg.c_str(), targetYaw, targetPitch);
}

// Wifi Setup
void setupWifi() noexcept {
  Serial.print("connecting it brochacho");

  WiFi.disconnect(true);
  WiFiClass::mode(WIFI_STA);

  WiFi.begin(HOTSPOT_USRNAME, HOTSPOT_PASSWD);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500); // Makes sure it doesn't spam "." rapidly
    Serial.print(".");
  }

  Serial.println("\nWifi is connected dude, IP: ");
  Serial.println(WiFi.localIP());
}

void reconnect() noexcept {
  while (!client.connected()) {
    Serial.print("Connecting to EMQX...");
    String clientId = "ESP32S3-" + String(random(0xffff), 16);

    if (client.connect(clientId.c_str())) {
      Serial.println("connected");
      client.subscribe(SUBS_TOPIC);
    } else {
      Serial.print("failed, rc=");
      Serial.print(client.state());
      Serial.println("Retrying in 5s");
      delay(5000);
    }
  }
}
