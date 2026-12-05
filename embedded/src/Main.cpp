#include "ComplementaryFilter.hpp"
#include "IMU.hpp"
#include "MQTT.hpp"
#include "Motor.hpp"
#include "Vector.hpp"
#include <Arduino.h>
#include <HardwareSerial.h>
#include <SCServo.h>
#include <SMS_STS.h>
#include <WiFi.h>
#include <WiFiType.h>
#include <algorithm>
#include <cmath>
#include <esp32-hal.h>

extern SMS_STS st; // Servo bus

// PID that only trims the last few degrees. The servo does the big move itself;
// the PID waits until it is close, then removes the small leftover error.
struct PID {
  float kp, ki, kd;
  float ierror = 0;      // running total of error (I part)
  float lastInput = 0;   // last measured angle (D part)
  bool first = true;     // no lastInput yet: skip D once
  float deadband = 0.2f; // errors smaller than this count as 0 (servo step = 0.09 deg)
  float window = 5.0F;
  float maxCorr = 3.0F; // never add more than this many degrees

  PID(float p, float i, float d) : kp(p), ki(i), kd(d) {}

  float compute(float input, float setPoint, float dt) {
    float error = setPoint - input;
    if (fabsf(error) > window) { // still travelling: no correction, no memory build-up
      reset();
      return 0;
    }
    if (fabsf(error) < deadband) {
      error = 0;
    }

    float iLimit = ki > 0 ? maxCorr / ki : 0; // I alone can't exceed maxCorr
    ierror = std::clamp(ierror + (error * dt), -iLimit, iLimit);
    float dInput = first ? 0.0F : (input - lastInput) / dt; // D on the measurement, not the error
    first = false;
    lastInput = input;
    float out = (kp * error) + (ki * ierror) - (kd * dInput);
    return std::clamp(out, -maxCorr, maxCorr);
  }

  void reset() {
    ierror = 0;
    first = true;
  }
};

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {
  }

  st.IOTimeOut = 10; // wait 10 ms (not 100) for a servo that does not answer
  int res{motorsBegin()};
  if (res != 0) {
    return;
  }

  // Setup: calls the mqtt server and designated port in MQTT.cpp
  setupWifi();
  client.setServer(MQTT_SERVER, MQTT_PORT);
  client.setCallback(callback);

  if (WiFi.status() != WL_CONNECTED) {
    setupWifi();
  }
  if (!client.connected()) {
    reconnect();
  }
}

namespace {

unsigned long last;
float dt; // In seconds!

PID yawPid{0.03F, 0.0F, 0.0F};
PID pitchPid{0.03F, 0.0F, 0.0F};

Imu imu{Vec3f{4.5263, 5.8273, -3.0253}, Vec3f{-7.7576, -510.4148, 91.7549},
        Vec3f{1.0080, -1.0080, 0.9991}};
ComplementaryFilter filter;

} // namespace

void loop() {
  // Loop frequency restriction
  unsigned long now{micros()};
  if (now < last + 100'000) {
    return;
  }
  dt = static_cast<float>(now - last) / 1e6F;
  last = now;

  if (!client.connected()) {
    reconnect();
  }
  client.loop();
  while (static_cast<bool>(espClient.available())) {
    client.loop();
  }

  if (!newTarget) {
    return;
  }
  newTarget = false;
  int yawPos{st.ReadPos(SERVO1)};
  int pitchPos{st.ReadPos(SERVO2)};
  if (yawPos == -1 || pitchPos == -1) {
    return;
  }
  float encoderYaw{MAPPER1.toAngle(static_cast<short>(yawPos))};
  float encoderPitch{MAPPER2.toAngle(static_cast<short>(pitchPos))};

  // targetYaw and targetPitch is screen's angle. Add it to the true angle and move there.
  int res{movePos(encoderYaw + targetYaw, encoderPitch + targetPitch)};
  if (res != 0) {
    return;
  }
}
