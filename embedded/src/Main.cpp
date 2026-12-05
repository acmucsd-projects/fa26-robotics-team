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
#include <cmath>
#include <esp32-hal.h>

extern SMS_STS st; // servo bus object from motor.cpp

// NEW: servo limits, in degrees from centre (match motor.cpp's MovePos)
constexpr float PAN_LIMIT_DEG = 90.0F;  // pan (yaw):   -90 to +90
constexpr float TILT_LIMIT_DEG = 45.0F; // tilt (pitch): -45 to +45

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

  float computePID(float input, float setPoint, float dt) {
    float error = setPoint - input;
    if (fabsf(error) > window) { // still travelling: no correction, no memory build-up
      reset();
      return 0;
    }
    if (fabsf(error) < deadband) {
      error = 0;
    }

    float iLimit = ki > 0 ? maxCorr / ki : 0; // I alone can't exceed maxCorr
    ierror = constrain(ierror + (error * dt), -iLimit, iLimit);
    float dInput = first ? 0.0F : (input - lastInput) / dt; // D on the measurement, not the error
    first = false;
    lastInput = input;
    float out = (kp * error) + (ki * ierror) - (kd * dInput);
    return constrain(out, -maxCorr, maxCorr);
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
  motorsBegin();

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
float dt;
PID panPid{0.1F, 0.0F, 0.0F}; // kp, ki, kd for servo-position feedback
constexpr float PAN_SIGN = 1.0F;

PID tiltPid{0.3F, 0.5F, 0.0F};    // kp, ki, kd for servo-position feedback
constexpr float TILT_SIGN = 1.0F; //  flip to -1 if tilt corrects the wrong way

Imu imu{Vec3f{4.5263, 5.8273, -3.0253}, Vec3f{-7.7576, -510.4148, 91.7549},
        Vec3f{1.0080, -1.0080, 0.9991}};
ComplementaryFilter filter;
} // namespace

void loop() {
  // Loop frequency restriction
  unsigned long now{micros()};
  if (now < last + 50'000) {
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

  // CHANGED: a new MQTT target now sets where we WANT to look.
  // the PID below makes each servo actually reach that angle (e.g. against load or sag).

  // Ask each servo where it is (-1 = no reply). Steps -> degrees, same maths as MovePos.
  int panPos = st.ReadPos(1);
  int tiltPos = st.ReadPos(2);
  if (panPos == -1 || tiltPos == 1) {
    return;
  }
  float encoderPan{static_cast<float>(panPos - 2048) * 90.0F / 1024.0F};
  float encoderTilt{static_cast<float>(tiltPos - 2437) * 45.0F / 512.0F};
  Vec3f gyro;
  Vec3f accel;
  imu.read(gyro, accel);
  filter.update(gyro, accel, encoderPan, encoderTilt, dt);
  float panCmdDeg{panPid.computePID(filter.pan, targetYaw, dt)};
  // float tiltCmdDeg{tiltPid.computePID(filter.tilt, targetPitch, dt)};
  MovePos(constrain(targetYaw + (PAN_SIGN * panCmdDeg), -PAN_LIMIT_DEG, PAN_LIMIT_DEG), 0.0F);
}
