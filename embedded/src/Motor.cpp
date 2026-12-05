#include "Motor.hpp"
#include <Arduino.h>
#include <HardwareSerial.h>
#include <SCServo.h>
#include <SMS_STS.h>
#include <Wire.h>
#include <esp32-hal.h>

SMS_STS st;

namespace {
constexpr int SERVO_RX{15};
constexpr int SERVO_TX{16};
constexpr int SPEED{4000};
constexpr int MAX_CURR{8};
} // namespace

int movePos(float yaw, float pitch) {
  // WritePosEx return 1 on success, not 0, so invert it.
  int res{1 - st.WritePosEx(SERVO1, MAPPER1.toPos(yaw), SPEED, 50)};
  if (res != 0) {
    return res;
  }
  // res = 1 - st.WritePosEx(SERVO2, MAPPER2.toPos(pitch), SPEED, 50);
  // if (res != 0) {
  //   return res;
  // }
  return 0;
}

int motorsBegin() {
  Serial.begin(115200);
  Serial1.begin(1000000, SERIAL_8N1, SERVO_RX, SERVO_TX);
  st.pSerial = &Serial1;
  delay(50);

  // Ping servos first to verify communication before moving
  for (int id : {SERVO1, SERVO2}) {
    if (st.Ping(id) == id) {
      Serial.print("Found servo ID: ");
      Serial.println(id);
    } else {
      Serial.print("Error finding servo ID: ");
      Serial.println(id);
      return 1;
    }
  }

  // Smooth calibration sweep
  for (int i{-100}; i <= 100; ++i) {
    int res{movePos(static_cast<float>(i) * 0.9F, static_cast<float>(i) * 0.45F)};
    if (res != 0) {
      return res;
    }
    delay(15);
  }

  // Return to center and wait for settle
  int res{movePos(0.0F, 0.0F)};
  if (res != 0) {
    return res;
  }
  delay(1000);

  return 0;
}
