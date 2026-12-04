#include <Arduino.h>
#include "mqtt.cpp"
#include "motor.hpp"   // MovePos, motorsBegin
#include "SCServo.h"
extern SMS_STS st;       // servo bus object from motor.cpp

// NEW: servo limits, in degrees from centre (match motor.cpp's MovePos)
constexpr float PAN_LIMIT_DEG = 90.0f;   // pan (yaw):   -90 to +90
constexpr float TILT_LIMIT_DEG = 45.0f;  // tilt (pitch): -45 to +45

// NEW: where we want to look, in degrees (0 = straight ahead and level)
float panTargetDeg = 0;
float tiltTargetDeg = 0;

// Where the servos report they are, in degrees (read with st.ReadPos)
float panActualDeg = 0;
float tiltActualDeg = 0;

// NEW: PID for tilt (one copy, keeps its own memory)
struct PID {
  float kp, ki, kd;
  float ierror = 0;      // running total of error (I part)
  float deadband = 0.2f; // errors smaller than this count as 0 (servo step = 0.09 deg)
  float lastError = 0;   // error from the previous update (D part)
  bool first = true;     // no lastError yet: skip D once (avoids a kick)

  PID(float p, float i, float d) : kp(p), ki(i), kd(d) {}

  float computePID(float input, float setPoint, float dt) {
    float error = setPoint - input;
    if (fabsf(error) < deadband) error = 0;                    // stop tiny back-and-forth
    ierror = constrain(ierror + error * dt, -5.0f, 5.0f);      // stop I growing forever
    float derror = first ? 0.0f : (error - lastError) / dt;
    first = false;
    lastError = error;
    return kp * error + ki * ierror + kd * derror;
  }

  void reset() { ierror = 0; lastError = 0; first = true; }
};
PID panPid{0.3f, 0.5f, 0.0f};      // kp, ki, kd for servo-position feedback
constexpr float PAN_SIGN = 1.0f;
float panCorrDeg = 0;              // latest PID correction

PID tiltPid{0.3f, 0.5f, 0.0f};     // kp, ki, kd for servo-position feedback
constexpr float TILT_SIGN = 1.0f;  //  flip to -1 if tilt corrects the wrong way
float tiltCorrDeg = 0;
float panCmdDeg = 0;               // the command for the servos, inside the limits
float tiltCmdDeg = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {
  }

  st.IOTimeOut = 10;   // wait 10 ms (not 100) for a servo that does not answer
  motorsBegin();

  // Setup: calls the mqtt server and designated port in MQTT.cpp
  setup_wifi();
  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(callback);
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    setup_wifi();
  }
  if (!client.connected()) {
    reconnect();
  }
  client.loop();
  while (espClient.available()) {
    client.loop();
  }

  // CHANGED: a new MQTT target now sets where we WANT to look.
  // the PID below makes each servo actually reach that angle (e.g. against load or sag).
  if (newTarget) {
    newTarget = false;
    panTargetDeg = constrain(targetYaw, -PAN_LIMIT_DEG, PAN_LIMIT_DEG);        // NEW
    tiltTargetDeg = constrain(targetPitch, -TILT_LIMIT_DEG, TILT_LIMIT_DEG);   // NEW
    if (fabsf(panTargetDeg - panCmdDeg) > 5.0f) panPid.reset();      // big new goal,
    if (fabsf(tiltTargetDeg - tiltCmdDeg) > 5.0f) tiltPid.reset();  // forget the old one
  }

  uint32_t now = micros();

  // every 10 ms, the PID compares wanted angle with the servo's own position,
  // adds the fix, keeps it inside the limits and moves both servos.
  static uint32_t lastPidUs = micros();
  float pidDt = (now - lastPidUs) / 1e6f;   // seconds since the last PID update
  if (pidDt >= 0.01f) {                     // 10 ms = 100 times a second
    lastPidUs = now;
    // Ask each servo where it is (-1 = no reply). Steps -> degrees, same maths as MovePos.
    int panPos = st.ReadPos(1);
    int tiltPos = st.ReadPos(2);
    if (panPos != -1) panActualDeg = (panPos - 2048) * 90.0f / 1024.0f;
    if (tiltPos != -1) tiltActualDeg = (tiltPos - 2437) * 45.0f / 512.0f;
    if (pidDt < 0.1f) {           
      if (panPos != -1)    // skip an axis whose servo did not answer
        panCorrDeg = PAN_SIGN * panPid.computePID(panActualDeg, panTargetDeg, pidDt);
      if (tiltPos != -1)
        tiltCorrDeg = TILT_SIGN * tiltPid.computePID(tiltActualDeg, tiltTargetDeg, pidDt);
    }
    panCmdDeg = constrain(panTargetDeg+panCorrDeg, -PAN_LIMIT_DEG, PAN_LIMIT_DEG);
    tiltCmdDeg = constrain(tiltTargetDeg + tiltCorrDeg, -TILT_LIMIT_DEG, TILT_LIMIT_DEG);
    MovePos(panCmdDeg, tiltCmdDeg);
  }

  // Print at most every 200 ms so serial doesn't slow the loop down.
//   static unsigned long lastPrint = 0;
//   if (millis() - lastPrint >= 200) {
//     lastPrint = millis();
//     Serial.printf("pan target %6.1f actual %6.1f   tilt target %6.1f actual %6.1f\n",
//                   panTargetDeg, panActualDeg, tiltTargetDeg, tiltActualDeg);
//   }
}