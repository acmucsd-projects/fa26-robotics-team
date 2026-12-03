#include "ComplimentaryFilter.hpp"
#include "IMU.hpp"
#include <Arduino.h>
#include "mqtt.cpp"

Imu imu({31.57, -498.17, 91.18}, {1.0106, 1.0074, 0.9943});
ComplementaryFilter filter;

// servo limits, in degrees from centre (match motor.cpp's MovePos)
constexpr float PAN_LIMIT_DEG = 90.0f;   // pan (yaw):   -90 to +90
constexpr float TILT_LIMIT_DEG = 45.0f;  // tilt (pitch): -45 to +45

// where we want to look, in degrees 
float panTargetDeg = 0;
float tiltTargetDeg = 0;

// Setpoint moves toward the target, so a new target mid-move redirects from where it is
float panSetDeg = 0;
float tiltSetDeg = 0;
constexpr float MAX_STEP_DEG = 2.0f;

// NEW: PID for tilt (one copy, keeps its own memory)
struct PID {
  float kp, ki, kd;
  float ierror = 0;      // running total of error (I part)
  float lastError = 0;   // error from the previous update (D part)
  bool first = true;     // no lastError yet: skip D once (avoids a spike on the first update)

  PID(float p, float i, float d) : kp(p), ki(i), kd(d) {}

  float computePID(float input, float setPoint, float dt) {
    float error = setPoint - input;
    ierror = constrain(ierror + error * dt, -10.0f, 10.0f);  // stop I growing forever
    float derror = first ? 0.0f : (error - lastError) / dt;
    first = false;
    lastError = error;
    return kp * error + ki * ierror + kd * derror;
  }

  void reset() { ierror = 0; lastError = 0; first = true; }
};
PID panPid{0.5f, 0.0f, 0.0f};      // start with Ki = 0 and Kd = 0 for the first test
constexpr float PAN_SIGN = 1.0f;
float panCorrDeg = 0;              // latest PID correction

PID tiltPid{0.5f, 4.0f, 0.0f};     //  kp, ki, kd: starting values, tune on the real head
constexpr float TILT_SIGN = 1.0f;  //  flip to -1 if tilt corrects the wrong way
float tiltCorrDeg = 0;
float panCmdDeg = 0;               // the command for the servos, inside the limits
float tiltCmdDeg = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {
  }

  motorsBegin();

  // Setup: calls the mqtt server and designated port in MQTT.cpp
  setup_wifi();
  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(callback);

  if (!imu.begin()) {
    Serial.println("BMI160 init failed");
    while (true) {
    }
  }
  Serial.println("Calibrating gyro, keep the sensor still...");
  imu.calibrateGyro();
  Serial.println("BMI160 ready");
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
  // The PID below does the moving, so tilt holds its angle even if the base moves.
  if (newTarget) {
    newTarget = false;
    float newPan = constrain(targetYaw, -PAN_LIMIT_DEG, PAN_LIMIT_DEG);
    float newTilt = constrain(targetPitch, -TILT_LIMIT_DEG, TILT_LIMIT_DEG);
    // Big change of target: clear PID memory so it doesn't pull back to the old one
    if (fabsf(newPan - panTargetDeg) > 5.0f) panPid.reset();
    if (fabsf(newTilt - tiltTargetDeg) > 5.0f) tiltPid.reset();
    panTargetDeg = newPan;
    tiltTargetDeg = newTilt;
  }

  ImuReading r;
  if (!imu.read(r)) {
    Serial.println("read failed");
    // Wait for the next IMU sample (100 Hz) so a dead IMU doesn't flood serial.
    delay(10);
    return;
  }

  // dt = seconds since the last loop. The filter needs it to turn deg/s into deg.
  static uint32_t last = micros();
  uint32_t now = micros();
  filter.update(r, (now - last) / 1e6f);
  last = now;

  // every 10 ms, the PID compares wanted tilt with the filter's tilt,
  // adds the fix, keeps it inside the limits and moves both servos.
  static uint32_t lastPidUs = micros();
  float pidDt = (now - lastPidUs) / 1e6f;   // seconds since the last PID update
  if (pidDt >= 0.01f) {                     // 10 ms = 100 times a second
    lastPidUs = now;
    // Step the setpoint toward the latest target
    panSetDeg += constrain(panTargetDeg - panSetDeg, -MAX_STEP_DEG, MAX_STEP_DEG);
    tiltSetDeg += constrain(tiltTargetDeg - tiltSetDeg, -MAX_STEP_DEG, MAX_STEP_DEG);
    if (pidDt < 0.1f) {           
      panCorrDeg = PAN_SIGN * panPid.computePID(filter.pan, panSetDeg, pidDt);
      tiltCorrDeg = TILT_SIGN * tiltPid.computePID(filter.tilt, tiltSetDeg, pidDt);
    }
    panCmdDeg = constrain(panSetDeg+panCorrDeg, -PAN_LIMIT_DEG, PAN_LIMIT_DEG);
    tiltCmdDeg = constrain(tiltSetDeg + tiltCorrDeg, -TILT_LIMIT_DEG, TILT_LIMIT_DEG);
    MovePos(panCmdDeg, tiltCmdDeg);
  }

  // Print at most every 200 ms so serial doesn't slow the loop down.
//   static unsigned long lastPrint = 0;
//   if (millis() - lastPrint >= 200) {
//     lastPrint = millis();
//     Serial.printf("accel (m/s^2): %7.2f %7.2f %7.2f  |a| %6.2f   gyro (deg/s): "
//                   "%8.2f %8.2f %8.2f   tilt %7.2f  pan %7.2f\n",
//                   r.accel.x, r.accel.y, r.accel.z,
//                   sqrtf(r.accel.x * r.accel.x + r.accel.y * r.accel.y +
//                         r.accel.z * r.accel.z),
//                   r.gyro.x, r.gyro.y, r.gyro.z, filter.tilt, filter.pan); // gyro x y z
//   }
}