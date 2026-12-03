#include "ComplimentaryFilter.hpp"
#include "IMU.hpp"
#include <Arduino.h>
#include <Wire.h>          // LATENCY: for Wire.setClock
#include "mqtt.cpp"

Imu imu({31.57, -498.17, 91.18}, {1.0106, 1.0074, 0.9943});
ComplementaryFilter filter;

// Servo limits, in degrees from centre (match motor.cpp's MovePos)
constexpr float PAN_LIMIT_DEG = 90.0f;
constexpr float TILT_LIMIT_DEG = 45.0f;

// TARGET = where MQTT told us to go (latest message wins)
float panTargetDeg = 0;
float tiltTargetDeg = 0;

// SETPOINT = where we're heading right now; walks toward the target
float panSetDeg = 0;
float tiltSetDeg = 0;
constexpr float MAX_STEP_DEG = 2.0f;   // LATENCY: was 1.0. Per 10 ms, so 200 deg/s
constexpr float BIG_JUMP_DEG = 5.0f;   // new target this far away clears PID memory

// LATENCY: shared between the network task (core 0) and loop() (core 1)
SemaphoreHandle_t targetLock;          // guards newTarget / targetYaw / targetPitch
volatile bool arrivedFlag = false;     // loop() raises it, the network task publishes it

struct PID {
  float kp, ki, kd;
  float ierror = 0;
  float lastError = 0;
  bool first = true;

  PID(float p, float i, float d) : kp(p), ki(i), kd(d) {}

  float computePID(float input, float setPoint, float dt) {
    float error = setPoint - input;
    ierror = constrain(ierror + error * dt, -10.0f, 10.0f);
    float derror = first ? 0.0f : (error - lastError) / dt;
    first = false;
    lastError = error;
    return kp * error + ki * ierror + kd * derror;
  }

  void reset() { ierror = 0; lastError = 0; first = true; }
};

PID panPid{0.5f, 0.0f, 0.0f};
constexpr float PAN_SIGN = 1.0f;
float panCorrDeg = 0;

PID tiltPid{0.5f, 4.0f, 0.0f};
constexpr float TILT_SIGN = 1.0f;
float tiltCorrDeg = 0;

float panCmdDeg = 0;
float tiltCmdDeg = 0;

float stepToward(float current, float target, float maxStep) {
  if (target > current + maxStep) return current + maxStep;
  if (target < current - maxStep) return current - maxStep;
  return target;
}

// LATENCY: wraps the callback() from mqtt.cpp so it holds the lock while it
// writes targetYaw / targetPitch / newTarget. mqtt.cpp itself is unchanged.
void lockedCallback(char *topic, byte *payload, unsigned int length) {
  xSemaphoreTake(targetLock, portMAX_DELAY);
  callback(topic, payload, length);
  xSemaphoreGive(targetLock);
}

// LATENCY: all network work lives here, on core 0. If Wi-Fi drops and
// reconnect() blocks, only this task waits; the gimbal keeps stabilising.
void networkTask(void *) {
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) setup_wifi();
    if (!client.connected()) reconnect();
    client.loop();
    if (arrivedFlag && client.connected()) {
      arrivedFlag = false;
      client.publish("gimbal/status", "arrived");
    }
    vTaskDelay(1);   // 1 ms breather so core 0's own housekeeping runs
  }
}

// CHANGED: copies the target out under the lock, but never waits for it
void takeNewTarget() {
  if (xSemaphoreTake(targetLock, 0) != pdTRUE) return;   // MQTT busy: try next loop
  bool got = newTarget;
  float yaw = targetYaw;
  float pitch = targetPitch;
  newTarget = false;
  xSemaphoreGive(targetLock);

  if (!got) return;
  if (!isfinite(yaw) || !isfinite(pitch)) return;        // ignore garbage

  float newPan  = constrain(yaw,   -PAN_LIMIT_DEG,  PAN_LIMIT_DEG);
  float newTilt = constrain(pitch, -TILT_LIMIT_DEG, TILT_LIMIT_DEG);

  if (fabsf(newPan  - panTargetDeg)  > BIG_JUMP_DEG) panPid.reset();
  if (fabsf(newTilt - tiltTargetDeg) > BIG_JUMP_DEG) tiltPid.reset();

  panTargetDeg  = newPan;
  tiltTargetDeg = newTilt;
  Serial.printf("new target  pan %.1f  tilt %.1f\n", panTargetDeg, tiltTargetDeg);
}

void runControl(uint32_t now) {
  static uint32_t lastPidUs = now;
  float pidDt = (now - lastPidUs) / 1e6f;
  if (pidDt < 0.01f) return;
  lastPidUs = now;

  panSetDeg  = stepToward(panSetDeg,  panTargetDeg,  MAX_STEP_DEG);
  tiltSetDeg = stepToward(tiltSetDeg, tiltTargetDeg, MAX_STEP_DEG);

  if (pidDt < 0.1f) {
    panCorrDeg  = PAN_SIGN  * panPid.computePID(filter.pan,  panSetDeg,  pidDt);
    tiltCorrDeg = TILT_SIGN * tiltPid.computePID(filter.tilt, tiltSetDeg, pidDt);
  } else {
    panPid.reset();
    tiltPid.reset();
  }

  panCmdDeg  = constrain(panSetDeg  + panCorrDeg,  -PAN_LIMIT_DEG,  PAN_LIMIT_DEG);
  tiltCmdDeg = constrain(tiltSetDeg + tiltCorrDeg, -TILT_LIMIT_DEG, TILT_LIMIT_DEG);
  MovePos(panCmdDeg, tiltCmdDeg);
}

// CHANGED: raises a flag instead of publishing (only the network task touches client)
void reportArrival() {
  static bool wasMoving = false;
  bool moving = panSetDeg != panTargetDeg || tiltSetDeg != tiltTargetDeg;
  if (wasMoving && !moving) arrivedFlag = true;
  wasMoving = moving;
}

// LATENCY: prints the slowest loop of each second. Under 2000 us is healthy.
void measureLoop() {
  static uint32_t lastUs = micros(), worstUs = 0, lastReportMs = 0;
  uint32_t nowUs = micros();
  if (nowUs - lastUs > worstUs) worstUs = nowUs - lastUs;
  lastUs = nowUs;
  if (millis() - lastReportMs >= 1000) {
    lastReportMs = millis();
    Serial.printf("worst loop: %lu us\n", worstUs);
    worstUs = 0;
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {
  }

  targetLock = xSemaphoreCreateMutex();   // LATENCY: create the lock before anything uses it

  motorsBegin();

  setup_wifi();
  WiFi.setSleep(false);                   // LATENCY: radio always awake
  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(lockedCallback);     // LATENCY: wrapped version of callback()
  client.setSocketTimeout(1);

  if (!imu.begin()) {
    Serial.println("BMI160 init failed");
    while (true) {
    }
  }
  Wire.setClock(400000);                  // LATENCY: 400 kHz I2C (after imu.begin)
  Serial.println("Calibrating gyro, keep the sensor still...");
  imu.calibrateGyro();
  Serial.println("BMI160 ready");

  // LATENCY: start the network task on core 0. loop() keeps core 1 to itself.
  xTaskCreatePinnedToCore(networkTask, "net", 8192, NULL, 1, NULL, 0);
}

void loop() {
  // CHANGED: no network code here any more; it's all in networkTask

  takeNewTarget();

  ImuReading r;
  if (!imu.read(r)) {
    Serial.println("read failed");
    delay(10);
    return;
  }

  static uint32_t last = micros();
  uint32_t now = micros();
  float dt = (now - last) / 1e6f;
  last = now;
  if (dt > 0.05f) dt = 0.05f;
  filter.update(r, dt);

  runControl(now);
  reportArrival();
  measureLoop();
}