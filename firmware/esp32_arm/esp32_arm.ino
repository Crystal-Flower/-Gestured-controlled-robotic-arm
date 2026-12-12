/*
 * ESP32 5-DOF Robotic Arm Servo Receiver Firmware (Added 2026-12-12)
 *
 * Parses fixed-width binary packets sent by vision/hand_tracker.py:
 *   - Control frame (7 bytes):  [0xAA, j0, j1, j2, j3, j4, checksum]
 *   - Latency ping  (8 bytes):  [0xAB, seq, j0, j1, j2, j3, j4, checksum]
 *     where checksum = (sum of j0..j4) & 0xFF (for 0xAB, sum includes seq).
 *
 * Built-in protections & instrumentation:
 *   - Staggered servo attach + initial soft-start ramp to avoid inrush brownout
 *   - Software slew-rate limiting (MAX_SLEW_DEG_PER_SEC)
 *   - Hardware reset-reason reporting + persistent NVS brownout counter
 *   - Optional INA219 current draw logging (USE_INA219_CURRENT_SENSOR)
 *   - Serial latency ACK output for 0xAB frames
 */

#include <Arduino.h>
#include <Preferences.h>
#include <esp_system.h>
#include <esp_arduino_version.h>
#include "pins_config.h"

#if SERVO_BACKEND == SERVO_BACKEND_DIRECT_PWM
  // Uses native ESP32 50 Hz 14-bit LEDC PWM (no external servo library needed)
  constexpr uint8_t LEDC_RES_BITS = 14;
  constexpr uint32_t LEDC_MAX_DUTY = (1UL << LEDC_RES_BITS) - 1;
#elif SERVO_BACKEND == SERVO_BACKEND_PCA9685
  #include <Wire.h>
  #include <Adafruit_PWMServoDriver.h>
#else
  #error "Unsupported SERVO_BACKEND selected in pins_config.h"
#endif

#if USE_INA219_CURRENT_SENSOR
  #include <Wire.h>
  #include <Adafruit_INA219.h>
  Adafruit_INA219 ina219(INA219_I2C_ADDR);
#endif

constexpr uint8_t NUM_JOINTS = 5;
constexpr uint8_t FRAME_CMD  = 0xAA;
constexpr uint8_t FRAME_PING = 0xAB;

#if SERVO_BACKEND == SERVO_BACKEND_DIRECT_PWM
const int servoPins[NUM_JOINTS] = {
  PIN_SERVO_BASE, PIN_SERVO_SHOULDER, PIN_SERVO_ELBOW,
  PIN_SERVO_WRIST_ROLL, PIN_SERVO_GRIPPER
};
#else
Adafruit_PWMServoDriver pwm(PCA9685_I2C_ADDR);
const uint8_t servoChannels[NUM_JOINTS] = {
  CH_SERVO_BASE, CH_SERVO_SHOULDER, CH_SERVO_ELBOW,
  CH_SERVO_WRIST_ROLL, CH_SERVO_GRIPPER
};
#endif

Preferences prefs;
uint32_t brownoutCount = 0;
esp_reset_reason_t lastResetReason = ESP_RST_UNKNOWN;

float currentDeg[NUM_JOINTS] = {90.0f, 90.0f, 90.0f, 90.0f, 90.0f};
float targetDeg[NUM_JOINTS]  = {90.0f, 90.0f, 90.0f, 90.0f, 90.0f};
uint32_t lastCommandMs = 0;
uint32_t lastSlewUs = 0;
uint32_t lastTelemetryMs = 0;

enum RxState { WAIT_HEADER, READ_PING_SEQ, READ_JOINTS, READ_CHECKSUM };
RxState rxState = WAIT_HEADER;
uint8_t rxHeader = 0;
uint8_t rxSeq = 0;
uint8_t rxPayload[NUM_JOINTS] = {0};
uint8_t rxIdx = 0;

const char* resetReasonStr(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_SW:       return "SW";
    case ESP_RST_PANIC:    return "PANIC";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT:      return "WDT";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_EXT:      return "EXT";
    default:               return "OTHER";
  }
}

void writeJointDegrees(uint8_t idx, float deg) {
  float clamped = constrain(deg, 0.0f, 180.0f);
  float us = SERVO_MIN_US + (clamped / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
#if SERVO_BACKEND == SERVO_BACKEND_DIRECT_PWM
  uint32_t duty = (uint32_t)((us / 20000.0f) * LEDC_MAX_DUTY);
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(servoPins[idx], duty);
  #else
  ledcWrite(idx, duty);
  #endif
#else
  // 50 Hz PCA9685: 20,000 us period over 4096 ticks
  uint16_t ticks = (uint16_t)((us * 4096.0f) / 20000.0f);
  pwm.setPWM(servoChannels[idx], 0, ticks);
#endif
}

float readSupplyCurrentMa() {
#if USE_INA219_CURRENT_SENSOR
  return ina219.getCurrent_mA();
#else
  return -1.0f; // No INA219 configured
#endif
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);

  lastResetReason = esp_reset_reason();
  prefs.begin("arm_diag", false);
  brownoutCount = prefs.getUInt("brownouts", 0);
  if (lastResetReason == ESP_RST_BROWNOUT) {
    brownoutCount++;
    prefs.putUInt("brownouts", brownoutCount);
  }

#if SERVO_BACKEND == SERVO_BACKEND_PCA9685
  Wire.begin(PCA9685_SDA_PIN, PCA9685_SCL_PIN);
  pwm.begin();
  pwm.setPWMFreq(50);
#elif USE_INA219_CURRENT_SENSOR
  Wire.begin();
#endif

#if USE_INA219_CURRENT_SENSOR
  ina219.begin();
#endif

  // Staggered attach prevents 5 simultaneous servo inrush spikes at boot.
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
#if SERVO_BACKEND == SERVO_BACKEND_DIRECT_PWM
  #if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(servoPins[i], 50, LEDC_RES_BITS);
  #else
    ledcSetup(i, 50, LEDC_RES_BITS);
    ledcAttachPin(servoPins[i], i);
  #endif
#endif
    writeJointDegrees(i, currentDeg[i]);
    delay(STAGGER_ATTACH_MS);
  }

  lastSlewUs = micros();
  lastCommandMs = millis();

  Serial.print("BOOT reason=");
  Serial.print(resetReasonStr(lastResetReason));
  Serial.print(" brownout_count=");
  Serial.println(brownoutCount);
}

void processSerial() {
  while (Serial.available() > 0) {
    uint8_t b = (uint8_t)Serial.read();
    switch (rxState) {
      case WAIT_HEADER:
        if (b == FRAME_CMD) {
          rxHeader = b;
          rxSeq = 0;
          rxIdx = 0;
          rxState = READ_JOINTS;
        } else if (b == FRAME_PING) {
          rxHeader = b;
          rxIdx = 0;
          rxState = READ_PING_SEQ;
        }
        break;

      case READ_PING_SEQ:
        rxSeq = b;
        rxState = READ_JOINTS;
        break;

      case READ_JOINTS:
        rxPayload[rxIdx++] = b;
        if (rxIdx >= NUM_JOINTS) {
          rxState = READ_CHECKSUM;
        }
        break;

      case READ_CHECKSUM: {
        uint16_t sum = (rxHeader == FRAME_PING) ? rxSeq : 0;
        for (uint8_t i = 0; i < NUM_JOINTS; i++) sum += rxPayload[i];
        if ((uint8_t)(sum & 0xFF) == b) {
          uint32_t rxDoneUs = micros();
          for (uint8_t i = 0; i < NUM_JOINTS; i++) {
            targetDeg[i] = constrain((float)rxPayload[i], 0.0f, 180.0f);
          }
          lastCommandMs = millis();

          if (rxHeader == FRAME_PING) {
            // Apply one immediate slew step and report timing for latency tests
            float dt = (rxDoneUs - lastSlewUs) * 1e-6f;
            if (dt > 0.05f) dt = 0.05f;
            float maxStep = MAX_SLEW_DEG_PER_SEC * dt;
            for (uint8_t i = 0; i < NUM_JOINTS; i++) {
              float delta = constrain(targetDeg[i] - currentDeg[i], -maxStep, maxStep);
              currentDeg[i] += delta;
              writeJointDegrees(i, currentDeg[i]);
            }
            lastSlewUs = micros();

            Serial.print("ACK seq=");
            Serial.print(rxSeq);
            Serial.print(" apply_us=");
            Serial.print(lastSlewUs - rxDoneUs);
            Serial.print(" reason=");
            Serial.print(resetReasonStr(lastResetReason));
            Serial.print(" brownouts=");
            Serial.print(brownoutCount);
            Serial.print(" current_mA=");
            Serial.println(readSupplyCurrentMa(), 1);
          }
        }
        rxState = WAIT_HEADER;
        break;
      }
    }
  }
}

void loop() {
  processSerial();

  uint32_t nowUs = micros();
  float dt = (nowUs - lastSlewUs) * 1e-6f;
  if (dt >= 0.005f) { // 200 Hz servo slew update
    if (dt > 0.1f) dt = 0.1f;
    lastSlewUs = nowUs;

    // Failsafe: hold safe neutral if host disconnects
    if (millis() - lastCommandMs > FAILSAFE_TIMEOUT_MS) {
      // Hold last safe position rather than snapping
      for (uint8_t i = 0; i < NUM_JOINTS; i++) {
        targetDeg[i] = currentDeg[i];
      }
    }

    float maxStep = MAX_SLEW_DEG_PER_SEC * dt;
    for (uint8_t i = 0; i < NUM_JOINTS; i++) {
      float delta = constrain(targetDeg[i] - currentDeg[i], -maxStep, maxStep);
      if (fabsf(delta) > 0.01f) {
        currentDeg[i] += delta;
        writeJointDegrees(i, currentDeg[i]);
      }
    }
  }

  // Periodic health telemetry every 1000 ms for brownout & current logging
  if (millis() - lastTelemetryMs >= 1000) {
    lastTelemetryMs = millis();
    Serial.print("STAT uptime_ms=");
    Serial.print(millis());
    Serial.print(" reason=");
    Serial.print(resetReasonStr(lastResetReason));
    Serial.print(" brownouts=");
    Serial.print(brownoutCount);
    Serial.print(" current_mA=");
    Serial.println(readSupplyCurrentMa(), 1);
  }
}
