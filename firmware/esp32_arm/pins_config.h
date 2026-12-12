#pragma once

// ============================================================================
// Hardware Configuration for ESP32 5-DOF Robotic Arm Receiver
// ============================================================================
// All pins are intentionally unset. Fill in your real hardware pins and set
// PINS_CONFIGURED to 1 before flashing. The build will fail until configured.
// ============================================================================
#define PINS_CONFIGURED 0

// Choose ONE servo output backend (set before flashing):
//   1 = Direct ESP32 GPIO PWM via native 50 Hz LEDC
//   2 = External PCA9685 16-channel I2C PWM driver
#define SERVO_BACKEND_DIRECT_PWM 1
#define SERVO_BACKEND_PCA9685    2
#define SERVO_BACKEND            SERVO_BACKEND_DIRECT_PWM

// Direct ESP32 PWM GPIO pins (set before flashing)
#define PIN_SERVO_BASE       -1 // set before flashing
#define PIN_SERVO_SHOULDER   -1 // set before flashing
#define PIN_SERVO_ELBOW      -1 // set before flashing
#define PIN_SERVO_WRIST_ROLL -1 // set before flashing
#define PIN_SERVO_GRIPPER    -1 // set before flashing

// PCA9685 settings (used only if SERVO_BACKEND == SERVO_BACKEND_PCA9685)
#define PCA9685_I2C_ADDR     0x40
#define PCA9685_SDA_PIN      -1 // set before flashing
#define PCA9685_SCL_PIN      -1 // set before flashing
#define CH_SERVO_BASE        -1 // set before flashing
#define CH_SERVO_SHOULDER    -1 // set before flashing
#define CH_SERVO_ELBOW       -1 // set before flashing
#define CH_SERVO_WRIST_ROLL  -1 // set before flashing
#define CH_SERVO_GRIPPER     -1 // set before flashing

// Optional INA219 I2C current sensor (set to 1 if wired)
#define USE_INA219_CURRENT_SENSOR 0
#define INA219_I2C_ADDR           0x41

// Servo PWM pulse bounds (microseconds) and safety limits
#define SERVO_MIN_US         500
#define SERVO_MAX_US         2400
#define SERIAL_BAUD          115200
#define MAX_SLEW_DEG_PER_SEC 180.0f
#define FAILSAFE_TIMEOUT_MS  1500
#define STAGGER_ATTACH_MS    120

#if !PINS_CONFIGURED
#error "Pins are unset: fill in pins_config.h and set PINS_CONFIGURED to 1 before flashing."
#endif
