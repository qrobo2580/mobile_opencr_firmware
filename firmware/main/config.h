
// ===== Wheel mapping contract (FIXED) =====
// idx 1 (motor/encoder #1) = LEFT wheel
// idx 2 (motor/encoder #2) = RIGHT wheel
// forward motion -> both wheels positive (after encoder sign calibration)


#pragma once
#include <Arduino.h>

// ==================== Timing ====================
static const uint16_t SAMPLE_MS = 30;

// ==================== Encoder ====================
static const float COUNTS_PER_REV = 2600.0f;

// Encoder pins (기존 그대로)
static const uint8_t ENC1_A_PIN = 72;
static const uint8_t ENC1_B_PIN = 75;
static const uint8_t ENC2_A_PIN = 42;
static const uint8_t ENC2_B_PIN = 45;

// ==================== Motor pins ====================
static const uint8_t MOTOR1_PWM_PIN = 5;
static const uint8_t MOTOR1_DIR_PIN = 4;
static const uint8_t MOTOR2_PWM_PIN = 6;
static const uint8_t MOTOR2_DIR_PIN = 7;

// 방향 반전(필요시 true)
static const bool M1_DIR_INVERT = true;
static const bool M2_DIR_INVERT = true;

// ==================== Stop deadband ====================
static const float STOP_RADPS_EPS = 0.02f;

// ==================== PWM base ====================
static const int PWM_BASE_1_DEFAULT = 140;
static const int PWM_BASE_2_DEFAULT = 140;

// ==================== PID default gains ====================
static const float KP1_DEFAULT = 3.0f, KI1_DEFAULT = 0.3f, KD1_DEFAULT = 0.01f;
static const float KP2_DEFAULT = 3.0f, KI2_DEFAULT = 0.3f, KD2_DEFAULT = 0.01f;
static const float I_LIMIT_1_DEFAULT = 60.0f;
static const float I_LIMIT_2_DEFAULT = 60.0f;

// ==================== Command scale (보정) ====================
// 원본: target_w1_radps = w1 * 1.15
static const float MOTOR1_CMD_SCALE = 1.15f;
static const float MOTOR2_CMD_SCALE = 1.00f;
