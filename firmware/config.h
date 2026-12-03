#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#include "config_private.h"
#include <Arduino.h>

constexpr uint8_t ROBOT_ID = 3;

constexpr bool USE_STATIC_IP = true;
const IPAddress STATIC_IP(192, 168, 100, 100 + ROBOT_ID);
const IPAddress GATEWAY_IP(192, 168, 100, 1);
const IPAddress SUBNET_MASK(255, 255, 255, 0);
const IPAddress DNS_IP(192, 168, 100, 1);

constexpr bool WIFI_USE_ACCESS_POINT = false;

constexpr uint8_t MOTOR_LEFT_IN1 = 26;
constexpr uint8_t MOTOR_LEFT_IN2 = 25;
constexpr uint8_t MOTOR_RIGHT_IN1 = 33;
constexpr uint8_t MOTOR_RIGHT_IN2 = 32;
constexpr uint8_t DRV8833_EEP_PIN = 15;
constexpr uint8_t DRV8833_FAULT_PIN = 5;
constexpr bool DRV8833_USE_FAULT_PIN = true;

struct RobotCalibration {
  bool motorLeftInverted;
  bool motorRightInverted;
  int motorLeftStartPwm;
  int motorRightStartPwm;
  int motorLeftRefPwm;
  int motorRightRefPwm;
  float motorRefSpeedMmS;
  int servoALowerAngle;
  int servoALiftAngle;
  int servoBLowerAngle;
  int servoBLiftAngle;
};

constexpr RobotCalibration ROBOT_PROFILES[3] = {
    // Robot 1: IP 192.168.100.101, ArUco ID 0
    {true, true, 44, 48, 61, 63, 280.0f, 0, 45, 90, 45},
    // Robot 2: IP 192.168.100.102, ArUco ID 3
    {true, false, 40, 45, 60, 63, 280.0f, 0, 45, 90, 45},
    // Robot 3: IP 192.168.100.103, ArUco ID 5
    {false, false, 38, 43, 60, 63, 300.0f, 0, 45, 90, 45},
};

static_assert(ROBOT_ID >= 1 && ROBOT_ID <= 3, "ROBOT_ID must be 1, 2, or 3");
constexpr RobotCalibration ACTIVE_ROBOT = ROBOT_PROFILES[ROBOT_ID - 1];

constexpr bool MOTOR_LEFT_INVERTED = ACTIVE_ROBOT.motorLeftInverted;
constexpr bool MOTOR_RIGHT_INVERTED = ACTIVE_ROBOT.motorRightInverted;

constexpr int DC_MOTOR_MIN_PWM = 40;
constexpr int DC_MOTOR_MAX_PWM = 100;

constexpr int MOTOR_LEFT_TRIM = 0;
constexpr int MOTOR_RIGHT_TRIM = 0;

constexpr uint8_t SERVO_A_PIN = 13;
constexpr uint8_t SERVO_B_PIN = 14;

constexpr int SERVO_A_LOWER_ANGLE = ACTIVE_ROBOT.servoALowerAngle;
constexpr int SERVO_A_LIFT_ANGLE = ACTIVE_ROBOT.servoALiftAngle;
constexpr int SERVO_B_LOWER_ANGLE = ACTIVE_ROBOT.servoBLowerAngle;
constexpr int SERVO_B_LIFT_ANGLE = ACTIVE_ROBOT.servoBLiftAngle;
constexpr uint32_t SERVO_MOVE_DURATION_MS = 1500;
constexpr uint32_t SERVO_UPDATE_INTERVAL_MS = 20;

constexpr uint8_t I2C_SDA_PIN = 21;
constexpr uint8_t I2C_SCL_PIN = 22;
constexpr uint8_t MPU6050_ADDRESS = 0x68;

constexpr bool USE_IMU_STABILIZER = true;
constexpr float IMU_STABILIZER_KP = 0.20f;
constexpr int IMU_MAX_CORRECTION_PWM = 8;

constexpr uint8_t LED_RED_PIN = 4;
constexpr uint8_t LED_BLUE_PIN = 2;

constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t COMMAND_TIMEOUT_MS = 900;
constexpr uint32_t STATUS_PERIOD_MS = 500;
constexpr uint32_t CONTROL_PERIOD_MS = 10;
constexpr float GYRO_Z_SCALE = 131.0f;

constexpr int MOTOR_LEFT_START_PWM = ACTIVE_ROBOT.motorLeftStartPwm;
constexpr int MOTOR_RIGHT_START_PWM = ACTIVE_ROBOT.motorRightStartPwm;
constexpr int MOTOR_LEFT_REFERENCE_PWM = ACTIVE_ROBOT.motorLeftRefPwm;
constexpr int MOTOR_RIGHT_REFERENCE_PWM = ACTIVE_ROBOT.motorRightRefPwm;
constexpr int MOTOR_COMMAND_REFERENCE_DELTA = 22;

// Calibrated physical drive parameters
constexpr float WHEEL_BASE_MM = 82.0f;
constexpr float MOTOR_REF_SPEED_MM_S = ACTIVE_ROBOT.motorRefSpeedMmS;
constexpr float MOTOR_MIN_LINEAR_SPEED_MM_S = 20.0f;
constexpr int MOTOR_LEFT_MIN_RUN_PWM = ACTIVE_ROBOT.motorLeftStartPwm;
constexpr int MOTOR_RIGHT_MIN_RUN_PWM = ACTIVE_ROBOT.motorRightStartPwm;
constexpr int MOTOR_KICK_PWM_BOOST = 8;
constexpr uint32_t MOTOR_KICK_DURATION_MS = 50;

// 100 Hz MPU6050 Yaw-Rate PI (+gyroZ = left/CCW turn)
constexpr float IMU_YAW_RATE_KP = 1.20f;
constexpr float IMU_YAW_RATE_KI = 5.00f;
constexpr float IMU_YAW_RATE_MAX_DIFF_MM_S = 180.0f;
constexpr float IMU_STRAIGHT_HEADING_KP = 1.50f;
constexpr float IMU_STRAIGHT_HEADING_MAX_DPS = 20.0f;
constexpr float IMU_YAW_DEADBAND_DPS = 0.8f;

#endif
