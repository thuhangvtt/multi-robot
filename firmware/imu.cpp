#include "imu.h"
#include "config.h"
#include "motor.h"
#include <Wire.h>
#include <math.h>
namespace {
bool ready = false;
float gyroBiasZ = 0.0f, gyroZ = 0.0f, yaw = 0.0f;
uint32_t lastSample = 0, lastMicros = 0;
uint16_t stillCount = 0;
int32_t stillSum = 0;
int16_t stillMin = 0, stillMax = 0;
constexpr uint8_t MPU_PWR_MGMT_1 = 0x6B;
constexpr uint8_t MPU_GYRO_CONFIG = 0x1B;
constexpr uint8_t MPU_GYRO_XOUT_H = 0x43;
void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU6050_ADDRESS); Wire.write(reg); Wire.write(value); Wire.endTransmission();
}
int16_t readInt16() { return static_cast<int16_t>((Wire.read() << 8) | Wire.read()); }
void calibrateGyro() {
  constexpr uint8_t maxAttempts = 8;
  constexpr uint16_t samples = 250;
  bool hasBest = false;
  int32_t bestSpread = 0;
  float bestMean = 0.0f;

  for (uint8_t attempt = 0; attempt < maxAttempts; ++attempt) {
    int32_t total = 0;
    uint16_t validSamples = 0;
    int16_t minRaw = 32767;
    int16_t maxRaw = -32768;

    for (uint16_t i = 0; i < samples; ++i) {
      Wire.beginTransmission(MPU6050_ADDRESS); Wire.write(MPU_GYRO_XOUT_H); Wire.endTransmission(false);
      Wire.requestFrom(MPU6050_ADDRESS, static_cast<uint8_t>(6));
      if (Wire.available() >= 6) {
        readInt16();
        readInt16();
        const int16_t rawZ = readInt16();
        total += rawZ;
        if (rawZ < minRaw) minRaw = rawZ;
        if (rawZ > maxRaw) maxRaw = rawZ;
        ++validSamples;
      }
      delay(3);
    }

    if (validSamples > 0) {
      const float mean = static_cast<float>(total) / validSamples;
      const int32_t spread = static_cast<int32_t>(maxRaw) - static_cast<int32_t>(minRaw);
      if (!hasBest || spread < bestSpread) {
        hasBest = true;
        bestSpread = spread;
        bestMean = mean;
      }
      if (validSamples >= 200 && spread <= 600 && fabsf(mean) <= 2500.0f) {
        gyroBiasZ = mean;
        return;
      }
    }
    Serial.println("[IMU] Motion detected during calibration, retrying...");
    delay(150);
  }

  gyroBiasZ = (hasBest && fabsf(bestMean) <= 4000.0f) ? bestMean : 0.0f;
}
}
void imuInit() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN); Wire.setClock(400000);
  Wire.beginTransmission(MPU6050_ADDRESS); ready = Wire.endTransmission() == 0;
  if (!ready) { Serial.println("IMU ERROR: MPU6050 not found at 0x68"); return; }
  writeRegister(MPU_PWR_MGMT_1, 0x00); writeRegister(MPU_GYRO_CONFIG, 0x00);
  Serial.println("IMU CALIBRATING: keep robot still");
  delay(400);
  stillCount = 0;
  stillSum = 0;
  calibrateGyro();
  lastMicros = micros(); Serial.println("IMU READY");
}
void imuTask() {
  if (!ready) return;
  const uint32_t now = millis(); if (now - lastSample < CONTROL_PERIOD_MS) return; lastSample = now;
  Wire.beginTransmission(MPU6050_ADDRESS); Wire.write(MPU_GYRO_XOUT_H);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU6050_ADDRESS, static_cast<uint8_t>(6)) != 6) return;
  readInt16(); readInt16(); const int16_t rawZ = readInt16();
  const uint32_t currentMicros = micros(); const float dt = (currentMicros - lastMicros) / 1000000.0f; lastMicros = currentMicros;

  if (motorIsMoving()) {
    stillCount = 0;
    stillSum = 0;
  } else {
    if (stillCount == 0) {
      stillMin = rawZ;
      stillMax = rawZ;
      stillSum = rawZ;
      stillCount = 1;
    } else {
      if (rawZ < stillMin) stillMin = rawZ;
      if (rawZ > stillMax) stillMax = rawZ;
      if (static_cast<int32_t>(stillMax) - static_cast<int32_t>(stillMin) > 260) {
        stillCount = 0;
        stillSum = 0;
      } else {
        stillSum += rawZ;
        ++stillCount;
      }
    }

    if (stillCount >= 60) {
      const float meanRaw = static_cast<float>(stillSum) / stillCount;
      if (fabsf(meanRaw) <= 2500.0f) {
        if (fabsf(meanRaw - gyroBiasZ) > 131.0f) {
          gyroBiasZ = meanRaw;
          Serial.printf("[IMU] Stationary auto-recalibrated gyroBiasZ=%.1f\n", gyroBiasZ);
        } else {
          gyroBiasZ = 0.8f * gyroBiasZ + 0.2f * meanRaw;
        }
      }
      stillCount = 0;
      stillSum = 0;
    }
  }

  gyroZ = (static_cast<float>(rawZ) - gyroBiasZ) / GYRO_Z_SCALE;
  if (fabsf(gyroZ) >= IMU_YAW_DEADBAND_DPS) {
    yaw += gyroZ * dt;
  }
}
bool imuIsReady() { return ready; }
float imuYawDegrees() { return yaw; }
float imuGyroZDegreesPerSecond() { return gyroZ; }
void imuResetYaw() { yaw = 0.0f; }
void imuPrintStatus() {
  Serial.print("IMU ready="); Serial.print(ready ? 1 : 0); Serial.print(" yaw="); Serial.print(yaw, 2);
  Serial.print(" gyroZ="); Serial.println(gyroZ, 2);
}
