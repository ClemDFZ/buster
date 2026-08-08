#pragma once

#include <stdint.h>

#if !defined(__AVR_ATmega2560__)
#error omniwheel_slave CRSF needs the Mega Serial1
#endif

#define MPU6050_ADDRESS_AD0_LOW 0x68
#define MPU6050_ADDRESS_AD0_HIGH 0x69
#define MPU6050_DEFAULT_ADDRESS MPU6050_ADDRESS_AD0_LOW

namespace cfg {

constexpr unsigned long kSerialBaud = 115200UL;
constexpr unsigned long kSamplingPeriodUs = 10000UL;
constexpr unsigned long kCommandTimeoutMs = 300UL;
constexpr unsigned long kLcdUpdatePeriodMs = 120UL;
constexpr unsigned long kSerialOkDisplayMs = 1200UL;
constexpr unsigned long kRcStatsTimeoutMs = 500UL;

constexpr uint8_t kLcdAddr = 0x27;
constexpr uint8_t kLcdCols = 16;
constexpr uint8_t kLcdRows = 2;
constexpr uint8_t kLineBufCap = 120;

constexpr int kDmpRateHz = 100;
constexpr int kOuterDividerPeriod = 10;
constexpr float kOuterDtS = 0.1f;

constexpr int FL_A = 10;
constexpr int FL_B = 11;
constexpr int FR_A = 46;
constexpr int FR_B = 44;
constexpr int RL_A = 6;
constexpr int RL_B = 5;
constexpr int RR_A = 7;
constexpr int RR_B = 9;

constexpr int FL_ENC_A = 52;
constexpr int FL_ENC_B = 53;
constexpr int FR_ENC_A = 50;
constexpr int FR_ENC_B = 51;
constexpr int RL_ENC_A = 64;
constexpr int RL_ENC_B = 65;
constexpr int RR_ENC_A = 62;
constexpr int RR_ENC_B = 63;

constexpr float kWheelRadiusM = 0.0485f;
constexpr float kHalfBM = 0.21f;
constexpr float kVMaxMps = 0.40f;
constexpr float kYawRateMaxRadS = 1.5f;
constexpr float kGeomMinM = 0.001f;
constexpr float kGeomRadiusFallbackM = 0.04f;
constexpr float kGeomHalfBFallbackM = 0.20f;

constexpr uint16_t kTelPeriodMs = 0;
constexpr uint16_t kBinPeriodMs = 20;

}  // namespace cfg
