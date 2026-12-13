// 硬件配置：按键、引脚、时序都在这里改。
#pragma once

#include <stdint.h>

#define FW_VERSION "0.2.0"

#define USB_MANUFACTURER_STR "PINE-Lab"
#define USB_PRODUCT_STR "Arm Handle"

// 下标即按键编号，0 号为离合。按键接 GPIO 和 GND；led 为 -1 表示没有灯。
struct ButtonPins {
  uint8_t button;
  int8_t led;
};

static const ButtonPins kButtons[] = {
    {2, 3},   // 离合
    {4, 10},  // F1
    {5, 11},  // F2
    {6, 12},  // F3
    {7, 13},  // F4
    {8, 14},  // F5
    {9, 15},  // F6
};

constexpr uint8_t kNumButtons = sizeof(kButtons) / sizeof(kButtons[0]);

constexpr bool kLedActiveHigh = true;

constexpr uint32_t kSamplePeriodUs = 1000;  // 采样周期
constexpr uint8_t kDebounceSamples = 8;     // 消抖次数
constexpr uint32_t kReportPeriodMs = 10;    // 上报周期
constexpr uint32_t kHostTimeoutMs = 500;    // 主机离线判定

constexpr uint32_t kOfflineBlinkMask = 0x01;
constexpr uint32_t kOfflineBlinkPeriodMs = 500;

// 板载 WS2812 状态灯
#define STATUS_LED_ENABLED 1
constexpr uint8_t kStatusLedPin = 16;
#define STATUS_LED_ORDER NEO_RGB
constexpr uint8_t kStatusBrightness = 24;
