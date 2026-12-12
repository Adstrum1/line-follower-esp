#pragma once
#include <stdint.h>

namespace cfg {

// L298N
// Left motor  (OUT1/OUT2):  ENA = PWM, IN1/IN2 = direction.
constexpr uint8_t kPinLeftPwm  = 25;   // ENA
constexpr uint8_t kPinLeftIn1  = 26;   // IN1
constexpr uint8_t kPinLeftIn2  = 27;   // IN2
// Right motor (OUT3/OUT4):  ENB = PWM, IN3/IN4 = direction.
constexpr uint8_t kPinRightPwm = 23;   // ENB
constexpr uint8_t kPinRightIn1 = 21;   // IN3
constexpr uint8_t kPinRightIn2 = 22;   // IN4

constexpr bool kLeftInverted  = false;
constexpr bool kRightInverted = false;

constexpr uint32_t kPwmFreqHz = 5000;  // 1..10 kHz is fine
constexpr uint8_t  kPwmBits   = 8;     // duty 0..255

// Line sensors
constexpr uint8_t kSensorCount = 5;
constexpr uint8_t kSensorPins[kSensorCount] = {36, 39, 34, 35, 32};

constexpr bool kSensorsDigital  = true;   // this module has comparator outputs; false = analogRead()
constexpr bool kSensorLineIsHigh = true;  // pin level on the BLACK line.
constexpr uint16_t kSensorRawMax = 4095;  // value Esp32Hal reports for "line" (0 = floor)

static_assert(kSensorCount <= 8, "SensorFrame.mask is 8 bits");

constexpr int8_t kPinBump     = -1;   // CLP  : bumper switch  (-1 = not connected; free pin e.g. 4)
constexpr int8_t kPinObstacle = -1;   // Near : IR obstacle    (-1 = not connected; free pin e.g. 33)

//  board
constexpr uint8_t kPinButton = 0;     // on-board BOOT button
constexpr uint8_t kPinLed    = 2;     // on-board LED

constexpr const char* kWifiSsid = "your-ssid";
constexpr const char* kWifiPassword = "your-password";
constexpr const char* kServerHost = "192.168.0.100";
constexpr uint16_t kServerPort = 8765;
constexpr const char* kServerPath = "/robot";
constexpr uint8_t kTelemetryHz = 10;
constexpr uint32_t kHeartbeatMs = 3000;
constexpr uint32_t kManualTimeoutMs = 500;
constexpr uint32_t kWifiBackoffMaxMs = 30000;
constexpr uint32_t kLinkRetryMs = 2000;

}  // namespace cfg
