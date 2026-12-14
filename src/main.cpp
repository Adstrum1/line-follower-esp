// Bench test: sensor monitor + wheel-by-wheel test.
// Default mode prints the line sensors. Press BOOT (not while resetting) for the wheel test:
// 3 s countdown, then left fwd/back, right fwd/back, both fwd/back. BOOT during the test = stop.
#include <stdio.h>

#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "hal/Esp32Hal.h"
#include "include/Config.h"
#include "include/MotorController.h"
#include "include/SensorSystem.h"
#include "include/LineFollower.h"

static_assert(CONFIG_FREERTOS_HZ >= 1000, "Set CONFIG_FREERTOS_HZ=1000 (sdkconfig.defaults), delete sdkconfig.* and rebuild");

using namespace lf;

constexpr float kTestSpeed = 40.0f;
constexpr float kMaxSpeed = 60.0f;
constexpr uint8_t kMinPwm = 70;       // smallest PWM at which a wheel starts turning
constexpr float kRamp = 400.0f;
constexpr uint32_t kTickMs = 5;
constexpr uint32_t kStepMs = 1500;
constexpr uint32_t kPauseMs = 700;

static Esp32Hal hal;
static SensorSystem sensors(hal);
static MotorController motors(hal);

static void delayMs(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

static bool pressedStable() {
  if (!hal.getButton()) return false;
  delayMs(30);
  return hal.getButton();
}

static void waitRelease() {
  while (hal.getButton()) delayMs(10);
  delayMs(50);
}

static void printSensors(bool force) {
  static uint8_t lastMask = 0xFF;
  static int16_t lastPos = 0;
  static uint32_t lastPrint = 0;

  sensors.update();
  const SensorFrame& f = sensors.getFrame();
  const uint32_t now = hal.getMillis();
  if (!force && f.mask == lastMask && f.position == lastPos && now - lastPrint < 1000) return;
  lastMask = f.mask;
  lastPos = f.position;
  lastPrint = now;

  char row[2 * kMaxSensors + 1];
  for (uint8_t i = 0; i < f.count; ++i) {
    row[2 * i] = ((f.mask >> i) & 1) ? '#' : '.';
    row[2 * i + 1] = ' ';
  }
  row[2 * f.count] = '\0';
  printf("S1..S%d: %s| mask=0x%02X pos=%+5d lost=%d\n", static_cast<int>(f.count), row,
         static_cast<unsigned>(f.mask), static_cast<int>(f.position), f.lineLost ? 1 : 0);
}

static void monitorUntilButton() {
  printf("\n== SENSOR MONITOR == press BOOT for the wheel test\n");
  printSensors(true);
  bool led = false;
  uint32_t ledAt = 0;
  while (!pressedStable()) {
    printSensors(false);
    const uint32_t now = hal.getMillis();
    if (now - ledAt >= 500) {
      ledAt = now;
      led = !led;
      hal.setLed(led);
    }
    delayMs(20);
  }
  waitRelease();
}

static bool countdown() {
  printf("\n== WHEEL TEST in 3 s: robot on a stand, wheels in the air! BOOT = cancel ==\n");
  for (int i = 0; i < 15; ++i) {
    hal.setLed(i % 2 == 0);
    delayMs(200);
    if (hal.getButton()) {
      printf("cancelled\n");
      waitRelease();
      return false;
    }
  }
  hal.setLed(true);
  return true;
}

// Returns false if the button was pressed (emergency stop).
static bool drive(const char* what, float left, float right, uint32_t ms) {
  printf("%s\n", what);
  motors.setSpeeds(left, right);
  uint8_t held = 0;
  for (uint32_t t = 0; t < ms; t += kTickMs) {
    motors.update(kTickMs);
    delayMs(kTickMs);
    held = hal.getButton() ? static_cast<uint8_t>(held + 1) : 0;
    if (held >= 3) {
      motors.stop();
      printf("EMERGENCY STOP\n");
      return false;
    }
  }
  return true;
}

static void runWheelTest() {
  const float s = kTestSpeed;
  const bool ok =
      drive("LEFT wheel forward", s, 0, kStepMs) && drive("stop", 0, 0, kPauseMs) &&
      drive("LEFT wheel backward", -s, 0, kStepMs) && drive("stop", 0, 0, kPauseMs) &&
      drive("RIGHT wheel forward", 0, s, kStepMs) && drive("stop", 0, 0, kPauseMs) &&
      drive("RIGHT wheel backward", 0, -s, kStepMs) && drive("stop", 0, 0, kPauseMs) &&
      drive("BOTH forward", s, s, kStepMs) && drive("stop", 0, 0, kPauseMs) &&
      drive("BOTH backward", -s, -s, kStepMs);
  motors.stop();
  printf(ok ? "wheel test done\n" : "wheel test aborted\n");
  waitRelease();
}

extern "C" void app_main(void) {
  hal.begin();
  motors.setMaxSpeed(100.0f);
  motors.setMinPwm(70);
  motors.setRampRate(400.0f);
  motors.stop();

  printf("\nBoth motors forward test: 100%%\n");
  printf("L: PWM pin %d, IN1=%d IN2=%d\n",
         cfg::kPinLeftPwm, cfg::kPinLeftIn1, cfg::kPinLeftIn2);
  printf("R: PWM pin %d, IN1=%d IN2=%d\n",
         cfg::kPinRightPwm, cfg::kPinRightIn1, cfg::kPinRightIn2);
  printf("BOOT = stop\n");

  motors.setSpeeds(100.0f, 100.0f);
  hal.setLed(true);

  while (true) {
    if (hal.getButton()) {
      motors.stop();
      hal.setLed(false);
      printf("STOP\n");
    } else {
      motors.setSpeeds(100.0f, 100.0f);
      hal.setLed(true);
    }

    motors.update(kTickMs);
    delayMs(kTickMs);
  }
}