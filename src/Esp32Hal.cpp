#include "hal/Esp32Hal.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "include/Config.h"

namespace lf {

namespace {

static_assert(cfg::kSensorsDigital,
              "Analog sensors are not implemented in the ESP-IDF HAL yet (would use esp_adc/adc_oneshot.h)");

const char* const kTag = "hal";
constexpr bool kLedActiveHigh = true;   // flip if the LED is inverted
constexpr ledc_mode_t kPwmMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t kPwmTimer = LEDC_TIMER_0;

struct MotorPins {
  uint8_t pwm, in1, in2;
  bool inverted;
  ledc_channel_t channel;
};

const MotorPins kMotors[2] = {
    {cfg::kPinLeftPwm, cfg::kPinLeftIn1, cfg::kPinLeftIn2, cfg::kLeftInverted, LEDC_CHANNEL_0},
    {cfg::kPinRightPwm, cfg::kPinRightIn1, cfg::kPinRightIn2, cfg::kRightInverted, LEDC_CHANNEL_1},
};

gpio_num_t pin(uint8_t n) { return static_cast<gpio_num_t>(n); }

void configPin(uint8_t n, gpio_mode_t mode, bool pullUp) {
  gpio_config_t io = {};
  io.pin_bit_mask = 1ULL << n;
  io.mode = mode;
  io.pull_up_en = pullUp ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
  io.pull_down_en = GPIO_PULLDOWN_DISABLE;
  io.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&io);
}

}  // namespace

void Esp32Hal::begin() {
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    err = nvs_flash_init();
  }
  if (err != ESP_OK) ESP_LOGE(kTag, "nvs_flash_init failed (%d)", static_cast<int>(err));

  ledc_timer_config_t timer = {};
  timer.speed_mode = kPwmMode;
  timer.duty_resolution = static_cast<ledc_timer_bit_t>(cfg::kPwmBits);
  timer.timer_num = kPwmTimer;
  timer.freq_hz = cfg::kPwmFreqHz;
  timer.clk_cfg = LEDC_AUTO_CLK;
  ledc_timer_config(&timer);

  for (uint8_t i = 0; i < 2; ++i) {
    configPin(kMotors[i].in1, GPIO_MODE_OUTPUT, false);
    configPin(kMotors[i].in2, GPIO_MODE_OUTPUT, false);
    gpio_set_level(pin(kMotors[i].in1), 0);
    gpio_set_level(pin(kMotors[i].in2), 0);

    ledc_channel_config_t ch = {};
    ch.gpio_num = kMotors[i].pwm;
    ch.speed_mode = kPwmMode;
    ch.channel = kMotors[i].channel;
    ch.intr_type = LEDC_INTR_DISABLE;
    ch.timer_sel = kPwmTimer;
    ch.duty = 0;
    ch.hpoint = 0;
    ledc_channel_config(&ch);
  }

  for (uint8_t i = 0; i < cfg::kSensorCount; ++i) configPin(cfg::kSensorPins[i], GPIO_MODE_INPUT, false);
  configPin(cfg::kPinButton, GPIO_MODE_INPUT, true);
  configPin(cfg::kPinLed, GPIO_MODE_OUTPUT, false);
  setLed(false);
}

void Esp32Hal::setMotorPwm(Side side, int16_t pwm) {
  const MotorPins& m = kMotors[static_cast<uint8_t>(side)];
  if (pwm > 255) pwm = 255;
  if (pwm < -255) pwm = -255;
  if (m.inverted) pwm = static_cast<int16_t>(-pwm);

  gpio_set_level(pin(m.in1), pwm > 0 ? 1 : 0);
  gpio_set_level(pin(m.in2), pwm < 0 ? 1 : 0);
  ledc_set_duty(kPwmMode, m.channel, static_cast<uint32_t>(pwm < 0 ? -pwm : pwm));
  ledc_update_duty(kPwmMode, m.channel);
}

uint8_t Esp32Hal::getSensorCount() const { return cfg::kSensorCount; }

uint16_t Esp32Hal::getSensorRaw(uint8_t index) {
  if (index >= cfg::kSensorCount) return 0;
  const bool high = gpio_get_level(pin(cfg::kSensorPins[index])) != 0;
  return (high == cfg::kSensorLineIsHigh) ? cfg::kSensorRawMax : 0;
}

uint32_t Esp32Hal::getMillis() const { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }
bool Esp32Hal::getButton() { return gpio_get_level(pin(cfg::kPinButton)) == 0; }
void Esp32Hal::setLed(bool on) { gpio_set_level(pin(cfg::kPinLed), on == kLedActiveHigh ? 1 : 0); }
void Esp32Hal::log(const char* message) { ESP_LOGI(kTag, "%s", message); }

bool Esp32Hal::setBlob(const char* key, const uint8_t* data, size_t len) {
  nvs_handle_t h;
  if (nvs_open("lfr", NVS_READWRITE, &h) != ESP_OK) return false;
  const bool ok = nvs_set_blob(h, key, data, len) == ESP_OK && nvs_commit(h) == ESP_OK;
  nvs_close(h);
  return ok;
}

size_t Esp32Hal::getBlob(const char* key, uint8_t* buf, size_t maxLen) {
  nvs_handle_t h;
  if (nvs_open("lfr", NVS_READONLY, &h) != ESP_OK) return 0;
  size_t len = 0;
  if (nvs_get_blob(h, key, nullptr, &len) != ESP_OK || len == 0 || len > maxLen) {
    nvs_close(h);
    return 0;
  }
  if (nvs_get_blob(h, key, buf, &len) != ESP_OK) len = 0;
  nvs_close(h);
  return len;
}

}  // namespace lf