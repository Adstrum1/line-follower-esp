#pragma once
#include "hal/HalInterfaces.h"

namespace lf {

class Esp32Hal : public IMotorHal, public ISensorHal, public ISystemHal, public IStorageHal {
 public:
  void begin();

  void setMotorPwm(Side side, int16_t pwm) override;

  uint8_t getSensorCount() const override;
  uint16_t getSensorRaw(uint8_t index) override;

  uint32_t getMillis() const override;
  bool getButton() override;
  void setLed(bool on) override;
  void log(const char* message) override;

  bool setBlob(const char* key, const uint8_t* data, size_t len) override;
  size_t getBlob(const char* key, uint8_t* buf, size_t maxLen) override;
};

}  // namespace lf