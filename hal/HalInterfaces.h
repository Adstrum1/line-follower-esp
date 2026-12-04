#pragma once
#include "Types.h"

// HAL: the only code that touches hardware.
// Rules: outputs have setters only, inputs have getters only, no logic, no stored state.
// Nothing above this layer
namespace lf {

struct IMotorHal {
  virtual ~IMotorHal() = default;
  // Signed 8-bit duty command: -255 is reverse, +255 is forward, and 0 is stop.
  virtual void setMotorPwm(Side side, int16_t pwm) = 0;   
};

struct ISensorHal {
  virtual ~ISensorHal() = default;
  virtual uint8_t getSensorCount() const = 0;
  virtual uint16_t getSensorRaw(uint8_t index) = 0;
};


struct ISystemHal {
  virtual ~ISystemHal() = default;
  virtual uint32_t getMillis() const = 0;
  virtual bool getButton() = 0;
  virtual void setLed(bool on) = 0;
  virtual void log(const char* message) = 0;
};

struct IStorageHal {
  virtual ~IStorageHal() = default;
  virtual bool setBlob(const char* key, const uint8_t* data, size_t len) = 0;
  virtual size_t getBlob(const char* key, uint8_t* buf, size_t maxLen) = 0;
};

}  // namespace lf
