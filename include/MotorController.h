#pragma once
#include "core/Interfaces.h"
#include "hal/HalInterfaces.h"

namespace lf {

class MotorController final : public IMotorController {
 public:
    explicit MotorController(IMotorHal& hal);

    void setSpeeds(float left, float right) override;
    void setCommand(const MotorCommand& command) override;
    void pivotLeft(float speed) override;
    void pivotRight(float speed) override;
    void stop() override;
    void update(uint32_t dtMs) override;
    float getLeftSpeed() const override;
    float getRightSpeed() const override;
    void setMaxSpeed(float percent) override;
    float getMaxSpeed() const override;
    void setTrim(float left, float right) override;
    void setRampRate(float percentPerSec) override;
    void setMinPwm(uint8_t pwm) override;

 private:
    static float clampPercent(float percent);
    static float approach(float current, float target, float step);
    static int16_t toPwm(float percent, uint8_t minPwm);
    void applyOutput();

    IMotorHal& hal_;
    float targetLeft_;
    float targetRight_;
    float currentLeft_;
    float currentRight_;
    float maxSpeed_;
    float leftTrim_;
    float rightTrim_;
    float rampRate_;
    uint8_t minPwm_;
};

}  // namespace lf