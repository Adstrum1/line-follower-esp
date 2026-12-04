#include "include/MotorController.h"

namespace lf {

MotorController::MotorController(IMotorHal& hal)
    : hal_(hal), targetLeft_(0.0f), targetRight_(0.0f), currentLeft_(0.0f), currentRight_(0.0f),
      maxSpeed_(100.0f), leftTrim_(1.0f), rightTrim_(1.0f),   // trim is a MULTIPLIER: 1.0 = unchanged
      rampRate_(0.0f), minPwm_(0) {}
 
float MotorController::clampPercent(float percent) {
    if (!(percent >= -100.0f)) { return percent != percent ? 0.0f : -100.0f; }   // NaN -> 0
    return percent > 100.0f ? 100.0f : percent;
}
 
float MotorController::approach(float current, float target, float step) {
    const float diff = target - current;
    if (diff > step) { return current + step; }
    if (diff < -step) { return current - step; }
    return target;
}

int16_t MotorController::toPwm(float percent, uint8_t minPwm) {
    const float magnitude = percent < 0.0f ? -percent : percent;
    if (magnitude < 0.5f) { return 0; }
    int16_t pwm = static_cast<int16_t>(minPwm + (255 - minPwm) * magnitude / 100.0f + 0.5f);
    if (pwm > 255) { pwm = 255; }
    return percent < 0.0f ? -pwm : pwm;
}
 
void MotorController::applyOutput() {
    float left = currentLeft_ * leftTrim_;
    float right = currentRight_ * rightTrim_;
    if (left > maxSpeed_) { left = maxSpeed_; } else if (left < -maxSpeed_) { left = -maxSpeed_; }
    if (right > maxSpeed_) { right = maxSpeed_; } else if (right < -maxSpeed_) { right = -maxSpeed_; }
    hal_.setMotorPwm(Side::Left, toPwm(left, minPwm_));
    hal_.setMotorPwm(Side::Right, toPwm(right, minPwm_));
}
 
void MotorController::setSpeeds(float left, float right) {
    targetLeft_ = clampPercent(left);
    targetRight_ = clampPercent(right);
}

void MotorController::setCommand(const MotorCommand& command) { setSpeeds(command.left, command.right); }

void MotorController::pivotLeft(float speed) { setSpeeds(-speed, speed); }
void MotorController::pivotRight(float speed) { setSpeeds(speed, -speed); }
 
void MotorController::stop() {
    targetLeft_ = targetRight_ = currentLeft_ = currentRight_ = 0.0f;
    applyOutput();
}
 
void MotorController::update(uint32_t dtMs) {
    if (rampRate_ > 0.0f) {
        const float step = rampRate_ * static_cast<float>(dtMs) / 1000.0f;
        currentLeft_ = approach(currentLeft_, targetLeft_, step);
        currentRight_ = approach(currentRight_, targetRight_, step);
    } else {
        currentLeft_ = targetLeft_;
        currentRight_ = targetRight_;
    }
    applyOutput();
}
 
float MotorController::getLeftSpeed() const { return currentLeft_; }
float MotorController::getRightSpeed() const { return currentRight_; }

void MotorController::setMaxSpeed(float percent) {
    maxSpeed_ = clampPercent(percent);
    if (maxSpeed_ < 0.0f) { maxSpeed_ = 0.0f; }
}

float MotorController::getMaxSpeed() const { return maxSpeed_; }

void MotorController::setTrim(float left, float right) {
    leftTrim_ = left < 0.0f ? 0.0f : left;
    rightTrim_ = right < 0.0f ? 0.0f : right;
}
void MotorController::setRampRate(float percentPerSec) { rampRate_ = percentPerSec > 0.0f ? percentPerSec : 0.0f; }

void MotorController::setMinPwm(uint8_t pwm) { minPwm_ = pwm; }

}