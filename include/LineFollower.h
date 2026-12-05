#pragma once
#include "core/Interfaces.h"

namespace lf {

///PD line-following controller.
///Input:SensorFrame (line position -1000..+1000, lineLost flag) and dt in seconds.
///Output:MotorCommand{left, right} in percent(-100..100).
///Pure math,no hardware access: MotorController handles clamping, min PWM and ramping.
class LineFollower final : public ILineFollower {
 public:
    LineFollower();
    void reset() override;                       // forget history, keep settings
    MotorCommand compute(const SensorFrame& frame, float dtSec) override;
    void setGains(float kp, float ki, float kd) override;
    void setBaseSpeed(float percent) override;   // speed on a straight line, %
    float getBaseSpeed() const override;
    void setGapSpeed(float percent) override;    // speed while the line is lost, %

 private:
    // Settings(set from outside,not touched by reset)
    float kp_, ki_, kd_;
    float baseSpeed_, gapSpeed_;

    // Memory between ticks(cleared by reset)
    float integral_;     //sum of errors, reserved for I term (ki = 0 for now)
    float prevError_;    //error on the previous tick: used by D and to know
                         //on which side the line was before it disappeared
    bool  hasPrev_;      //false after reset() or line loss -> skip D on next tick
};

}  // namespace lf