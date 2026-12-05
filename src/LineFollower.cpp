#include "include/LineFollower.h"

namespace lf {

//If the line was within ±kCenterZone before it disappeared,
//treat it as a gap in the line (go straight); otherwise we overshot a curve.
constexpr float kCenterZone = 0.3f;

LineFollower::LineFollower()
    : kp_(0), ki_(0), kd_(0), baseSpeed_(40), gapSpeed_(30),
      integral_(0), prevError_(0), hasPrev_(false) {}

void LineFollower::reset() {
    integral_ = 0;
    prevError_ = 0;
    hasPrev_ = false;
}

void LineFollower::setGains(float kp, float ki, float kd) { kp_ = kp; ki_ = ki; kd_ = kd; }
void LineFollower::setBaseSpeed(float p) { baseSpeed_ = p; }
float LineFollower::getBaseSpeed() const { return baseSpeed_; }
void LineFollower::setGapSpeed(float p) { gapSpeed_ = p; }

MotorCommand LineFollower::compute(const SensorFrame& f, float dt) {
    // Error: -1 (line far left) .. 0 (centred) .. +1 (line far right)
    float e = f.position / 1000.0f;

    // P term: the further the line is from centre, the harder we turn
    float u = kp_ * e;

    // Line lost: position is meaningless, so don't run PD.
    // Decide by where the line was last seen (prevError_ is kept unchanged).
    if (f.lineLost) {
        hasPrev_ = false;   // when the line comes back, e jumps -> avoid a D spike
        if (prevError_ > kCenterZone) {
            return {gapSpeed_, -gapSpeed_};        // was on the right -> pivot right
        } else if (prevError_ < -kCenterZone) {
            return {-gapSpeed_, gapSpeed_};        // was on the left -> pivot left
        } else {
            return {gapSpeed_, gapSpeed_};         // was centred -> gap, go straight
        }
    }

    // D term: reacts to how fast the line moves, damps oscillation.
    // Skipped on the first tick after reset/line loss (no valid previous error).
    if (dt > 0 && hasPrev_ == true) {
        float rate = (e - prevError_) / dt;
        u += kd_ * rate;
    }

    // Update memory AFTER D, otherwise e - prevError_ would always be 0
    prevError_ = e;
    hasPrev_ = true;

    // Positive u (line on the right) -> left wheel faster -> robot turns right
    return {baseSpeed_ + u, baseSpeed_ - u};
}

}  // namespace lf