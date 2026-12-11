#include "include/SensorSystem.h"
#include "include/Config.h"

namespace lf {

namespace {
constexpr uint8_t kDebounceFrames = 2;
constexpr uint16_t kHysteresis = 50;
constexpr uint16_t kDefaultThreshold = 500;
constexpr uint16_t kNormMax = 1000;
constexpr uint16_t kMinCalibrationSpan = cfg::kSensorRawMax / 10;
}  // namespace

SensorSystem::SensorSystem(ISensorHal& hal)
    : hal_(hal), frame_{0, 0, 0, 0, true}, threshold_(kDefaultThreshold),
      calibrating_(false), calibrated_(false) {
    for (uint8_t i = 0; i < kMaxSensors; ++i) {
        norm_[i] = 0;
        min_[i] = 0;
        max_[i] = cfg::kSensorRawMax;
        calMin_[i] = UINT16_MAX;
        calMax_[i] = 0;
        stable_[i] = false;
        counter_[i] = 0;
    }
}

uint8_t SensorSystem::readCount() const {
    const uint8_t n = hal_.getSensorCount();
    return n > kMaxSensors ? kMaxSensors : n;
}

uint16_t SensorSystem::normalize(uint8_t index, uint16_t raw) const {
    const int32_t span = static_cast<int32_t>(max_[index]) - static_cast<int32_t>(min_[index]);
    if (span <= 0) { return 0; }
    int32_t value = (static_cast<int32_t>(raw) - static_cast<int32_t>(min_[index])) * kNormMax / span;
    if (value < 0) { value = 0; }
    if (value > kNormMax) { value = kNormMax; }
    return static_cast<uint16_t>(value);
}

int16_t SensorSystem::computePosition() const {
    const uint8_t count = frame_.count;
    int32_t weighted = 0;
    int32_t sum = 0;
    int32_t plain = 0;
    int32_t active = 0;
    for (uint8_t i = 0; i < count; ++i) {
        if (!stable_[i]) { continue; }
        const int32_t x = count > 1 ? -1000 + 2000 * static_cast<int32_t>(i) / (count - 1) : 0;
        weighted += x * norm_[i];
        sum += norm_[i];
        plain += x;
        ++active;
    }
    int32_t position = sum > 0 ? weighted / sum : plain / active;
    if (position < -1000) { position = -1000; }
    if (position > 1000) { position = 1000; }
    return static_cast<int16_t>(position);
}

void SensorSystem::update() {
    const uint8_t count = readCount();
    uint16_t band = kHysteresis;
    if (band > threshold_ / 2) { band = threshold_ / 2; }
    if (band > (kNormMax - threshold_) / 2) { band = static_cast<uint16_t>((kNormMax - threshold_) / 2); }
    const uint16_t onLevel = threshold_ + band;
    const uint16_t offLevel = threshold_ - band;

    uint8_t mask = 0;
    uint8_t activeCount = 0;
    for (uint8_t i = 0; i < count; ++i) {
        norm_[i] = normalize(i, hal_.getSensorRaw(i));
        const bool wanted = stable_[i] ? !(norm_[i] < offLevel) : norm_[i] >= onLevel;
        if (wanted == stable_[i]) {
            counter_[i] = 0;
        } else if (++counter_[i] >= kDebounceFrames) {
            stable_[i] = wanted;
            counter_[i] = 0;
        }
        if (stable_[i]) {
            mask = static_cast<uint8_t>(mask | (1u << i));
            ++activeCount;
        }
    }

    frame_.count = count;
    frame_.mask = mask;
    frame_.activeCount = activeCount;
    frame_.lineLost = (activeCount == 0);
    // keep last position when line is lost
    if (!frame_.lineLost) { frame_.position = computePosition(); }
}

const SensorFrame& SensorSystem::getFrame() const { return frame_; }

uint16_t SensorSystem::getNormalized(uint8_t index) const {
    return index < frame_.count ? norm_[index] : 0;
}

void SensorSystem::beginCalibration() {
    for (uint8_t i = 0; i < kMaxSensors; ++i) {
        calMin_[i] = UINT16_MAX;
        calMax_[i] = 0;
    }
    calibrating_ = true;
}

void SensorSystem::sampleCalibration() {
    if (!calibrating_) { return; }
    const uint8_t count = readCount();
    for (uint8_t i = 0; i < count; ++i) {
        const uint16_t raw = hal_.getSensorRaw(i);
        if (raw < calMin_[i]) { calMin_[i] = raw; }
        if (raw > calMax_[i]) { calMax_[i] = raw; }
    }
}

bool SensorSystem::endCalibration() {
    calibrating_ = false;
    const uint8_t count = readCount();
    bool ok = count > 0;
    for (uint8_t i = 0; i < count && ok; ++i) {
        ok = calMax_[i] >= calMin_[i] && calMax_[i] - calMin_[i] >= kMinCalibrationSpan;
    }
    calibrated_ = ok;
    if (ok) {
        for (uint8_t i = 0; i < count; ++i) {
            min_[i] = calMin_[i];
            max_[i] = calMax_[i];
        }
    }
    return ok;
}

bool SensorSystem::isCalibrated() const { return calibrated_; }

void SensorSystem::setThreshold(uint16_t t) { threshold_ = t > kNormMax ? kNormMax : t; }

uint16_t SensorSystem::getThreshold() const { return threshold_; }

}  // namespace lf
