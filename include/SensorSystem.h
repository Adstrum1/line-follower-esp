#pragma once
#include "core/Interfaces.h"
#include "hal/HalInterfaces.h"

namespace lf {

class SensorSystem final : public ISensorSystem {
 public:
    explicit SensorSystem(ISensorHal& hal);
    void update() override;
    const SensorFrame& getFrame() const override;
    uint16_t getNormalized(uint8_t index) const override;   // 0 = floor, 1000 = line
    void beginCalibration() override;
    void sampleCalibration() override;
    bool endCalibration() override;
    bool isCalibrated() const override;
    void setThreshold(uint16_t t) override;
    uint16_t getThreshold() const override;

 private:
    uint8_t readCount() const;
    uint16_t normalize(uint8_t index, uint16_t raw) const;
    int16_t computePosition() const;

    ISensorHal& hal_;
    SensorFrame frame_;
    uint16_t norm_[kMaxSensors];
    uint16_t min_[kMaxSensors];
    uint16_t max_[kMaxSensors];
    uint16_t calMin_[kMaxSensors];
    uint16_t calMax_[kMaxSensors];
    bool stable_[kMaxSensors];
    uint8_t counter_[kMaxSensors];
    uint16_t threshold_;
    bool calibrating_;
    bool calibrated_;
};

}  // namespace lf
