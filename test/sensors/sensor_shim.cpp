#include "include/SensorSystem.h"

#include <stdint.h>

#if defined(_WIN32)
#define SS_API extern "C" __declspec(dllexport)
#else
#define SS_API extern "C"
#endif

namespace {

class FakeSensorHal : public lf::ISensorHal {
 public:
    explicit FakeSensorHal(uint8_t n) : count_(n) {
        for (uint8_t i = 0; i < lf::kMaxSensors; ++i) { raw_[i] = 0; }
    }
    uint8_t getSensorCount() const override { return count_; }
    uint16_t getSensorRaw(uint8_t index) override { return index < lf::kMaxSensors ? raw_[index] : 0; }

    uint8_t count_;
    uint16_t raw_[lf::kMaxSensors];
};

struct Handle {
    explicit Handle(uint8_t n) : hal(n), sys(hal) {}
    FakeSensorHal hal;
    lf::SensorSystem sys;
};

}  // namespace

SS_API void* ss_create(int count) {
    return new Handle(static_cast<uint8_t>(count));
}

SS_API void ss_destroy(void* h) {
    delete static_cast<Handle*>(h);
}

SS_API void ss_set_raw(void* h, int index, int value) {
    if (index < 0 || index >= lf::kMaxSensors) { return; }
    static_cast<Handle*>(h)->hal.raw_[index] = static_cast<uint16_t>(value);
}

SS_API void ss_set_count(void* h, int count) {
    static_cast<Handle*>(h)->hal.count_ = static_cast<uint8_t>(count);
}

SS_API void ss_update(void* h) {
    static_cast<Handle*>(h)->sys.update();
}

SS_API void ss_frame(void* h, uint8_t* count, uint8_t* mask, uint8_t* active, int16_t* pos, uint8_t* lost) {
    const lf::SensorFrame& f = static_cast<Handle*>(h)->sys.getFrame();
    *count = f.count;
    *mask = f.mask;
    *active = f.activeCount;
    *pos = f.position;
    *lost = f.lineLost ? 1 : 0;
}

SS_API int ss_normalized(void* h, int index) {
    if (index < 0 || index > 255) { return 0; }
    return static_cast<Handle*>(h)->sys.getNormalized(static_cast<uint8_t>(index));
}

SS_API void ss_begin_cal(void* h) {
    static_cast<Handle*>(h)->sys.beginCalibration();
}

SS_API void ss_sample_cal(void* h) {
    static_cast<Handle*>(h)->sys.sampleCalibration();
}

SS_API int ss_end_cal(void* h) {
    return static_cast<Handle*>(h)->sys.endCalibration() ? 1 : 0;
}

SS_API int ss_is_calibrated(void* h) {
    return static_cast<Handle*>(h)->sys.isCalibrated() ? 1 : 0;
}

SS_API void ss_set_threshold(void* h, int t) {
    static_cast<Handle*>(h)->sys.setThreshold(static_cast<uint16_t>(t));
}

SS_API int ss_get_threshold(void* h) {
    return static_cast<Handle*>(h)->sys.getThreshold();
}
