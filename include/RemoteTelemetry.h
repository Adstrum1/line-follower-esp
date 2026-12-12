#pragma once
#include "core/RemoteInterfaces.h"

namespace lf {

class RemoteTelemetry final : public ITelemetry {
 public:
    RemoteTelemetry(IServerLink& link, const IRouteManager& route, uint8_t frameHz);

    void update(uint32_t nowMs) override;
    void onState(RobotState state, FaultCode fault) override;
    void onFrame(const SensorFrame& frame) override;
    void onNode(size_t index, const NodeInfo& node) override;
    void onRoute() override;
    void onMessage(const char* text) override;

    uint32_t droppedCount() const;

 private:
    static constexpr size_t kSlots = 16;
    static constexpr size_t kSlotSize = 256;
    static constexpr size_t kMaxFlushPerUpdate = 8;
    static constexpr size_t kRouteChunk = 128;

    struct Slot {
        char text[kSlotSize];
        uint16_t len;
    };

    bool push(const char* text, size_t len);
    bool hasFreeSlot() const;
    void pushState();
    void pushFrame();
    void pushNode(size_t index, const NodeInfo& node);
    void pushRouteChunk();
    void generateResync();
    void flush();

    IServerLink& link_;
    const IRouteManager& route_;
    uint8_t frameHz_;

    Slot slots_[kSlots];
    size_t head_;
    size_t count_;
    uint32_t dropped_;

    RobotState state_;
    FaultCode fault_;
    bool haveState_;
    bool statePending_;

    SensorFrame frame_;
    bool framePending_;
    bool haveLastFrame_;
    uint32_t lastFrame_;

    bool nodesPending_;
    size_t nodeCursor_;
    bool routePending_;
    size_t routeCursor_;
};

}  // namespace lf
