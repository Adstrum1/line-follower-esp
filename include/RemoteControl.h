#pragma once
#include "core/RemoteInterfaces.h"

namespace lf {

class RemoteControl final : public IRemoteControl {
 public:
    explicit RemoteControl(IServerLink& link);

    void update(uint32_t nowMs) override;
    bool poll(RemoteCommand& out) override;

 private:
    static constexpr size_t kQueueSize = 8;
    static constexpr size_t kMaxReadPerUpdate = 8;
    static constexpr size_t kMessageSize = 256;

    static bool parse(const char* text, RemoteCommand& out);
    void push(const RemoteCommand& command);

    IServerLink& link_;
    RemoteCommand queue_[kQueueSize];
    size_t head_;
    size_t count_;
};

}  // namespace lf
