#pragma once
#include "core/RemoteInterfaces.h"
#include "hal/NetHalInterfaces.h"

namespace lf {

class ServerLink final : public IServerLink {
 public:
    ServerLink(IWifiManager& wifi, IWebSocketHal& ws, const char* host, uint16_t port, const char* path);

    void update(uint32_t nowMs) override;
    bool isConnected() const override;
    bool send(const char* message, size_t len) override;
    bool receive(char* buf, size_t maxLen) override;
    bool takeReconnected() override;

 private:
    void sendHeartbeat();

    IWifiManager& wifi_;
    IWebSocketHal& ws_;
    char uri_[96];
    bool started_;
    bool socketEnabled_;
    bool connected_;
    bool reconnected_;
    uint32_t lastHeartbeat_;
    uint32_t nextOpen_;
};

}  // namespace lf
