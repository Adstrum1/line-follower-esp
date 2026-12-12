#pragma once
#include "core/RemoteInterfaces.h"
#include "hal/NetHalInterfaces.h"

namespace lf {

class WifiManager final : public IWifiManager {
 public:
    WifiManager(IWifiHal& hal, const char* ssid, const char* password);

    void update(uint32_t nowMs) override;
    bool isConnected() const override;
    int8_t getRssi() const override;

 private:
    IWifiHal& hal_;
    const char* ssid_;
    const char* password_;
    bool started_;
    bool connected_;
    uint32_t nextAttempt_;
    uint32_t backoff_;
};

}  // namespace lf
