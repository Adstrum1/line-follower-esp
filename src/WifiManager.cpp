#include "include/WifiManager.h"
#include "include/Config.h"

namespace lf {

namespace {
constexpr uint32_t kBackoffStartMs = 1000;
}

WifiManager::WifiManager(IWifiHal& hal, const char* ssid, const char* password)
    : hal_(hal), ssid_(ssid), password_(password), started_(false), connected_(false),
      nextAttempt_(0), backoff_(kBackoffStartMs) {}

void WifiManager::update(uint32_t nowMs) {
    if (!started_) {
        hal_.setCredentials(ssid_, password_);
        nextAttempt_ = nowMs;
        started_ = true;
    }
    if (hal_.getConnected()) {
        connected_ = true;
        backoff_ = kBackoffStartMs;
        return;
    }
    if (connected_) {
        connected_ = false;
        nextAttempt_ = nowMs;
        backoff_ = kBackoffStartMs;
    }
    if (static_cast<int32_t>(nowMs - nextAttempt_) >= 0) {
        hal_.setConnectEnabled(true);
        nextAttempt_ = nowMs + backoff_;
        backoff_ = backoff_ * 2;
        if (backoff_ > cfg::kWifiBackoffMaxMs) { backoff_ = cfg::kWifiBackoffMaxMs; }
    }
}

bool WifiManager::isConnected() const { return connected_; }

int8_t WifiManager::getRssi() const { return connected_ ? hal_.getRssi() : 0; }

}  // namespace lf
