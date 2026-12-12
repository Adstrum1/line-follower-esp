#include "include/ServerLink.h"
#include "include/Config.h"
#include <stdio.h>

namespace lf {

ServerLink::ServerLink(IWifiManager& wifi, IWebSocketHal& ws, const char* host, uint16_t port, const char* path)
    : wifi_(wifi), ws_(ws), started_(false), socketEnabled_(false), connected_(false),
      reconnected_(false), lastHeartbeat_(0), nextOpen_(0) {
    snprintf(uri_, sizeof(uri_), "ws://%s:%u%s", host, static_cast<unsigned>(port), path);
}

void ServerLink::sendHeartbeat() {
    char text[40];
    const int n = snprintf(text, sizeof(text), "{\"t\":\"hb\",\"rssi\":%d}", static_cast<int>(wifi_.getRssi()));
    if (n > 0 && static_cast<size_t>(n) < sizeof(text)) {
        ws_.send(text, static_cast<size_t>(n));
    }
}

void ServerLink::update(uint32_t nowMs) {
    if (!started_) {
        ws_.setUri(uri_);
        nextOpen_ = nowMs;
        started_ = true;
    }
    if (!wifi_.isConnected()) {
        if (socketEnabled_) {
            ws_.setOpenEnabled(false);
            socketEnabled_ = false;
            nextOpen_ = nowMs;
        }
        connected_ = false;
        return;
    }
    if (ws_.getOpen()) {
        if (!connected_) {
            connected_ = true;
            reconnected_ = true;
            sendHeartbeat();
            lastHeartbeat_ = nowMs;
        } else if (nowMs - lastHeartbeat_ >= cfg::kHeartbeatMs) {
            sendHeartbeat();
            lastHeartbeat_ = nowMs;
        }
        return;
    }
    connected_ = false;
    if (static_cast<int32_t>(nowMs - nextOpen_) >= 0) {
        ws_.setOpenEnabled(true);
        socketEnabled_ = true;
        nextOpen_ = nowMs + cfg::kLinkRetryMs;
    }
}

bool ServerLink::isConnected() const { return wifi_.isConnected() && connected_; }

bool ServerLink::send(const char* message, size_t len) {
    if (!isConnected()) { return false; }
    return ws_.send(message, len);
}

bool ServerLink::receive(char* buf, size_t maxLen) {
    if (maxLen < 2 || !isConnected()) { return false; }
    const size_t n = ws_.receive(buf, maxLen - 1);
    if (n == 0) { return false; }
    buf[n] = '\0';
    return true;
}

bool ServerLink::takeReconnected() {
    const bool value = reconnected_;
    reconnected_ = false;
    return value;
}

}  // namespace lf
