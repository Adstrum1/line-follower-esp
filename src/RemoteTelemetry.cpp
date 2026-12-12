#include "include/RemoteTelemetry.h"
#include <stdio.h>
#include <string.h>

namespace lf {

namespace {

const char* stateName(RobotState state) {
    switch (state) {
        case RobotState::Idle: return "Idle";
        case RobotState::Calibrating: return "Calibrating";
        case RobotState::FollowLine: return "FollowLine";
        case RobotState::NodeAdvance: return "NodeAdvance";
        case RobotState::Turning: return "Turning";
        case RobotState::Manual: return "Manual";
        case RobotState::Fault: return "Fault";
    }
    return "Idle";
}

const char* faultName(FaultCode fault) {
    switch (fault) {
        case FaultCode::None: return "None";
        case FaultCode::CalibrationFailed: return "CalibrationFailed";
        case FaultCode::TurnTimeout: return "TurnTimeout";
        case FaultCode::RouteMismatch: return "RouteMismatch";
        case FaultCode::RouteOverflow: return "RouteOverflow";
    }
    return "None";
}

const char* nodeTypeName(NodeType type) {
    switch (type) {
        case NodeType::Straight: return "Straight";
        case NodeType::LeftTurn: return "LeftTurn";
        case NodeType::RightTurn: return "RightTurn";
        case NodeType::TJunction: return "TJunction";
        case NodeType::LeftBranch: return "LeftBranch";
        case NodeType::RightBranch: return "RightBranch";
        case NodeType::Cross: return "Cross";
        case NodeType::DeadEnd: return "DeadEnd";
        case NodeType::Finish: return "Finish";
        case NodeType::Wide: return "Wide";
        case NodeType::Ambiguous: return "Ambiguous";
    }
    return "Straight";
}

char turnChar(Turn turn) {
    switch (turn) {
        case Turn::Left: return 'L';
        case Turn::Straight: return 'S';
        case Turn::Right: return 'R';
        case Turn::Back: return 'B';
    }
    return 'S';
}

}  // namespace

RemoteTelemetry::RemoteTelemetry(IServerLink& link, const IRouteManager& route, uint8_t frameHz)
    : link_(link), route_(route), frameHz_(frameHz), head_(0), count_(0), dropped_(0),
      state_(RobotState::Idle), fault_(FaultCode::None), haveState_(false), statePending_(false),
      frame_{}, framePending_(false), haveLastFrame_(false), lastFrame_(0),
      nodesPending_(false), nodeCursor_(0), routePending_(false), routeCursor_(0) {
    memset(slots_, 0, sizeof(slots_));
}

uint32_t RemoteTelemetry::droppedCount() const { return dropped_; }

bool RemoteTelemetry::hasFreeSlot() const { return count_ < kSlots; }

bool RemoteTelemetry::push(const char* text, size_t len) {
    if (!hasFreeSlot() || len >= kSlotSize) {
        dropped_++;
        return false;
    }
    Slot& slot = slots_[(head_ + count_) % kSlots];
    memcpy(slot.text, text, len);
    slot.text[len] = '\0';
    slot.len = static_cast<uint16_t>(len);
    count_++;
    return true;
}

void RemoteTelemetry::pushState() {
    char text[kSlotSize];
    const int n = snprintf(text, sizeof(text), "{\"t\":\"state\",\"state\":\"%s\",\"fault\":\"%s\"}",
                           stateName(state_), faultName(fault_));
    if (n > 0 && static_cast<size_t>(n) < sizeof(text)) { push(text, static_cast<size_t>(n)); }
}

void RemoteTelemetry::pushFrame() {
    char text[kSlotSize];
    const int n = snprintf(text, sizeof(text), "{\"t\":\"frame\",\"mask\":%u,\"pos\":%d,\"lost\":%d}",
                           static_cast<unsigned>(frame_.mask), static_cast<int>(frame_.position),
                           frame_.lineLost ? 1 : 0);
    if (n > 0 && static_cast<size_t>(n) < sizeof(text)) { push(text, static_cast<size_t>(n)); }
}

void RemoteTelemetry::pushNode(size_t index, const NodeInfo& node) {
    char text[kSlotSize];
    const int n = snprintf(text, sizeof(text),
                           "{\"t\":\"node\",\"i\":%u,\"type\":\"%s\",\"l\":%d,\"s\":%d,\"r\":%d,\"f\":%d,"
                           "\"taken\":\"%c\",\"visits\":%u}",
                           static_cast<unsigned>(index), nodeTypeName(node.exits.type),
                           node.exits.left ? 1 : 0, node.exits.straight ? 1 : 0,
                           node.exits.right ? 1 : 0, node.exits.finish ? 1 : 0,
                           turnChar(node.taken), static_cast<unsigned>(node.visits));
    if (n > 0 && static_cast<size_t>(n) < sizeof(text)) { push(text, static_cast<size_t>(n)); }
}

void RemoteTelemetry::pushRouteChunk() {
    char text[kSlotSize];
    const size_t total = route_.size();
    size_t chunk = 0;
    if (routeCursor_ < total) {
        chunk = total - routeCursor_;
        if (chunk > kRouteChunk) { chunk = kRouteChunk; }
    }
    if (chunk == 0 && routeCursor_ > 0) {
        routePending_ = false;
        return;
    }
    int n = snprintf(text, sizeof(text), "{\"t\":\"route\",\"from\":%u,\"turns\":\"",
                     static_cast<unsigned>(routeCursor_));
    if (n <= 0 || static_cast<size_t>(n) + chunk + 2 >= sizeof(text)) {
        routePending_ = false;
        return;
    }
    size_t pos = static_cast<size_t>(n);
    for (size_t i = 0; i < chunk; i++) {
        text[pos++] = turnChar(route_.at(routeCursor_ + i));
    }
    text[pos++] = '"';
    text[pos++] = '}';
    push(text, pos);
    routeCursor_ += chunk;
    if (routeCursor_ >= total) { routePending_ = false; }
}

void RemoteTelemetry::onState(RobotState state, FaultCode fault) {
    state_ = state;
    fault_ = fault;
    haveState_ = true;
    pushState();
}

void RemoteTelemetry::onFrame(const SensorFrame& frame) {
    frame_ = frame;
    framePending_ = true;
}

void RemoteTelemetry::onNode(size_t index, const NodeInfo& node) { pushNode(index, node); }

void RemoteTelemetry::onRoute() {
    routeCursor_ = 0;
    routePending_ = true;
}

void RemoteTelemetry::onMessage(const char* text) {
    static const char kHex[] = "0123456789abcdef";
    char out[kSlotSize];
    const char prefix[] = "{\"t\":\"msg\",\"text\":\"";
    const size_t prefixLen = sizeof(prefix) - 1;
    memcpy(out, prefix, prefixLen);
    size_t pos = prefixLen;
    const size_t limit = kSlotSize - 1 - 2;
    for (const char* p = text; p != nullptr && *p != '\0'; p++) {
        const unsigned char c = static_cast<unsigned char>(*p);
        char piece[6];
        size_t pieceLen = 0;
        if (c == '"' || c == '\\') {
            piece[pieceLen++] = '\\';
            piece[pieceLen++] = static_cast<char>(c);
        } else if (c == '\n') {
            piece[pieceLen++] = '\\';
            piece[pieceLen++] = 'n';
        } else if (c == '\r') {
            piece[pieceLen++] = '\\';
            piece[pieceLen++] = 'r';
        } else if (c == '\t') {
            piece[pieceLen++] = '\\';
            piece[pieceLen++] = 't';
        } else if (c < 0x20) {
            piece[pieceLen++] = '\\';
            piece[pieceLen++] = 'u';
            piece[pieceLen++] = '0';
            piece[pieceLen++] = '0';
            piece[pieceLen++] = kHex[c >> 4];
            piece[pieceLen++] = kHex[c & 0x0F];
        } else {
            piece[pieceLen++] = static_cast<char>(c);
        }
        if (pos + pieceLen > limit) { break; }
        memcpy(out + pos, piece, pieceLen);
        pos += pieceLen;
    }
    out[pos++] = '"';
    out[pos++] = '}';
    push(out, pos);
}

void RemoteTelemetry::generateResync() {
    if (statePending_ && hasFreeSlot()) {
        pushState();
        statePending_ = false;
    }
    while (nodesPending_ && nodeCursor_ < route_.nodeCount() && hasFreeSlot()) {
        pushNode(nodeCursor_, route_.getNode(nodeCursor_));
        nodeCursor_++;
    }
    if (nodesPending_ && nodeCursor_ >= route_.nodeCount()) { nodesPending_ = false; }
    while (!nodesPending_ && routePending_ && hasFreeSlot()) {
        pushRouteChunk();
    }
}

void RemoteTelemetry::flush() {
    for (size_t sent = 0; sent < kMaxFlushPerUpdate && count_ > 0 && link_.isConnected(); sent++) {
        const Slot& slot = slots_[head_];
        if (!link_.send(slot.text, slot.len)) { break; }
        head_ = (head_ + 1) % kSlots;
        count_--;
    }
}

void RemoteTelemetry::update(uint32_t nowMs) {
    if (link_.takeReconnected()) {
        statePending_ = haveState_;
        nodesPending_ = true;
        nodeCursor_ = 0;
        routePending_ = true;
        routeCursor_ = 0;
    }
    if (framePending_) {
        if (!link_.isConnected()) {
            framePending_ = false;
        } else if (frameHz_ != 0) {
            const uint32_t interval = 1000u / frameHz_;
            if (!haveLastFrame_ || nowMs - lastFrame_ >= interval) {
                pushFrame();
                lastFrame_ = nowMs;
                haveLastFrame_ = true;
                framePending_ = false;
            }
        }
    }
    if (link_.isConnected()) { generateResync(); }
    flush();
}

}  // namespace lf
