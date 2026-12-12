#include "include/RouteManager.h"

namespace lf {

namespace {

constexpr const char* kRouteKey = "route";
constexpr const char* kNodesKey = "nodes";
constexpr size_t kNodeBytes = 7;
constexpr size_t kNodesBlobMax = 1 + kMaxNodes * kNodeBytes;

bool isValidTurn(uint8_t c) {
  return c == static_cast<uint8_t>(Turn::Left) || c == static_cast<uint8_t>(Turn::Straight) ||
         c == static_cast<uint8_t>(Turn::Right) || c == static_cast<uint8_t>(Turn::Back);
}

void packNode(const NodeInfo& n, uint8_t* p) {
  p[0] = n.exits.left ? 1 : 0;
  p[1] = n.exits.straight ? 1 : 0;
  p[2] = n.exits.right ? 1 : 0;
  p[3] = n.exits.finish ? 1 : 0;
  p[4] = static_cast<uint8_t>(n.exits.type);
  p[5] = static_cast<uint8_t>(n.taken);
  p[6] = n.visits;
}

bool isValidNodeRecord(const uint8_t* p) {
  return p[0] <= 1 && p[1] <= 1 && p[2] <= 1 && p[3] <= 1 &&
         p[4] <= static_cast<uint8_t>(NodeType::Ambiguous) && isValidTurn(p[5]);
}

void unpackNode(const uint8_t* p, NodeInfo& n) {
  n.exits.left = p[0] != 0;
  n.exits.straight = p[1] != 0;
  n.exits.right = p[2] != 0;
  n.exits.finish = p[3] != 0;
  n.exits.type = static_cast<NodeType>(p[4]);
  n.taken = static_cast<Turn>(p[5]);
  n.visits = p[6];
}

}  // namespace

RouteManager::RouteManager(IStorageHal& storage)
    : storage_(storage),
      turns_{},
      nodes_{},
      emptyNode_{},
      size_(0),
      nodeCount_(0),
      replayIndex_(0),
      overflowed_(false) {
  emptyNode_.exits.type = NodeType::Straight;
  emptyNode_.taken = Turn::Straight;
  emptyNode_.visits = 0;
}

void RouteManager::clear() {
  size_ = 0;
  replayIndex_ = 0;
  overflowed_ = false;
}

bool RouteManager::record(Turn t) {
  if (size_ >= kMaxRouteLength) {
    overflowed_ = true;
    return false;
  }
  turns_[size_++] = t;
  return true;
}

size_t RouteManager::size() const { return size_; }

Turn RouteManager::at(size_t index) const {
  if (index >= size_) {
    return Turn::Straight;
  }
  return turns_[index];
}

bool RouteManager::hasRoute() const { return size_ > 0 && !overflowed_; }

bool RouteManager::isOverflowed() const { return overflowed_; }

bool RouteManager::recordNode(const NodeInfo& node) {
  if (nodeCount_ >= kMaxNodes) {
    return false;
  }
  nodes_[nodeCount_++] = node;
  return true;
}

size_t RouteManager::nodeCount() const { return nodeCount_; }

const NodeInfo& RouteManager::getNode(size_t index) const {
  if (index >= nodeCount_) {
    return emptyNode_;
  }
  return nodes_[index];
}

void RouteManager::markNodeVisited(size_t index) {
  if (index < nodeCount_ && nodes_[index].visits < 255) {
    ++nodes_[index].visits;
  }
}

void RouteManager::clearNodes() { nodeCount_ = 0; }

void RouteManager::beginReplay() { replayIndex_ = 0; }

bool RouteManager::nextReplayTurn(Turn& out) {
  if (replayIndex_ >= size_) {
    return false;
  }
  out = turns_[replayIndex_++];
  return true;
}

size_t RouteManager::replayRemaining() const { return size_ - replayIndex_; }

bool RouteManager::save() {
  if (size_ == 0 || overflowed_) {
    return false;
  }
  uint8_t turnBuf[kMaxRouteLength];
  for (size_t i = 0; i < size_; ++i) {
    turnBuf[i] = static_cast<uint8_t>(turns_[i]);
  }
  if (!storage_.setBlob(kRouteKey, turnBuf, size_)) {
    return false;
  }
  uint8_t nodeBuf[kNodesBlobMax];
  nodeBuf[0] = static_cast<uint8_t>(nodeCount_);
  for (size_t i = 0; i < nodeCount_; ++i) {
    packNode(nodes_[i], nodeBuf + 1 + i * kNodeBytes);
  }
  return storage_.setBlob(kNodesKey, nodeBuf, 1 + nodeCount_ * kNodeBytes);
}

bool RouteManager::load() {
  uint8_t turnBuf[kMaxRouteLength];
  size_t n = storage_.getBlob(kRouteKey, turnBuf, kMaxRouteLength);
  if (n == 0 || n > kMaxRouteLength) {
    return false;
  }
  for (size_t i = 0; i < n; ++i) {
    if (!isValidTurn(turnBuf[i])) {
      return false;
    }
  }

  uint8_t nodeBuf[kNodesBlobMax];
  size_t m = storage_.getBlob(kNodesKey, nodeBuf, kNodesBlobMax);
  size_t count = 0;
  if (m > 0) {
    count = nodeBuf[0];
    if (count > kMaxNodes || m != 1 + count * kNodeBytes) {
      return false;
    }
    for (size_t i = 0; i < count; ++i) {
      if (!isValidNodeRecord(nodeBuf + 1 + i * kNodeBytes)) {
        return false;
      }
    }
  }

  for (size_t i = 0; i < n; ++i) {
    turns_[i] = static_cast<Turn>(turnBuf[i]);
  }
  size_ = n;
  for (size_t i = 0; i < count; ++i) {
    unpackNode(nodeBuf + 1 + i * kNodeBytes, nodes_[i]);
  }
  nodeCount_ = count;
  replayIndex_ = 0;
  overflowed_ = false;
  return true;
}

void RouteManager::describe(char* buf, size_t len) const {
  if (buf == nullptr || len == 0) {
    return;
  }
  size_t i = 0;
  for (; i < size_ && i + 1 < len; ++i) {
    buf[i] = static_cast<char>(turns_[i]);
  }
  buf[i] = '\0';
}

}  // namespace lf
