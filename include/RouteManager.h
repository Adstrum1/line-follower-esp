#pragma once
#include "core/Interfaces.h"
#include "hal/HalInterfaces.h"

namespace lf {

constexpr size_t kMaxRouteLength = 128;
constexpr size_t kMaxNodes = 128;

class RouteManager : public IRouteManager {
 public:
  explicit RouteManager(IStorageHal& storage);

  void clear() override;

  bool record(Turn t) override;
  size_t size() const override;
  Turn at(size_t index) const override;
  bool hasRoute() const override;
  bool isOverflowed() const override;

  bool recordNode(const NodeInfo& node) override;
  size_t nodeCount() const override;
  const NodeInfo& getNode(size_t index) const override;
  void markNodeVisited(size_t index) override;
  void clearNodes() override;

  void beginReplay() override;
  bool nextReplayTurn(Turn& out) override;
  size_t replayRemaining() const override;

  bool save() override;
  bool load() override;
  void describe(char* buf, size_t len) const override;

 private:
  IStorageHal& storage_;
  Turn turns_[kMaxRouteLength];
  NodeInfo nodes_[kMaxNodes];
  NodeInfo emptyNode_;
  size_t size_;
  size_t nodeCount_;
  size_t replayIndex_;
  bool overflowed_;
};

}  // namespace lf
