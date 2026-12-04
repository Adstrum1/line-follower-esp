#pragma once
#include "core/Interfaces.h"

namespace lf {

class MazeExplorer : public IMazeExplorer {
 public:
  explicit MazeExplorer(Strategy strategy = Strategy::LeftHand);

  void reset() override;
  Turn decide(const Exits& exits) override;
  void finish() override;
  bool isFinished() const override;
  void setStrategy(Strategy s) override;
  Strategy getStrategy() const override;

  uint16_t getNodeCount() const;
  uint16_t getDeadEndCount() const;
  Turn getLastTurn() const;

 private:
  Strategy strategy_;
  bool finished_;
  uint16_t nodeCount_;
  uint16_t deadEndCount_;
  Turn lastTurn_;
};

}
