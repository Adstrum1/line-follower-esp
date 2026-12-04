#include "include/MazeExplorer.h"

namespace lf {

MazeExplorer::MazeExplorer(Strategy strategy)
    : strategy_(strategy),
      finished_(false),
      nodeCount_(0),
      deadEndCount_(0),
      lastTurn_(Turn::Straight) {}

void MazeExplorer::reset() {
  finished_ = false;
  nodeCount_ = 0;
  deadEndCount_ = 0;
  lastTurn_ = Turn::Straight;
}

Turn MazeExplorer::decide(const Exits& exits) {

  if (exits.finish) {
    finish();
    lastTurn_ = Turn::Straight;
    return lastTurn_;
  }

  ++nodeCount_;

  Turn result = Turn::Back;

  if (strategy_ == Strategy::LeftHand) {
    if (exits.left) {
      result = Turn::Left;
    } else if (exits.straight) {
      result = Turn::Straight;
    } else if (exits.right) {
      result = Turn::Right;
    }
  } else {
    if (exits.right) {
      result = Turn::Right;
    } else if (exits.straight) {
      result = Turn::Straight;
    } else if (exits.left) {
      result = Turn::Left;
    }
  }

  if (result == Turn::Back) {
    ++deadEndCount_;
  }

  lastTurn_ = result;
  return result;
}

void MazeExplorer::finish() { finished_ = true; }

bool MazeExplorer::isFinished() const { return finished_; }

void MazeExplorer::setStrategy(Strategy s) { strategy_ = s; }

Strategy MazeExplorer::getStrategy() const { return strategy_; }

uint16_t MazeExplorer::getNodeCount() const { return nodeCount_; }

uint16_t MazeExplorer::getDeadEndCount() const { return deadEndCount_; }

Turn MazeExplorer::getLastTurn() const { return lastTurn_; }

}
