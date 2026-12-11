#include "include/track-trace.hpp"

namespace lf {
namespace {

uint8_t incrementSaturated(uint8_t value) {
  return value == 0xFF ? value : static_cast<uint8_t>(value + 1);
}

}

TrackTrace::TrackTrace(uint8_t debounceFrames, uint32_t lockoutMs,
                       uint32_t gapTimeoutMs)
    : debounceFrames_(debounceFrames == 0 ? 1 : debounceFrames),
      lockoutMs_(lockoutMs),
      gapTimeoutMs_(gapTimeoutMs),
      lastLineSeenMs_(0),
      lastNodeMs_(0),
      nodeCandidateFrames_(0),
      nodeClearFrames_(0),
      straightFrames_(0),
      observedMask_(0),
      approachMask_(0),
      previousPosition_(0),
      havePreviousPosition_(false),
      nodeLatched_(false),
      gapReported_(false),
      wideObserved_(false),
      finishObserved_(false),
      lastNode_{NodeType::Ambiguous,
            {false, false, false, false, NodeType::Ambiguous}, 0, 0,
            false} {}

void TrackTrace::reset(uint32_t nowMs) {
  lastLineSeenMs_ = nowMs;
  lastNodeMs_ = nowMs - lockoutMs_;
  nodeCandidateFrames_ = 0;
  nodeClearFrames_ = 0;
  straightFrames_ = 0;
  observedMask_ = 0;
  approachMask_ = 0;
  previousPosition_ = 0;
  havePreviousPosition_ = false;
  nodeLatched_ = false;
  gapReported_ = false;
  wideObserved_ = false;
  finishObserved_ = false;
  lastNode_ = {NodeType::Ambiguous,
               {false, false, false, false, NodeType::Ambiguous}, 0, 0,
               false};
}

TrackEvent TrackTrace::update(const SensorFrame& frame, uint32_t nowMs) {
  const uint8_t mask = sensorMask(frame);
  const bool validFrame = frame.count >= 3 && frame.count <= kMaxSensors;
  const bool linePresent = validFrame && !frame.lineLost && mask != 0;

  if (linePresent) {
    lastLineSeenMs_ = nowMs;
    gapReported_ = false;
  }

  const bool outerSensorActive =
      validFrame && (hasLeftSensor(mask, frame.count) ||
                     hasRightSensor(mask, frame.count));
  const bool widePattern =
      validFrame && frame.count >= 5 &&
      countBits(mask) >= static_cast<uint8_t>(frame.count - 1);
  const bool nodeCandidate = linePresent && (outerSensorActive || widePattern);

  if (nodeCandidate) {
    if (nodeCandidateFrames_ == 0) {
      observedMask_ = 0;
      wideObserved_ = false;
      finishObserved_ = false;
    }
    nodeCandidateFrames_ = incrementSaturated(nodeCandidateFrames_);
    nodeClearFrames_ = 0;
    recordNode(frame, mask);
  } else {
    nodeCandidateFrames_ = 0;
    if (nodeLatched_) {
      nodeClearFrames_ = incrementSaturated(nodeClearFrames_);
      if (nodeClearFrames_ >= debounceFrames_) {
        nodeLatched_ = false;
        nodeClearFrames_ = 0;
      }
    }
  }

  updateStraightState(frame, mask);

  if (!linePresent && !gapReported_ &&
      static_cast<uint32_t>(nowMs - lastLineSeenMs_) >= gapTimeoutMs_) {
    gapReported_ = true;
    lastNode_ = {NodeType::DeadEnd,
           {false, false, false, false, NodeType::DeadEnd},
                 approachMask_, mask, true};
    return TrackEvent::LineEnd;
  }

  if (!nodeLatched_ && nodeCandidateFrames_ >= debounceFrames_ &&
      static_cast<uint32_t>(nowMs - lastNodeMs_) >= lockoutMs_) {
    nodeLatched_ = true;
    lastNodeMs_ = nowMs;
    return TrackEvent::NodeDetected;
  }

  return TrackEvent::None;
}

void TrackTrace::observeApproach(const SensorFrame& frame) {
  if (frame.count < 3 || frame.count > kMaxSensors) {
    approachMask_ = 0;
    return;
  }

  approachMask_ = sensorMask(frame);
}

Exits TrackTrace::classify(const SensorFrame& frame) {
  Exits exits{false, false, false, false, NodeType::Ambiguous};
  const bool validFrame = frame.count >= 3 && frame.count <= kMaxSensors;
  if (!validFrame) {
    lastNode_ = {NodeType::Ambiguous, exits, approachMask_, 0, false};
    return exits;
  }

  // Side branches come from everything seen while crossing the node;
  // "straight" and "finish" only from the frame at the end of the roll-over.
  const uint8_t crossed = observedMask_;
  const uint8_t after = sensorMask(frame);
  const uint8_t afterCount = countBits(after);

  exits.left = hasLeftSensor(crossed, frame.count);
  exits.right = hasRightSensor(crossed, frame.count);
  exits.straight = hasCentralSensor(after, frame.count);
  exits.finish = after == fullMask(frame.count);
  const bool wide = !exits.finish && frame.count >= 5 &&
                    afterCount >= static_cast<uint8_t>(frame.count - 1);

  NodeType type = NodeType::Ambiguous;
  if (exits.finish) {
    type = NodeType::Finish;
  } else if (wide) {
    type = NodeType::Wide;
  } else if (exits.left && exits.straight && exits.right) {
    type = NodeType::Cross;
  } else if (exits.left && exits.right) {
    type = NodeType::TJunction;
  } else if (exits.left && exits.straight) {
    type = NodeType::LeftBranch;
  } else if (exits.right && exits.straight) {
    type = NodeType::RightBranch;
  } else if (exits.left) {
    type = NodeType::LeftTurn;
  } else if (exits.right) {
    type = NodeType::RightTurn;
  } else if (exits.straight) {
    type = NodeType::Straight;
  } else if (gapReported_) {
    type = NodeType::DeadEnd;
  }
  exits.type = type;

  lastNode_ = {type, exits, approachMask_, crossed, true};
  observedMask_ = 0;
  wideObserved_ = false;
  finishObserved_ = false;
  approachMask_ = 0;
  return exits;
}

void TrackTrace::setDebounceFrames(uint8_t n) {
  debounceFrames_ = n == 0 ? 1 : n;
}

void TrackTrace::setLockoutMs(uint32_t ms) { lockoutMs_ = ms; }

void TrackTrace::setGapTimeoutMs(uint32_t ms) { gapTimeoutMs_ = ms; }

bool TrackTrace::isStraightSegment() const {
  return straightFrames_ >= debounceFrames_;
}

const TrackNode& TrackTrace::getLastNode() const { return lastNode_; }

uint8_t TrackTrace::sensorMask(const SensorFrame& frame) {
  return static_cast<uint8_t>(frame.mask & fullMask(frame.count));
}

uint8_t TrackTrace::countBits(uint8_t value) {
  uint8_t count = 0;
  while (value != 0) {
    count = static_cast<uint8_t>(count + (value & 1));
    value = static_cast<uint8_t>(value >> 1);
  }
  return count;
}

bool TrackTrace::hasCentralSensor(uint8_t mask, uint8_t count) {
  if (count < 3 || count > kMaxSensors) {
    return false;
  }
  const uint8_t first = static_cast<uint8_t>(count / 3);
  const uint8_t last = static_cast<uint8_t>(count - 1 - count / 3);
  for (uint8_t i = first; i <= last; ++i) {
    if ((mask & static_cast<uint8_t>(1U << i)) != 0) {
      return true;
    }
  }
  return false;
}

bool TrackTrace::hasLeftSensor(uint8_t mask, uint8_t count) {
  return (mask & 0x01) != 0 && count != 0 && count <= kMaxSensors;
}

bool TrackTrace::hasRightSensor(uint8_t mask, uint8_t count) {
  return count != 0 && count <= kMaxSensors &&
         (mask & static_cast<uint8_t>(1U << (count - 1))) != 0;
}

uint8_t TrackTrace::fullMask(uint8_t count) {
  if (count == 0) {
    return 0;
  }
  if (count >= kMaxSensors) {
    return 0xFF;
  }
  return static_cast<uint8_t>((1U << count) - 1U);
}

void TrackTrace::updateStraightState(const SensorFrame& frame, uint8_t mask) {
  const bool validFrame = frame.count >= 3 && frame.count <= kMaxSensors;
  const int32_t position = frame.position;
  const int32_t delta =
      position - static_cast<int32_t>(previousPosition_);
  const int32_t absoluteDelta = delta < 0 ? -delta : delta;
  const bool centered = position >= -250 && position <= 250;
  const bool narrowPattern = countBits(mask) <= 2;
  const bool noOuterSensors = validFrame &&
      !hasLeftSensor(mask, frame.count) && !hasRightSensor(mask, frame.count);

  if (validFrame && !frame.lineLost && mask != 0 && centered &&
      narrowPattern && noOuterSensors &&
      (!havePreviousPosition_ || absoluteDelta <= 150)) {
    straightFrames_ = incrementSaturated(straightFrames_);
  } else {
    straightFrames_ = 0;
  }

  previousPosition_ = frame.position;
  havePreviousPosition_ = validFrame;
}

void TrackTrace::recordNode(const SensorFrame& frame, uint8_t mask) {
  observedMask_ = static_cast<uint8_t>(observedMask_ | mask);
  if (frame.count >= 5 && frame.count <= kMaxSensors) {
    const uint8_t activeCount = countBits(mask);
    wideObserved_ = wideObserved_ ||
                    activeCount >= static_cast<uint8_t>(frame.count - 1);
  }
  finishObserved_ = finishObserved_ || mask == fullMask(frame.count);
}

}  // namespace lf