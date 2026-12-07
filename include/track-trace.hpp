#pragma once

#include "core/Interfaces.h"

namespace lf {

enum class TrackNodeType : uint8_t {
  Unknown,
  Straight,
  LeftTurn,
  RightTurn,
  TJunction,
  Crossroads,
  DeadEnd,
  Wide,
  Ambiguous,
  Finish
};

struct TrackNode {
  TrackNodeType type;
  Exits exits;
  uint8_t approachMask;
  uint8_t observedMask;
  bool valid;
};

class TrackTrace final : public ITrackDetector {
 public:
  explicit TrackTrace(uint8_t debounceFrames = 3, uint32_t lockoutMs = 150,
                      uint32_t gapTimeoutMs = 250);

  void reset(uint32_t nowMs) override;
  TrackEvent update(const SensorFrame& frame, uint32_t nowMs) override;
  void observeApproach(const SensorFrame& frame) override;
  Exits classify(const SensorFrame& frame) override;

  void setDebounceFrames(uint8_t n) override;
  void setLockoutMs(uint32_t ms) override;
  void setGapTimeoutMs(uint32_t ms) override;

  bool isStraightSegment() const;
  const TrackNode& getLastNode() const;

 private:
  static uint8_t sensorMask(const SensorFrame& frame);
  static uint8_t countBits(uint8_t value);
  static bool hasCentralSensor(uint8_t mask, uint8_t count);
  static bool hasLeftSensor(uint8_t mask, uint8_t count);
  static bool hasRightSensor(uint8_t mask, uint8_t count);
  static uint8_t fullMask(uint8_t count);

  void updateStraightState(const SensorFrame& frame, uint8_t mask);
  void recordNode(const SensorFrame& frame, uint8_t mask);

  uint8_t debounceFrames_;
  uint32_t lockoutMs_;
  uint32_t gapTimeoutMs_;
  uint32_t lastLineSeenMs_;
  uint32_t lastNodeMs_;
  uint8_t nodeCandidateFrames_;
  uint8_t nodeClearFrames_;
  uint8_t straightFrames_;
  uint8_t observedMask_;
  uint8_t approachMask_;
  int16_t previousPosition_;
  bool havePreviousPosition_;
  bool nodeLatched_;
  bool gapReported_;
  bool wideObserved_;
  bool finishObserved_;
  TrackNode lastNode_;
};

}  // namespace lf
