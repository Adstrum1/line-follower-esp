#pragma once
#include "Types.h"

// =====================================================================================

// The state machine (Robot) depends ONLY on these interfaces, so each module can be
// written, tested and replaced independently. Each developer creates a class that
// implements one interface (e.g. class SensorSystem : public ISensorSystem) and gets
// the HAL interface it needs through the constructor (IMotorHal&, ISensorHal&, ...).

// =====================================================================================
namespace lf {

struct ISensorSystem {
  virtual ~ISensorSystem() = default;

  virtual void update() = 0;
  virtual const SensorFrame& getFrame() const = 0;

  virtual uint16_t getNormalized(uint8_t index) const = 0;

  virtual void beginCalibration() = 0;
  virtual void sampleCalibration() = 0;
  virtual bool endCalibration() = 0;
  virtual bool isCalibrated() const = 0;

  virtual void setThreshold(uint16_t t) = 0;
  virtual uint16_t getThreshold() const = 0;

};

struct IMotorController {
  virtual ~IMotorController() = default;

  virtual void setSpeeds(float left, float right) = 0;
  virtual void setCommand(const MotorCommand& c) = 0;
  virtual void pivotLeft(float speed) = 0;
  virtual void pivotRight(float speed) = 0;
  virtual void stop() = 0;
  virtual void update(uint32_t dtMs) = 0;

  virtual float getLeftSpeed() const = 0;
  virtual float getRightSpeed() const = 0;
  virtual void setMaxSpeed(float percent) = 0;
  virtual float getMaxSpeed() const = 0;
  virtual void setTrim(float left, float right) = 0;
  virtual void setRampRate(float percentPerSec) = 0;
  virtual void setMinPwm(uint8_t pwm) = 0;
};

struct ILineFollower {
  virtual ~ILineFollower() = default;

  virtual void reset() = 0;
  virtual MotorCommand compute(const SensorFrame& frame, float dtSec) = 0;

  virtual void setGains(float kp, float ki, float kd) = 0;
  virtual void setBaseSpeed(float percent) = 0;
  virtual float getBaseSpeed() const = 0;
  virtual void setGapSpeed(float percent) = 0;
};

struct ITrackDetector {
  virtual ~ITrackDetector() = default;

  virtual void reset(uint32_t nowMs) = 0;
  virtual TrackEvent update(const SensorFrame& frame, uint32_t nowMs) = 0;
  virtual void observeApproach(const SensorFrame& frame) = 0;

  virtual Exits classify(const SensorFrame& frame) = 0;

  // можливо н епотрібно реалізовувати 
  virtual void setDebounceFrames(uint8_t n) = 0;
  virtual void setLockoutMs(uint32_t ms) = 0; 
  virtual void setGapTimeoutMs(uint32_t ms) = 0; // через скільки без лінії вважати це кінцем, а не розривом
};


struct IRouteManager {
  virtual ~IRouteManager() = default;
 
  virtual void clear() = 0;
 
  virtual bool record(Turn t) = 0;               // false = buffer full
  virtual size_t size() const = 0;
  virtual Turn at(size_t index) const = 0;
  virtual bool hasRoute() const = 0;
  virtual bool isOverflowed() const = 0;
 
  virtual bool recordNode(const NodeInfo& node) = 0;
  virtual size_t nodeCount() const = 0;
  virtual const NodeInfo& getNode(size_t index) const = 0;
  virtual void markNodeVisited(size_t index) = 0;
  virtual void clearNodes() = 0;

  virtual void beginReplay() = 0;
  virtual bool nextReplayTurn(Turn& out) = 0;
  virtual size_t replayRemaining() const = 0;
 
  virtual bool save() = 0;
  virtual bool load() = 0; 
  virtual void describe(char* buf, size_t len) const = 0;  
};

struct IRouteOptimizer {
  virtual ~IRouteOptimizer() = default;
 
  virtual size_t analyze(const IRouteManager& route) const = 0;   // number of removable dead-end detours
  // In place via clear() + record(). "X B Y" -> one turn: LBL->S, LBR->B, LBS->R, RBL->B, SBL->R, SBS->B.
  // Returns true if the route became shorter.
  virtual bool optimize(IRouteManager& route) = 0;
  virtual bool prepareForReplay(IRouteManager& route) = 0;        // calls beginReplay()
};

struct IMazeExplorer {
  virtual ~IMazeExplorer() = default;

  virtual void reset() = 0;

  virtual Turn decide(const Exits& exits) = 0;
  virtual void finish() = 0;
  virtual bool isFinished() const = 0;
  virtual void setStrategy(Strategy s) = 0;
  virtual Strategy getStrategy() const = 0;
};

}  // namespace lf
