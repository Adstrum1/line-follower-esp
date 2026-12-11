#pragma once
#include "core/Interfaces.h"
#include "core/RemoteInterfaces.h"
#include "hal/HalInterfaces.h"

namespace lf {
 
enum class Command : uint8_t { None, Explore, Replay, Stop, Manual };
 
class Robot {
 public:
  Robot(ISystemHal& sys, ISensorSystem& sensors, IMotorController& motors,
        ILineFollower& follower, ITrackDetector& track, IMazeExplorer& explorer,
        IRouteManager& route, IRouteOptimizer& optimizer);
 
  void begin();
  void update();
  void sendCommand(Command c);
  void setManualDrive(float left, float right);
  void setTelemetry(ITelemetry* telemetry);
  void setRemote(IRemoteControl* remote);
 
  RobotState getState() const;
  FaultCode getFault() const;
 
 private:
  void enter(RobotState next);
  void fail(FaultCode code);
 
  void runCalibrating(uint32_t now);
  void runFollowLine(uint32_t now, uint32_t dtMs);
  void runNodeAdvance(uint32_t now);
  void runTurning(uint32_t now);
  void runManual(uint32_t now);
  void decide(const Exits& exits, uint32_t now);
  void finishExploration();
  void pollRemote();
 
  ISystemHal& sys_;
  ISensorSystem& sensors_;
  IMotorController& motors_;
  ILineFollower& follower_;
  ITrackDetector& track_;
  IMazeExplorer& explorer_;
  IRouteManager& route_;
  IRouteOptimizer& optimizer_;
  ITelemetry* telemetry_;
  IRemoteControl* remote_;
 
  RobotState state_;
  FaultCode fault_;
  Command pending_;
  bool replaying_;
  Turn turn_;
  uint8_t turnPhase_;              // 0 = leaving the old line, 1 = capturing the new one
  uint32_t stateStart_, lastTick_, lastDriveMs_;
};
}  // namespace lf