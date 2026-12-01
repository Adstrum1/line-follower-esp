#pragma once
#include "core/Interfaces.h"
#include "hal/HalInterfaces.h"

namespace lf {

enum class RobotState : uint8_t { Idle, Calibrating, FollowLine, NodeAdvance, Turning, Fault };

enum class Command : uint8_t { None, Explore, Replay, Stop };

enum class FaultCode : uint8_t { None, CalibrationFailed, TurnTimeout, RouteMismatch, RouteOverflow };

class Robot {
      public:
            Robot(ISystemHal& sys, ISensorSystem& sensors, IMotorController& motors,
                  ILineFollower& follower, ITrackDetector& track, IMazeExplorer& explorer);
            /*
            Robot(ISystemHal& sys, ISensorSystem& sensors, IMotorController& motors,
                  ILineFollower& follower, ITrackDetector& track, IMazeExplorer& explorer,
                  IRouteManager& route); */

            void begin();                    // load saved route, enter IDLE
            void update();                   // call every loop(); runs one control tick when due
            void sendCommand(Command c);     // single input point (button now, remote control later)

            RobotState getState() const;
            FaultCode getFault() const;

      private:
            void enter(RobotState next);
            void fail(FaultCode code);

            void runCalibrating(uint32_t now);
            void runFollowLine(uint32_t now, uint32_t dtMs);
            void runNodeAdvance(uint32_t now);
            void runTurning(uint32_t now);
            void decide(const Exits& exits, uint32_t now);

            ISystemHal& sys_;
            ISensorSystem& sensors_;
            IMotorController& motors_;
            ILineFollower& follower_;
            ITrackDetector& track_;
            IMazeExplorer& explorer_;
            // IRouteManager& route_;

            RobotState state_;
            FaultCode fault_;
            Command pending_;
            bool replaying_;
            Turn turn_;
            uint8_t turnPhase_;             
            uint32_t stateStart_, lastTick_;
};

} 