#pragma once
#include <stddef.h>
#include <stdint.h>

// Shared data types. Pure data, no behaviour.

namespace lf {

constexpr uint8_t kMaxSensors = 8;

enum class Side : uint8_t { Left = 0, Right = 1 };

enum class Turn : uint8_t { Left = 'L', Straight = 'S', Right = 'R', Back = 'B' };

enum class Strategy : uint8_t { LeftHand, RightHand };

struct MotorCommand {
  float left;    // -100..100 %, negative = reverse
  float right;
};

// Type of a track element, produced by TrackDetector.
enum class NodeType : uint8_t {
  Straight, LeftTurn, RightTurn, TJunction, LeftBranch, RightBranch, Cross, DeadEnd, Finish, Wide, Ambiguous
};

// Snapshot built by SensorSystem every control tick.
struct SensorFrame {
  uint8_t count;         // number of sensors in use
  uint8_t mask;          // bit i = sensor i sees the line (bit 0 = leftmost)
  uint8_t activeCount;   // number of set bits in mask
  int16_t position;      // -1000 (line far left) .. 0 (centred) .. +1000 (line far right)
  bool lineLost;         // no sensor sees the line
};

// What exists around a junction after the robot rolled over it (filled by TrackDetector).
struct Exits {
  bool left;
  bool straight;
  bool right;
  bool finish;           // wide black block under all sensors
  NodeType type;
};

enum class TrackEvent : uint8_t { None, NodeDetected, LineEnd };
 
enum class RobotState : uint8_t { Idle, Calibrating, FollowLine, NodeAdvance, Turning, Manual, Fault };
 
enum class FaultCode : uint8_t { None, CalibrationFailed, TurnTimeout, RouteMismatch, RouteOverflow };

// One record of the maze map, stored by RouteManager.
struct NodeInfo {
  Exits exits;           // what the node looked like on arrival
  Turn taken;            // decision made at this node
  uint8_t visits;        // how many times the robot passed this node (1 = first time)
};

}  // namespace lf
