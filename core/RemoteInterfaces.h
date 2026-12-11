#pragma once
#include "core/Interfaces.h"

namespace lf {

enum class RemoteCommandType : uint8_t { None, Explore, Replay, Stop, Manual, Drive, RequestMap };

struct RemoteCommand {
  RemoteCommandType type;
  float left;       // Drive only, -100..100 %
  float right;
};

struct IWifiManager {
  virtual ~IWifiManager() = default;
  virtual void update(uint32_t nowMs) = 0;                // reconnect policy with backoff
  virtual bool isConnected() const = 0;
  virtual int8_t getRssi() const = 0;
};

struct IServerLink {
  virtual ~IServerLink() = default;
  virtual void update(uint32_t nowMs) = 0;                // opens / reopens the socket, heartbeat
  virtual bool isConnected() const = 0;                   // Wi-Fi up and socket open
  virtual bool send(const char* message, size_t len) = 0; // non-blocking, false = dropped
  virtual bool receive(char* buf, size_t maxLen) = 0;     // non-blocking, true = one message copied
  virtual bool takeReconnected() = 0;                     // true once after every new connection
};

// The robot publishes events here. Implementations must never block the control loop.
struct ITelemetry {
  virtual ~ITelemetry() = default;
  virtual void update(uint32_t nowMs) = 0;                // flush queue, resend the map after a reconnect
  virtual void onState(RobotState state, FaultCode fault) = 0;
  virtual void onFrame(const SensorFrame& frame) = 0;     // called every tick, the implementation throttles
  virtual void onNode(size_t index, const NodeInfo& node) = 0;
  virtual void onRoute() = 0;                             // exploration finished or map requested
  virtual void onMessage(const char* text) = 0;
};

struct IRemoteControl {
  virtual ~IRemoteControl() = default;
  virtual void update(uint32_t nowMs) = 0;                // read the link, parse messages
  virtual bool poll(RemoteCommand& out) = 0;              // next command, false = none
};

}  // namespace lf