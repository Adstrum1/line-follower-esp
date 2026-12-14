// Maze test: the robot explores a line maze by itself using the existing modules.
//
//   SensorSystem  -> SensorFrame (mask, position, lineLost)
//   LineFollower  -> PD correction between nodes (keeps the robot on the line)
//   TrackTrace    -> NodeDetected / LineEnd events + classify() = which exits exist
//   MazeExplorer  -> left-hand / right-hand rule: which way to go
//   RouteManager  -> records the turns (L/S/R/B) and the nodes, saved to NVS at the finish
//
// Phases:
//   Follow  : PD line following until TrackTrace reports a node or the end of the line
//   Advance : drive straight a bit so the WHEEL AXLE stands on the node centre
//             (TrackTrace keeps collecting what the outer sensors saw)
//   Turn    : pivot on the spot: first leave the old line, then catch the new one
//   Done / Fault
//
// Usage (no laptop needed while driving):
//   power on -> LED blinks every 0.5 s (waiting) -> put robot on the line -> press BOOT
//   -> LED blinks fast for 3 s -> robot starts. LED ON = following, OFF = at a node / turning.
//   Hold BOOT while driving = emergency stop.
//   After the run: LED slow blink = finish reached, fast blink = fault/stop. BOOT = back to waiting.
//   The run log is saved to NVS: connect the laptop, open the serial monitor, press EN -> it prints.
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "include/Config.h"
#include "include/LineFollower.h"
#include "include/MazeExplorer.h"
#include "include/MotorController.h"
#include "include/RouteManager.h"
#include "include/SensorSystem.h"
#include "include/track-trace.hpp"

namespace lf {

// ---------------- run log ----------------
// Everything MazeRunner prints also goes into this buffer. app_main saves it to NVS when the
// run ends, and prints it on the next boot -> you can read the log after an untethered run.
constexpr size_t kRunLogSize = 3000;
static char g_runLog[kRunLogSize];
static size_t g_runLogLen = 0;

static void runLogClear() {
  g_runLogLen = 0;
  g_runLog[0] = '\0';
}

static void logf(const char* fmt, ...) {
  char line[160];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(line, sizeof(line), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n >= static_cast<int>(sizeof(line))) n = sizeof(line) - 1;
  fputs(line, stdout);
  if (g_runLogLen + n + 1 > kRunLogSize) {
    // full: drop the oldest half, the end of the run is the interesting part
    static const char kCut[] = "...(older lines dropped)\n";
    const size_t keep = g_runLogLen / 2;
    memmove(g_runLog, g_runLog + (g_runLogLen - keep), keep);
    memcpy(g_runLog + keep, kCut, sizeof(kCut) - 1);
    g_runLogLen = keep + sizeof(kCut) - 1;
  }
  memcpy(g_runLog + g_runLogLen, line, n);
  g_runLogLen += n;
  g_runLog[g_runLogLen] = '\0';
}

// All numbers you will tune on the real track live here.
struct MazeParams {
  // PD for LineFollower (error -1..+1 -> correction in %)
  float kp = 30.0f;
  float ki = 0.0f;
  float kd = 1.5f;
  float baseSpeed = 35.0f;      // % on straight lines
  float gapSpeed = 25.0f;       // % while the line is lost (LineFollower's own reaction)

  // Advance over a node: sensor bar -> wheel axle distance. Tune so the robot
  // stops with the axle on the crossing (measure: distance_mm / speed_mm_per_s).
  float advanceSpeed = 30.0f;
  uint32_t advanceMs = 230;

  // Pivot turns
  float turnSpeed = 40.0f;      // % while searching
  float turnSlowSpeed = 28.0f;  // % after the outer sensor saw the new line (less overshoot)
  uint32_t turnLeaveMinMs = 120;   // min time before we accept "old line left the centre"
  uint32_t backLeaveMinMs = 300;   // same for a U-turn at a dead end
  uint32_t turnTimeoutMs = 3000;   // no line after this -> Fault

  // Right after a turn the robot is not aligned yet: the line sits near an outer sensor and
  // TrackTrace would report a fake node. Nodes are ignored until TrackTrace::isStraightSegment()
  // (line centred, no outer sensors) but at least min and at most max ms.
  uint32_t ignoreNodesAfterTurnMinMs = 100;
  uint32_t ignoreNodesAfterTurnMaxMs = 800;
  uint32_t runTimeoutMs = 180000;         // 3 min safety limit

  Strategy strategy = Strategy::LeftHand;
};

static const char* nodeName(NodeType t) {
  switch (t) {
    case NodeType::Straight: return "Straight";
    case NodeType::LeftTurn: return "LeftTurn";
    case NodeType::RightTurn: return "RightTurn";
    case NodeType::TJunction: return "T";
    case NodeType::LeftBranch: return "LeftBranch";
    case NodeType::RightBranch: return "RightBranch";
    case NodeType::Cross: return "Cross";
    case NodeType::DeadEnd: return "DeadEnd";
    case NodeType::Finish: return "Finish";
    case NodeType::Wide: return "Wide";
    default: return "Ambiguous";
  }
}

class MazeRunner {
 public:
  enum class Phase : uint8_t { Idle, Follow, Advance, Turn, Done, Fault };

  MazeRunner(ISensorSystem& sensors, IMotorController& motors, ILineFollower& follower,
             TrackTrace& track, MazeExplorer& explorer, IRouteManager& route)
      : sensors_(sensors), motors_(motors), follower_(follower), track_(track),
        explorer_(explorer), route_(route), p_() {}

  void setParams(const MazeParams& p) { p_ = p; }
  const MazeParams& params() const { return p_; }

  void start(uint32_t now) {
    follower_.setGains(p_.kp, p_.ki, p_.kd);
    follower_.setBaseSpeed(p_.baseSpeed);
    follower_.setGapSpeed(p_.gapSpeed);
    follower_.reset();
    explorer_.setStrategy(p_.strategy);
    explorer_.reset();
    route_.clear();
    route_.clearNodes();
    sensors_.update();
    track_.reset(now);
    startMs_ = lastTick_ = phaseStart_ = now;
    settling_ = false;
    phase_ = Phase::Follow;
    runLogClear();
    logf("[%6lu] START strategy=%s kp=%.1f kd=%.2f base=%.0f adv=%.0f%%/%lums turn=%.0f/%.0f\n", ms(now),
         p_.strategy == Strategy::LeftHand ? "LEFT" : "RIGHT", static_cast<double>(p_.kp),
         static_cast<double>(p_.kd), static_cast<double>(p_.baseSpeed), static_cast<double>(p_.advanceSpeed),
         ms(p_.advanceMs), static_cast<double>(p_.turnSpeed), static_cast<double>(p_.turnSlowSpeed));
  }

  // Call every few ms (5 ms in app_main). Reads sensors, decides, drives motors.
  void tick(uint32_t now) {
    uint32_t dtMs = now - lastTick_;
    if (dtMs == 0) dtMs = 1;
    lastTick_ = now;

    sensors_.update();
    const SensorFrame& f = sensors_.getFrame();

    if (running() && now - startMs_ > p_.runTimeoutMs) {
      fault(now, "run timeout");
    }

    switch (phase_) {
      case Phase::Follow: tickFollow(f, now, dtMs); break;
      case Phase::Advance: tickAdvance(f, now); break;
      case Phase::Turn: tickTurn(f, now); break;
      default: motors_.setSpeeds(0, 0); break;
    }
    motors_.update(dtMs);
  }

  void abort(uint32_t now, const char* why) { fault(now, why); }

  bool running() const { return phase_ == Phase::Follow || phase_ == Phase::Advance || phase_ == Phase::Turn; }
  Phase phase() const { return phase_; }

  void printSummary() const {
    char buf[kMaxRouteLength + 1];
    route_.describe(buf, sizeof(buf));
    logf("route (%u turns): %s\n", static_cast<unsigned>(route_.size()), buf);
    logf("nodes=%u dead ends=%u\n", static_cast<unsigned>(explorer_.getNodeCount()), static_cast<unsigned>(explorer_.getDeadEndCount()));
  }

 private:
  static unsigned long ms(uint32_t t) { return static_cast<unsigned long>(t); }

  static uint8_t bit(uint8_t i) { return static_cast<uint8_t>(1u << i); }
  // Middle sensors (for 5 sensors: S2..S4). Same split as TrackTrace::hasCentralSensor.
  static uint8_t middleMask(uint8_t n) {
    uint8_t m = 0;
    for (uint8_t i = n / 3; i <= n - 1 - n / 3; ++i) m |= bit(i);
    return m;
  }

  // ---------------- Follow ----------------
  void tickFollow(const SensorFrame& f, uint32_t now, uint32_t dtMs) {
    TrackEvent ev = track_.update(f, now);
    if (settling_) {
      const uint32_t since = now - phaseStart_;
      if ((since >= p_.ignoreNodesAfterTurnMinMs && track_.isStraightSegment()) ||
          since >= p_.ignoreNodesAfterTurnMaxMs) {
        settling_ = false;
      } else if (ev == TrackEvent::NodeDetected) {
        ev = TrackEvent::None;
      }
    }

    if (ev == TrackEvent::NodeDetected) {
      logf("[%6lu] node detected  mask=0x%02X\n", ms(now), f.mask);
      enter(Phase::Advance, now);
      motors_.setSpeeds(p_.advanceSpeed, p_.advanceSpeed);
      return;
    }
    if (ev == TrackEvent::LineEnd) {
      logf("[%6lu] line end\n", ms(now));
      motors_.setSpeeds(0, 0);
      // Don't trust classify() here: TrackTrace's observedMask_ can still hold an outer-sensor
      // bit from a short wobble (shorter than debounce), which shows up as a fake L/R exit.
      // The line is gone for gapTimeout ms -> it is a dead end.
      track_.classify(f);  // only to clear TrackTrace's per-node memory
      handleNode(Exits{false, false, false, false, NodeType::DeadEnd}, now);
      return;
    }

    track_.observeApproach(f);
    motors_.setCommand(follower_.compute(f, dtMs / 1000.0f));
  }

  // ---------------- Advance ----------------
  void tickAdvance(const SensorFrame& f, uint32_t now) {
    track_.update(f, now);  // keeps accumulating the outer sensors while crossing
    motors_.setSpeeds(p_.advanceSpeed, p_.advanceSpeed);
    if (now - phaseStart_ >= p_.advanceMs) {
      motors_.setSpeeds(0, 0);
      handleNode(track_.classify(f), now);
    }
  }

  // ---------------- Decision ----------------
  void handleNode(const Exits& ex, uint32_t now) {
    logf("[%6lu] %-11s L=%d S=%d R=%d F=%d", ms(now), nodeName(ex.type), ex.left, ex.straight, ex.right,
           ex.finish);

    // Only "straight" was seen: a wobble touched an outer sensor, not a real node.
    if (!ex.finish && !ex.left && !ex.right && ex.straight) {
      logf("  -> false node, keep going\n");
      resumeFollow(now);
      return;
    }

    const Turn t = explorer_.decide(ex);
    if (explorer_.isFinished()) {
      logf("  -> FINISH\n");
      motors_.stop();
      enter(Phase::Done, now);
      logf("[%6lu] DONE in %lu ms\n", ms(now), ms(now - startMs_));
      printSummary();
      logf("%s", route_.save() ? "route saved to NVS\n" : "route NOT saved\n");
      return;
    }

    if (!route_.record(t)) {
      logf("\n");
      fault(now, "route buffer full");
      return;
    }
    NodeInfo info{ex, t, 1};
    route_.recordNode(info);
    logf("  -> %c\n", static_cast<char>(t));

    if (t == Turn::Straight) {
      resumeFollow(now);
    } else {
      startTurn(t, now);
    }
  }

  // ---------------- Turn ----------------
  void startTurn(Turn t, uint32_t now) {
    turn_ = t;
    turnPhase_ = 0;
    slowed_ = false;
    turnLeft_ = (t == Turn::Left) || (t == Turn::Back && p_.strategy == Strategy::LeftHand);
    motors_.stop();
    enter(Phase::Turn, now);
  }

  void tickTurn(const SensorFrame& f, uint32_t now) {
    const uint32_t elapsed = now - phaseStart_;
    if (elapsed > p_.turnTimeoutMs) {
      fault(now, "turn timeout (new line not found)");
      return;
    }
    const uint8_t n = f.count;
    const uint8_t middle = f.mask & middleMask(n);
    float speed = p_.turnSpeed;

    if (turnPhase_ == 0) {
      // 0: wait until the old line has left the middle sensors
      const uint32_t minMs = (turn_ == Turn::Back) ? p_.backLeaveMinMs : p_.turnLeaveMinMs;
      if (middle == 0 && elapsed >= minMs) turnPhase_ = 1;
    } else {
      // 1: the new line enters from the side we turn to -> slow down, stop on the centre sensor
      const uint8_t lead = turnLeft_ ? bit(0) : bit(n - 1);
      if (f.mask & lead) slowed_ = true;
      if (slowed_) speed = p_.turnSlowSpeed;
      if (f.mask & bit(n / 2)) {
        logf("[%6lu] turn %c done in %lu ms\n", ms(now), static_cast<char>(turn_), ms(elapsed));
        resumeFollow(now);
        return;
      }
    }
    if (turnLeft_) {
      motors_.pivotLeft(speed);
    } else {
      motors_.pivotRight(speed);
    }
  }

  // ---------------- helpers ----------------
  void resumeFollow(uint32_t now) {
    follower_.reset();
    track_.reset(now);
    settling_ = true;
    enter(Phase::Follow, now);
  }

  void enter(Phase next, uint32_t now) {
    phase_ = next;
    phaseStart_ = now;
  }

  void fault(uint32_t now, const char* why) {
    motors_.stop();
    phase_ = Phase::Fault;
    logf("[%6lu] FAULT: %s\n", ms(now), why);
    printSummary();
  }

  ISensorSystem& sensors_;
  IMotorController& motors_;
  ILineFollower& follower_;
  TrackTrace& track_;
  MazeExplorer& explorer_;
  IRouteManager& route_;
  MazeParams p_;

  Phase phase_ = Phase::Idle;
  Turn turn_ = Turn::Straight;
  uint8_t turnPhase_ = 0;
  bool slowed_ = false;
  bool turnLeft_ = true;
  bool settling_ = false;   // just after a turn / node: wait until the robot is aligned
  uint32_t startMs_ = 0, lastTick_ = 0, phaseStart_ = 0;
};

}  // namespace lf

// ===================================================================================
// ESP32 entry point (the class above has no FreeRTOS code, so it also runs in the PC sim)
// ===================================================================================
#ifndef HOST_SIM

#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "hal/Esp32Hal.h"

static_assert(CONFIG_FREERTOS_HZ >= 1000, "Set CONFIG_FREERTOS_HZ=1000 (sdkconfig.defaults), delete sdkconfig.* and rebuild");

using namespace lf;

constexpr float kMaxSpeed = 60.0f;
constexpr uint8_t kMinPwm = 70;   // same as in the wheel test
constexpr float kRamp = 400.0f;
constexpr uint32_t kTickMs = 5;

static Esp32Hal hal;
static SensorSystem sensors(hal);
static MotorController motors(hal);
static LineFollower follower;
static TrackTrace track;          // debounce 3 frames, lockout 150 ms, gap 250 ms
static MazeExplorer explorer;
static RouteManager route(hal);
static MazeRunner runner(sensors, motors, follower, track, explorer, route);

static void delayMs(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

static bool pressedStable() {
  if (!hal.getButton()) return false;
  delayMs(30);
  return hal.getButton();
}

static void waitRelease() {
  while (hal.getButton()) delayMs(10);
  delayMs(50);
}

static void printSensors(bool force) {
  static uint8_t lastMask = 0xFF;
  static uint32_t lastPrint = 0;
  sensors.update();
  const SensorFrame& f = sensors.getFrame();
  const uint32_t now = hal.getMillis();
  if (!force && f.mask == lastMask && now - lastPrint < 1000) return;
  lastMask = f.mask;
  lastPrint = now;
  char row[2 * kMaxSensors + 1];
  for (uint8_t i = 0; i < f.count; ++i) {
    row[2 * i] = ((f.mask >> i) & 1) ? '#' : '.';
    row[2 * i + 1] = ' ';
  }
  row[2 * f.count] = '\0';
  printf("S1..S%d: %s| pos=%+5d lost=%d\n", static_cast<int>(f.count), row, static_cast<int>(f.position),
         f.lineLost ? 1 : 0);
}

static void waitForStart() {
  printf("\n== MAZE TEST == put the robot on the start line, press BOOT\n");
  printSensors(true);
  bool led = false;
  uint32_t ledAt = 0;
  while (true) {
    printSensors(false);
    if (pressedStable()) break;
    const uint32_t now = hal.getMillis();
    if (now - ledAt >= 500) {
      ledAt = now;
      led = !led;
      hal.setLed(led);
    }
    delayMs(20);
  }
  waitRelease();
}

static bool countdown() {
  printf("start in 3 s... (BOOT = cancel)\n");
  for (int i = 0; i < 15; ++i) {
    hal.setLed(i % 2 == 0);
    delayMs(200);
    if (hal.getButton()) {
      printf("cancelled\n");
      waitRelease();
      return false;
    }
  }
  hal.setLed(true);
  return true;
}

// LED while driving (robot is not connected to the laptop, so the LED is the live feedback):
//   ON          = following the line
//   OFF         = Advance/Turn: the robot thinks it is at a node
// After the run, until BOOT is pressed:
//   slow blink 1 s  = DONE (finish reached)
//   fast blink 0.1 s = FAULT / emergency stop
static void showResult(bool ok) {
  const uint32_t half = ok ? 500 : 50;
  bool led = false;
  uint32_t at = 0;
  while (!pressedStable()) {
    const uint32_t now = hal.getMillis();
    if (now - at >= half) {
      at = now;
      led = !led;
      hal.setLed(led);
    }
    delayMs(10);
  }
  hal.setLed(false);
  waitRelease();
}

static constexpr const char* kLogKey = "runlog";

static void saveRunLog() {
  const bool ok = hal.setBlob(kLogKey, reinterpret_cast<const uint8_t*>(g_runLog), g_runLogLen + 1);
  printf(ok ? "run log saved (%u bytes)\n" : "run log NOT saved (%u bytes)\n", static_cast<unsigned>(g_runLogLen));
}

static void printLastRunLog() {
  const size_t n = hal.getBlob(kLogKey, reinterpret_cast<uint8_t*>(g_runLog), kRunLogSize);
  if (n == 0) {
    printf("(no saved run log yet)\n");
    return;
  }
  g_runLog[n < kRunLogSize ? n : kRunLogSize - 1] = '\0';
  printf("\n========== LAST RUN LOG ==========\n%s==================================\n", g_runLog);
}

static void runMaze() {
  runner.start(hal.getMillis());
  uint8_t held = 0;
  while (runner.running()) {
    runner.tick(hal.getMillis());
    hal.setLed(runner.phase() == MazeRunner::Phase::Follow);
    held = hal.getButton() ? static_cast<uint8_t>(held + 1) : 0;
    if (held >= 3) runner.abort(hal.getMillis(), "EMERGENCY STOP (BOOT)");
    delayMs(kTickMs);
  }
  motors.stop();
  saveRunLog();
  waitRelease();
  showResult(runner.phase() == MazeRunner::Phase::Done);
}

extern "C" void app_main(void) {
  hal.begin();
  motors.setMaxSpeed(kMaxSpeed);
  motors.setMinPwm(kMinPwm);
  motors.setRampRate(kRamp);
  motors.stop();

  printf("\nLine follower MAZE test\n");
  printLastRunLog();   // connect the laptop, press EN -> you see the previous run
  while (true) {
    waitForStart();
    if (countdown()) runMaze();
  }
}

#endif  // HOST_SIM
