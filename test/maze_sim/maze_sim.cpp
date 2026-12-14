// PC simulation of maze_test.cpp: the same MazeRunner + real modules, fake HAL and simple physics.
// Build (from the project root):
//   g++ -std=c++17 -O2 -DHOST_SIM -I. -Iinclude test/maze_sim/maze_sim.cpp 
//       src/SensorSystem.cpp src/MotorController.cpp src/LineFollower.cpp 
//       src/track-trace.cpp src/MazeExplorer.cpp src/RouteManager.cpp -o maze_sim
//   ./maze_sim            (add "right" for the right-hand rule, "trace" to dump the path to trace.csv)
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "../../src/maze_test.cpp"

using namespace lf;

// ---------------- geometry (mm) ----------------
struct Seg { double x1, y1, x2, y2; };
struct Rect { double x1, y1, x2, y2; };

// Test maze on a 250 mm grid. Start at (0,0) heading north (+y).
//
//  (0,1000)xx----(250,1000)----(500,1000)xx      xx = dead end
//                   |                            [F] = finish block
//                (250,1250)----(500,1250)
//                                  |
//                              (500,1500)[F]
//  (-250,500)xx----(0,500)----(250,500)
//                     |          |-> up to (250,1000)
//                   (0,0) start
static const std::vector<Seg> kLines = {
    {0, -100, 0, 500},      // start
    {-250, 500, 250, 500},  // T at (0,500): left dead end, right continues
    {250, 500, 250, 1250},  // corner at (250,500), cross at (250,1000)
    {0, 1000, 500, 1000},   // cross arms (both dead ends)
    {250, 1250, 500, 1250}, // corner right
    {500, 1250, 500, 1500}, // corner left -> finish
};
static const Rect kFinish = {440, 1500, 560, 1600};
constexpr double kLineHalf = 9.0;  // 18 mm tape

static double distToSeg(double px, double py, const Seg& s) {
  const double dx = s.x2 - s.x1, dy = s.y2 - s.y1;
  double t = ((px - s.x1) * dx + (py - s.y1) * dy) / (dx * dx + dy * dy);
  t = t < 0 ? 0 : (t > 1 ? 1 : t);
  const double cx = s.x1 + t * dx - px, cy = s.y1 + t * dy - py;
  return std::sqrt(cx * cx + cy * cy);
}

static bool onBlack(double x, double y) {
  if (x >= kFinish.x1 && x <= kFinish.x2 && y >= kFinish.y1 && y <= kFinish.y2) return true;
  for (const auto& s : kLines)
    if (distToSeg(x, y, s) <= kLineHalf) return true;
  return false;
}

// ---------------- robot ----------------
struct Body {
  double x = 0, y = 0, th = M_PI / 2;  // heading north
  double vl = 0, vr = 0;               // actual wheel speeds, mm/s
  int16_t pwmL = 0, pwmR = 0;
};
constexpr double kWheelBase = 130.0;     // mm
constexpr double kSensorAhead = 70.0;    // mm from axle to sensor bar
constexpr double kSensorPitch = 15.0;    // mm between sensors
constexpr double kVmax = 800.0;          // mm/s at pwm 255
constexpr int kDeadPwm = 60;             // below this the wheel does not move
constexpr double kTau = 0.05;            // s, motor time constant

static double pwmToSpeed(int16_t pwm) {
  const int a = pwm < 0 ? -pwm : pwm;
  if (a <= kDeadPwm) return 0;
  const double v = kVmax * (a - kDeadPwm) / (255.0 - kDeadPwm);
  return pwm < 0 ? -v : v;
}

static Body body;
static uint32_t simMs = 0;

class SimHal : public IMotorHal, public ISensorHal, public ISystemHal, public IStorageHal {
 public:
  void setMotorPwm(Side side, int16_t pwm) override { (side == Side::Left ? body.pwmL : body.pwmR) = pwm; }
  uint8_t getSensorCount() const override { return 5; }
  uint16_t getSensorRaw(uint8_t i) override {
    // i = 0 is the LEFTMOST sensor (left of the heading)
    const double lat = (2.0 - i) * kSensorPitch;  // + = left
    const double fx = std::cos(body.th), fy = std::sin(body.th);
    const double lx = -fy, ly = fx;
    const double sx = body.x + fx * kSensorAhead + lx * lat;
    const double sy = body.y + fy * kSensorAhead + ly * lat;
    return onBlack(sx, sy) ? 4095 : 0;
  }
  uint32_t getMillis() const override { return simMs; }
  bool getButton() override { return false; }
  void setLed(bool) override {}
  void log(const char* m) override { printf("%s\n", m); }
  bool setBlob(const char* k, const uint8_t* d, size_t n) override { store_[k].assign(d, d + n); return true; }
  size_t getBlob(const char* k, uint8_t* b, size_t max) override {
    auto it = store_.find(k);
    if (it == store_.end()) return 0;
    const size_t n = it->second.size() < max ? it->second.size() : max;
    memcpy(b, it->second.data(), n);
    return n;
  }
 private:
  std::map<std::string, std::vector<uint8_t>> store_;
};

static void physicsStep(double dt) {
  body.vl += (pwmToSpeed(body.pwmL) - body.vl) * dt / kTau;
  body.vr += (pwmToSpeed(body.pwmR) - body.vr) * dt / kTau;
  const double v = (body.vl + body.vr) / 2, w = (body.vr - body.vl) / kWheelBase;
  body.x += v * std::cos(body.th) * dt;
  body.y += v * std::sin(body.th) * dt;
  body.th += w * dt;
}

int main(int argc, char** argv) {
  bool right = false, trace = false;
  for (int i = 1; i < argc; ++i) {
    if (!strcmp(argv[i], "right")) right = true;
    if (!strcmp(argv[i], "trace")) trace = true;
  }
  FILE* tf = trace ? fopen("trace.csv", "w") : nullptr;

  SimHal hal;
  SensorSystem sensors(hal);
  MotorController motors(hal);
  LineFollower follower;
  TrackTrace track;
  MazeExplorer explorer;
  RouteManager route(hal);
  motors.setMaxSpeed(60);
  motors.setMinPwm(70);
  motors.setRampRate(400);

  MazeRunner runner(sensors, motors, follower, track, explorer, route);
  MazeParams p;
  p.strategy = right ? Strategy::RightHand : Strategy::LeftHand;
  runner.setParams(p);
  runner.start(simMs);

  double maxOff = 0;
  while (runner.running() && simMs < 200000) {
    if (simMs % 5 == 0) runner.tick(simMs);
    physicsStep(0.001);
    ++simMs;
    if (tf && simMs % 20 == 0) fprintf(tf, "%.1f,%.1f\n", body.x, body.y);
    // distance from the axle to the nearest line (how far the robot strays)
    double d = 1e9;
    for (const auto& s : kLines) d = std::fmin(d, distToSeg(body.x, body.y, s));
    if (d > maxOff) maxOff = d;
  }
  if (tf) fclose(tf);
  printf("\nsim: phase=%s, t=%u ms, axle at (%.0f, %.0f), max axle offset from line %.1f mm\n",
         runner.phase() == MazeRunner::Phase::Done ? "DONE" : "NOT DONE", simMs, body.x, body.y, maxOff);
  return runner.phase() == MazeRunner::Phase::Done ? 0 : 1;
}
