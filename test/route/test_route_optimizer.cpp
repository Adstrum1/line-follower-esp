#include "hal/HalInterfaces.h"
#include "include/RouteManager.h"
#include "include/RouteOptimizer.hpp"

#include <stdio.h>

using namespace lf;

static int g_failures = 0;

#define CHECK(condition) \
  do { \
    if (!(condition)) { \
      printf("%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #condition); \
      g_failures++; \
    } \
  } while (0)

class FakeStorageHal final : public IStorageHal {
 public:
  bool setBlob(const char*, const uint8_t*, size_t) override { return true; }
  size_t getBlob(const char*, uint8_t*, size_t) override { return 0; }
};

static void recordTurns(RouteManager& route, const Turn* turns, size_t count) {
  route.clear();
  for (size_t i = 0; i < count; i++) {
    CHECK(route.record(turns[i]));
  }
}

static void checkTurns(RouteManager& route, const Turn* expected, size_t count) {
  CHECK(route.size() == count);
  for (size_t i = 0; i < count; i++) {
    CHECK(route.at(i) == expected[i]);
  }
}

static void testAllReductionRules() {
  struct Case {
    Turn input[3];
    Turn expected;
  };

  static const Case cases[] = {
      {{Turn::Left, Turn::Back, Turn::Left}, Turn::Straight},
      {{Turn::Left, Turn::Back, Turn::Right}, Turn::Back},
      {{Turn::Left, Turn::Back, Turn::Straight}, Turn::Right},
      {{Turn::Right, Turn::Back, Turn::Left}, Turn::Back},
      {{Turn::Straight, Turn::Back, Turn::Left}, Turn::Right},
      {{Turn::Straight, Turn::Back, Turn::Straight}, Turn::Back},
  };

  FakeStorageHal storage;
  RouteManager route(storage);
  RouteOptimizer optimizer;

  for (size_t i = 0; i < 6; i++) {
    recordTurns(route, cases[i].input, 3);
    CHECK(optimizer.analyze(route) == 1);
    CHECK(optimizer.optimize(route));
    checkTurns(route, &cases[i].expected, 1);

    Turn replayed = Turn::Straight;
    CHECK(optimizer.prepareForReplay(route));
    CHECK(route.replayRemaining() == 1);
    CHECK(route.nextReplayTurn(replayed));
    CHECK(replayed == cases[i].expected);
    CHECK(!route.nextReplayTurn(replayed));
  }
}

static void testNoChangeAndEmptyRoute() {
  FakeStorageHal storage;
  RouteManager route(storage);
  RouteOptimizer optimizer;

  CHECK(optimizer.analyze(route) == 0);
  CHECK(!optimizer.optimize(route));
  CHECK(!optimizer.prepareForReplay(route));

  static const Turn turns[] = {
      Turn::Left, Turn::Straight, Turn::Right, Turn::Left
  };
  recordTurns(route, turns, 4);
  CHECK(optimizer.analyze(route) == 0);
  CHECK(!optimizer.optimize(route));
  checkTurns(route, turns, 4);
}

static void testMultipleAndRepeatedOptimizations() {
  FakeStorageHal storage;
  RouteManager route(storage);
  RouteOptimizer optimizer;

  static const Turn turns[] = {
      Turn::Left, Turn::Back, Turn::Left,
      Turn::Straight, Turn::Back, Turn::Straight
  };
  static const Turn firstPass[] = {
      Turn::Straight, Turn::Back
  };

  recordTurns(route, turns, 6);
  CHECK(optimizer.analyze(route) == 2);
  CHECK(optimizer.optimize(route));
  checkTurns(route, firstPass, 2);

  recordTurns(route, firstPass, 2);
  CHECK(optimizer.analyze(route) == 0);
  CHECK(!optimizer.optimize(route));
  checkTurns(route, firstPass, 2);
}

static void testReplayReset() {
  FakeStorageHal storage;
  RouteManager route(storage);
  RouteOptimizer optimizer;

  static const Turn turns[] = {
      Turn::Left, Turn::Straight, Turn::Right
  };
  recordTurns(route, turns, 3);

  CHECK(optimizer.prepareForReplay(route));
  CHECK(route.replayRemaining() == 3);

  Turn replayed = Turn::Straight;
  CHECK(route.nextReplayTurn(replayed));
  CHECK(replayed == Turn::Left);
  CHECK(route.replayRemaining() == 2);

  CHECK(optimizer.prepareForReplay(route));
  CHECK(route.replayRemaining() == 3);

  CHECK(route.nextReplayTurn(replayed));
  CHECK(replayed == Turn::Left);
  CHECK(route.nextReplayTurn(replayed));
  CHECK(replayed == Turn::Straight);
  CHECK(route.nextReplayTurn(replayed));
  CHECK(replayed == Turn::Right);
  CHECK(!route.nextReplayTurn(replayed));
  CHECK(route.replayRemaining() == 0);
}

static void testOverflowAndLimit() {
  FakeStorageHal storage;
  RouteManager route(storage);
  RouteOptimizer optimizer;

  route.clear();
  for (size_t i = 0; i < kMaxRouteLength; i++) {
    CHECK(route.record(Turn::Straight));
  }
  CHECK(route.size() == kMaxRouteLength);
  CHECK(!route.isOverflowed());

  CHECK(!route.record(Turn::Left));
  CHECK(route.isOverflowed());
  CHECK(!route.hasRoute());
  CHECK(optimizer.analyze(route) == 0);
  CHECK(!optimizer.optimize(route));
  CHECK(!optimizer.prepareForReplay(route));
}

int main() {
  testAllReductionRules();
  testNoChangeAndEmptyRoute();
  testMultipleAndRepeatedOptimizations();
  testReplayReset();
  testOverflowAndLimit();

  if (g_failures != 0) {
    printf("%d check(s) failed\n", g_failures);
    return 1;
  }

  printf("ALL OK\n");
  return 0;
}
