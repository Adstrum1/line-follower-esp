#include "include/RouteOptimizer.hpp"
#include "include/RouteManager.h"

namespace lf {
namespace {

bool reduceTurn(Turn first, Turn second, Turn third, Turn& result) {
  if (second != Turn::Back) {
    return false;
  }

  if (first == Turn::Left && third == Turn::Left) {
    result = Turn::Straight;
    return true;
  }
  if (first == Turn::Left && third == Turn::Right) {
    result = Turn::Back;
    return true;
  }
  if (first == Turn::Left && third == Turn::Straight) {
    result = Turn::Right;
    return true;
  }
  if (first == Turn::Right && third == Turn::Left) {
    result = Turn::Back;
    return true;
  }
  if (first == Turn::Straight && third == Turn::Left) {
    result = Turn::Right;
    return true;
  }
  if (first == Turn::Straight && third == Turn::Straight) {
    result = Turn::Back;
    return true;
  }

  return false;
}

}  // namespace

size_t RouteOptimizer::analyze(const IRouteManager& route) const {
  if (!route.hasRoute() || route.size() > kMaxRouteLength) {
    return 0;
  }

  size_t removableCount = 0;
  size_t currentSize = route.size();
  Turn turns[kMaxRouteLength]{};
  Turn optimized[kMaxRouteLength]{};

  for (size_t i = 0; i < currentSize; i++) {
    turns[i] = route.at(i);
  }

  while (true) {
    size_t optimizedSize = 0;
    size_t i = 0;
    size_t passCount = 0;

    while (i < currentSize) {
      if (i + 2 < currentSize) {
        Turn replacement = Turn::Back;
        if (reduceTurn(turns[i], turns[i + 1], turns[i + 2],
                       replacement)) {
          optimized[optimizedSize++] = replacement;
          passCount++;
          i += 3;
          continue;
        }
      }

      optimized[optimizedSize++] = turns[i];
      i++;
    }

    removableCount += passCount;
    if (optimizedSize >= currentSize) {
      break;
    }

    currentSize = optimizedSize;
    for (size_t j = 0; j < currentSize; j++) {
      turns[j] = optimized[j];
    }
  }

  return removableCount;
}

bool RouteOptimizer::optimize(IRouteManager& route) {
  if (!route.hasRoute() || route.size() > kMaxRouteLength) {
    return false;
  }

  const size_t originalSize = route.size();
  Turn original[kMaxRouteLength]{};
  Turn turns[kMaxRouteLength]{};
  Turn optimized[kMaxRouteLength]{};
  bool changed = false;
  size_t currentSize = originalSize;

  for (size_t i = 0; i < originalSize; i++) {
    original[i] = route.at(i);
    turns[i] = original[i];
  }

  while (true) {
    size_t optimizedSize = 0;
    size_t i = 0;

    while (i < currentSize) {
      if (i + 2 < currentSize) {
        Turn replacement = Turn::Back;
        if (reduceTurn(turns[i], turns[i + 1], turns[i + 2],
                       replacement)) {
          optimized[optimizedSize++] = replacement;
          i += 3;
          continue;
        }
      }

      optimized[optimizedSize++] = turns[i];
      i++;
    }

    if (optimizedSize >= currentSize) {
      break;
    }

    changed = true;
    currentSize = optimizedSize;
    for (size_t j = 0; j < currentSize; j++) {
      turns[j] = optimized[j];
    }
  }

  if (!changed) {
    return false;
  }

  route.clear();
  for (size_t i = 0; i < currentSize; i++) {
    if (!route.record(turns[i])) {
      route.clear();
      for (size_t i = 0; i < originalSize; i++) {
        if (!route.record(original[i])) {
          break;
        }
      }
      return false;
    }
  }

  return true;
}

bool RouteOptimizer::prepareForReplay(IRouteManager& route) {
  if (!route.hasRoute() || route.isOverflowed()) {
    return false;
  }

  route.beginReplay();
  return route.replayRemaining() > 0;
}

}  // namespace lf
