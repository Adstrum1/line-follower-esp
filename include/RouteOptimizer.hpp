#pragma once

#include "core/Interfaces.h"

namespace lf {

class RouteOptimizer final : public IRouteOptimizer {
 public:
  size_t analyze(const IRouteManager& route) const override;
  bool optimize(IRouteManager& route) override;
  bool prepareForReplay(IRouteManager& route) override;
};

}  // namespace lf
