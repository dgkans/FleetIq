// Idealised online dispatch: robots drive shortest paths at constant speed and never meet traffic.
// It isolates the assignment rule. It says nothing about congestion or real robots.
#pragma once
#include <functional>

#include "fleet_core/assignment.hpp"

namespace fleet_core {

struct DispatchResult {
  std::vector<double> completed_at;  ///< per job; negative = not done by the horizon
  double driven_mm = 0.0;            ///< all robots, including the drive to each pickup
  double empty_mm = 0.0;             ///< the part driven without a load
};

/// Whenever a job is released or a robot becomes free, `assign` matches idle robots to open jobs.
DispatchResult simulateDispatch(const Graph& graph, std::vector<Robot> robots,
                                const std::vector<Job>& jobs, const std::vector<double>& releases,
                                double speed_mm_s, double horizon_s,
                                const std::function<Assignment(const CostMatrix&)>& assign);

}  // namespace fleet_core
