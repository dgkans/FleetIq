#include "fleet_core/dispatch_sim.hpp"

#include <algorithm>

namespace fleet_core {

DispatchResult simulateDispatch(const Graph& graph, std::vector<Robot> robots,
                                const std::vector<Job>& jobs, const std::vector<double>& releases,
                                double speed, double horizon,
                                const std::function<Assignment(const CostMatrix&)>& assign) {
  if (releases.size() != jobs.size() || !(speed > 0)) throw InvalidInput("bad dispatch input");
  DispatchResult out;
  out.completed_at.assign(jobs.size(), -1.0);
  std::vector<double> free_at(robots.size(), 0.0);
  std::vector<bool> taken(jobs.size(), false);
  double now = 0.0;
  while (now <= horizon) {
    std::vector<Robot> idle;
    std::vector<Job> open;
    std::vector<std::size_t> robot_of, job_of;
    for (std::size_t r = 0; r < robots.size(); ++r)
      if (free_at[r] <= now) { idle.push_back(robots[r]); robot_of.push_back(r); }
    for (std::size_t j = 0; j < jobs.size(); ++j)
      if (!taken[j] && releases[j] <= now) { open.push_back(jobs[j]); job_of.push_back(j); }
    if (!idle.empty() && !open.empty()) {
      const CostMatrix cost = buildCostMatrix(graph, idle, open, CostUnit::kMillimetres);
      const Assignment plan = assign(cost);
      for (std::size_t i = 0; i < idle.size(); ++i) {
        if (plan.job_of_robot[i] < 0) continue;
        const auto k = static_cast<std::size_t>(plan.job_of_robot[i]);
        const std::size_t r = robot_of[i], j = job_of[k];
        const double total = static_cast<double>(cost[i][k]);
        const double loaded = static_cast<double>(
            graph.millimetresFrom(open[k].pickup)[static_cast<std::size_t>(open[k].dropoff)]);
        taken[j] = true;
        robots[r].at = open[k].dropoff;
        free_at[r] = now + total / speed;
        if (free_at[r] <= horizon) out.completed_at[j] = free_at[r];
        // Count only the distance that is really driven before the horizon.
        const double driven = std::min(total, (horizon - now) * speed);
        out.driven_mm += driven;
        out.empty_mm += std::min(driven, total - loaded);
      }
    }
    double next = horizon + 1.0;
    for (std::size_t j = 0; j < jobs.size(); ++j)
      if (!taken[j] && releases[j] > now) next = std::min(next, releases[j]);
    for (double t : free_at)
      if (t > now) next = std::min(next, t);
    now = next;
  }
  return out;
}

}  // namespace fleet_core
