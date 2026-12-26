#include "fleet_core/checker.hpp"

#include <algorithm>
#include <set>
#include <utility>

namespace fleet_core {

CheckReport checkPlan(const Instance& instance, const Plan& plan) {
  CheckReport report;
  const std::size_t n = instance.agents.size();
  if (plan.size() != n) {
    report.errors.push_back("plan has " + std::to_string(plan.size()) + " paths for " +
                            std::to_string(n) + " agents");
    return report;
  }
  // Rebuild legal moves from the raw edge list instead of the planner adjacency.
  std::set<std::pair<VertexId, VertexId>> moves;
  for (const Edge& e : instance.graph.edges()) {
    moves.insert({e.from, e.to});
    if (e.bidirectional) moves.insert({e.to, e.from});
  }
  std::size_t longest = 0;
  for (std::size_t i = 0; i < n; ++i) {
    const std::string& who = instance.agents[i].name;
    const Path& path = plan[i];
    if (path.empty()) {
      report.errors.push_back(who + ": empty path");
      continue;
    }
    if (path.front() != instance.agents[i].start) report.errors.push_back(who + ": wrong start");
    if (path.back() != instance.agents[i].goal) report.errors.push_back(who + ": wrong goal");
    for (std::size_t t = 0; t < path.size(); ++t) {
      if (path[t] < 0 || path[t] >= instance.graph.size()) {
        report.errors.push_back(who + ": vertex out of range");
        return report;
      }
      if (t > 0 && path[t] != path[t - 1] && !moves.count({path[t - 1], path[t]}))
        report.errors.push_back(who + ": illegal move at tick " + std::to_string(t));
    }
    std::size_t arrival = path.size() - 1;
    while (arrival > 0 && path[arrival - 1] == path.back()) --arrival;
    report.sum_of_costs += static_cast<std::int64_t>(arrival);
    report.makespan = std::max(report.makespan, static_cast<std::int64_t>(arrival));
    longest = std::max(longest, path.size());
  }
  if (!report.errors.empty()) return report;

  auto at = [&](std::size_t agent, std::size_t t) {
    return plan[agent][std::min(t, plan[agent].size() - 1)];
  };
  for (std::size_t t = 0; t < longest; ++t) {
    for (std::size_t a = 0; a < n; ++a) {
      for (std::size_t b = a + 1; b < n; ++b) {
        Conflict c;
        c.tick = static_cast<int>(t);
        c.agent_a = static_cast<int>(a);
        c.agent_b = static_cast<int>(b);
        c.vertex_a = at(a, t);
        c.vertex_b = at(b, t);
        if (c.vertex_a == c.vertex_b) {
          c.kind = Conflict::Kind::kVertex;
          report.conflicts.push_back(c);
        } else if (t > 0 && at(a, t - 1) == c.vertex_b && at(b, t - 1) == c.vertex_a) {
          c.kind = Conflict::Kind::kSwap;
          report.conflicts.push_back(c);
        }
      }
    }
  }
  report.valid = report.conflicts.empty();
  return report;
}

}  // namespace fleet_core
