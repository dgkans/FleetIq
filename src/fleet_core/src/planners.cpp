#include <algorithm>
#include <memory>
#include <numeric>
#include <queue>
#include <set>

#include "fleet_core/mapf.hpp"
#include "space_time_astar.hpp"

namespace fleet_core {
namespace {

using internal::Clock;
using internal::LowLevel;
using internal::Reservations;

double elapsedMs(Clock::time_point since) {
  return std::chrono::duration<double, std::milli>(Clock::now() - since).count();
}

std::vector<std::vector<std::int64_t>> goalDistances(const Instance& instance) {
  std::vector<std::vector<std::int64_t>> out;
  for (const Agent& a : instance.agents) out.push_back(instance.graph.hopsTo(a.goal));
  return out;
}

/// An agent with no route even on an empty graph proves infeasibility.
int firstDisconnected(const Instance& instance,
                      const std::vector<std::vector<std::int64_t>>& hops) {
  for (std::size_t i = 0; i < instance.agents.size(); ++i)
    if (hops[i][static_cast<std::size_t>(instance.agents[i].start)] == kUnreachable)
      return static_cast<int>(i);
  return -1;
}

Status fromLowLevel(LowLevel outcome) {
  if (outcome == LowLevel::kHorizon) return Status::kHorizonExhausted;
  if (outcome == LowLevel::kTimeout) return Status::kTimedOut;
  return Status::kInfeasible;
}

}  // namespace

const char* toString(Status status) {
  switch (status) {
    case Status::kSolved: return "solved";
    case Status::kInfeasible: return "infeasible";
    case Status::kPriorityStuck: return "priority_stuck";
    case Status::kHorizonExhausted: return "horizon_exhausted";
    case Status::kTimedOut: return "timed_out";
    case Status::kNodeLimit: return "node_limit";
  }
  return "unknown";
}

std::int64_t sumOfCosts(const Plan& plan) {
  std::int64_t total = 0;
  for (const Path& p : plan) total += static_cast<std::int64_t>(p.size()) - 1;
  return total;
}

std::int64_t makespan(const Plan& plan) {
  std::int64_t longest = 0;
  for (const Path& p : plan) longest = std::max(longest, static_cast<std::int64_t>(p.size()) - 1);
  return longest;
}

Result solveIndependent(const Instance& instance, const Limits& limits) {
  validateForMapf(instance);
  const auto begin = Clock::now();
  Result result;
  const auto hops = goalDistances(instance);
  result.status = Status::kSolved;
  for (std::size_t i = 0; i < instance.agents.size(); ++i) {
    const Agent& a = instance.agents[i];
    auto low = internal::spaceTimeAStar(instance.graph, a.start, a.goal, hops[i], Reservations{},
                                        limits.horizon, begin + limits.wall,
                                        result.stats.low_level_expanded);
    if (low.outcome != LowLevel::kFound) {
      result.status = fromLowLevel(low.outcome);
      result.detail = a.name + " has no route";
      result.plan.clear();
      break;
    }
    result.plan.push_back(std::move(low.path));
  }
  result.stats.runtime_ms = elapsedMs(begin);
  return result;
}

Result solvePrioritized(const Instance& instance, const Limits& limits, std::vector<int> order) {
  validateForMapf(instance);
  const auto begin = Clock::now();
  const std::size_t n = instance.agents.size();
  if (order.empty()) {
    order.resize(n);
    std::iota(order.begin(), order.end(), 0);
  }
  std::vector<int> sorted = order;
  std::sort(sorted.begin(), sorted.end());
  for (std::size_t i = 0; i < sorted.size(); ++i)
    if (sorted.size() != n || sorted[i] != static_cast<int>(i))
      throw InvalidInput("priority order must be a permutation of the agents");

  Result result;
  const auto hops = goalDistances(instance);
  const int cut_off = firstDisconnected(instance, hops);
  if (cut_off >= 0) {
    result.status = Status::kInfeasible;
    result.detail = instance.agents[static_cast<std::size_t>(cut_off)].name + " is disconnected";
    result.stats.runtime_ms = elapsedMs(begin);
    return result;
  }
  Plan plan(n);
  Reservations reservations;
  result.status = Status::kSolved;
  for (int agent : order) {
    const Agent& a = instance.agents[static_cast<std::size_t>(agent)];
    auto low = internal::spaceTimeAStar(instance.graph, a.start, a.goal,
                                        hops[static_cast<std::size_t>(agent)], reservations,
                                        limits.horizon, begin + limits.wall,
                                        result.stats.low_level_expanded);
    if (low.outcome != LowLevel::kFound) {
      result.status = low.outcome == LowLevel::kImpossible ? Status::kPriorityStuck
                                                           : fromLowLevel(low.outcome);
      result.detail = "no path for " + a.name + " under this priority order";
      break;
    }
    const Path& path = low.path;
    for (std::size_t t = 0; t + 1 < path.size(); ++t) {
      reservations.blockVertex(path[t], static_cast<int>(t));
      if (path[t] != path[t + 1])
        reservations.blockEdge(path[t + 1], path[t], static_cast<int>(t) + 1);
    }
    reservations.blockVertexFrom(path.back(), static_cast<int>(path.size()) - 1);
    plan[static_cast<std::size_t>(agent)] = path;
  }
  if (result.status == Status::kSolved) result.plan = std::move(plan);
  result.stats.runtime_ms = elapsedMs(begin);
  return result;
}

namespace {

struct Constraint {
  int agent;
  VertexId from;  ///< -1 for a vertex constraint
  VertexId to;
  int tick;
  bool operator<(const Constraint& o) const {
    return std::tie(agent, tick, to, from) < std::tie(o.agent, o.tick, o.to, o.from);
  }
};

struct HighLevelNode {
  std::vector<std::shared_ptr<const Path>> paths;
  std::vector<Constraint> constraints;  ///< sorted
  std::int64_t cost = 0;
  std::int64_t id = 0;
};

struct Collision {
  bool found = false;
  Constraint first{};
  Constraint second{};
};

Collision earliestCollision(const std::vector<std::shared_ptr<const Path>>& paths) {
  std::size_t longest = 0;
  for (const auto& p : paths) longest = std::max(longest, p->size());
  auto at = [&](std::size_t i, std::size_t t) { return (*paths[i])[std::min(t, paths[i]->size() - 1)]; };
  for (std::size_t t = 1; t < longest; ++t) {
    for (std::size_t i = 0; i < paths.size(); ++i) {
      for (std::size_t j = i + 1; j < paths.size(); ++j) {
        const VertexId a = at(i, t), b = at(j, t);
        const VertexId pa = at(i, t - 1), pb = at(j, t - 1);
        const int tick = static_cast<int>(t), ai = static_cast<int>(i), aj = static_cast<int>(j);
        if (a == b) return {true, {ai, -1, a, tick}, {aj, -1, b, tick}};
        if (a == pb && b == pa) return {true, {ai, pa, a, tick}, {aj, pb, b, tick}};
      }
    }
  }
  return {};
}

std::int64_t nodeBytes(const HighLevelNode& node, std::size_t new_path_length) {
  return static_cast<std::int64_t>(sizeof(HighLevelNode) +
                                   node.paths.size() * sizeof(node.paths[0]) +
                                   2 * node.constraints.size() * sizeof(Constraint) +
                                   new_path_length * sizeof(VertexId));
}

}  // namespace

Result solveCbs(const Instance& instance, const Limits& limits) {
  validateForMapf(instance);
  const auto begin = Clock::now();
  const auto deadline = begin + limits.wall;
  Result result;
  const auto hops = goalDistances(instance);
  auto finish = [&](Status status, std::string detail) {
    result.status = status;
    result.detail = std::move(detail);
    result.stats.runtime_ms = elapsedMs(begin);
    return result;
  };
  const int cut_off = firstDisconnected(instance, hops);
  if (cut_off >= 0)
    return finish(Status::kInfeasible,
                  instance.agents[static_cast<std::size_t>(cut_off)].name + " is disconnected");

  auto replan = [&](int agent, const std::vector<Constraint>& constraints) {
    Reservations own;
    for (const Constraint& c : constraints) {
      if (c.agent != agent) continue;
      if (c.from < 0) own.blockVertex(c.to, c.tick);
      else own.blockEdge(c.from, c.to, c.tick);
    }
    const Agent& a = instance.agents[static_cast<std::size_t>(agent)];
    return internal::spaceTimeAStar(instance.graph, a.start, a.goal,
                                    hops[static_cast<std::size_t>(agent)], own, limits.horizon,
                                    deadline, result.stats.low_level_expanded);
  };

  auto worse = [](const std::shared_ptr<HighLevelNode>& a, const std::shared_ptr<HighLevelNode>& b) {
    return std::tie(a->cost, a->id) > std::tie(b->cost, b->id);
  };
  std::priority_queue<std::shared_ptr<HighLevelNode>, std::vector<std::shared_ptr<HighLevelNode>>,
                      decltype(worse)> open(worse);
  std::set<std::vector<Constraint>> seen;
  bool horizon_pruned = false;
  std::int64_t bytes = 0;

  auto root = std::make_shared<HighLevelNode>();
  for (std::size_t i = 0; i < instance.agents.size(); ++i) {
    auto low = replan(static_cast<int>(i), {});
    if (low.outcome != LowLevel::kFound)
      return finish(fromLowLevel(low.outcome), instance.agents[i].name + " has no route");
    root->cost += static_cast<std::int64_t>(low.path.size()) - 1;
    root->paths.push_back(std::make_shared<const Path>(std::move(low.path)));
  }
  result.stats.high_level_generated = 1;
  open.push(root);

  while (!open.empty()) {
    if (Clock::now() > deadline) return finish(Status::kTimedOut, "wall budget");
    if (result.stats.high_level_expanded >= limits.max_high_level_nodes)
      return finish(Status::kNodeLimit, "high-level node cap");
    const auto node = open.top();
    open.pop();
    ++result.stats.high_level_expanded;
    const Collision collision = earliestCollision(node->paths);
    if (!collision.found) {
      for (const auto& p : node->paths) result.plan.push_back(*p);
      // Any plan reaching past the horizon has one arrival > horizon, hence cost > horizon.
      result.optimal = node->cost <= limits.horizon;
      return finish(Status::kSolved, result.optimal ? "" : "optimal only within the horizon");
    }
    for (const Constraint& c : {collision.first, collision.second}) {
      auto child = std::make_shared<HighLevelNode>();
      child->constraints = node->constraints;
      child->constraints.insert(
          std::upper_bound(child->constraints.begin(), child->constraints.end(), c), c);
      if (!seen.insert(child->constraints).second) {
        ++result.stats.duplicate_nodes;
        continue;
      }
      auto low = replan(c.agent, child->constraints);
      if (low.outcome == LowLevel::kTimeout) return finish(Status::kTimedOut, "wall budget");
      if (low.outcome == LowLevel::kHorizon) horizon_pruned = true;
      if (low.outcome != LowLevel::kFound) continue;
      const auto agent = static_cast<std::size_t>(c.agent);
      child->paths = node->paths;
      child->cost = node->cost - static_cast<std::int64_t>(node->paths[agent]->size()) +
                    static_cast<std::int64_t>(low.path.size());
      bytes += nodeBytes(*child, low.path.size());
      child->paths[agent] = std::make_shared<const Path>(std::move(low.path));
      child->id = result.stats.high_level_generated++;
      open.push(std::move(child));
    }
    // Upper estimate: counts every generated node, including ones already freed.
    result.stats.approx_peak_bytes = bytes;
  }
  return horizon_pruned ? finish(Status::kHorizonExhausted, "no plan within the horizon")
                        : finish(Status::kInfeasible, "constraint tree exhausted");
}

}  // namespace fleet_core
