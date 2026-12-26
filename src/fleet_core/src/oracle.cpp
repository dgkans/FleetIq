// Joint-state Dijkstra used only as an independent reference on tiny cases.
// State = every position plus a "permanently finished" bit per agent. Each tick costs one per
// unfinished agent. The state space is finite and untimed, so exhaustion proves infeasibility.
#include <algorithm>
#include <map>
#include <queue>

#include "fleet_core/mapf.hpp"
#include "fleet_core/wall_clock.hpp"

namespace fleet_core {

Result solveOracle(const Instance& instance, const Limits& limits) {
  validateForMapf(instance);
  const auto begin = WallClock::now();
  using State = std::vector<int>;  // position * 2 + finished
  const std::size_t n = instance.agents.size();
  Result result;
  std::map<State, std::pair<std::int64_t, State>> best;  // cost, parent
  using Item = std::pair<std::int64_t, State>;
  std::priority_queue<Item, std::vector<Item>, std::greater<>> open;

  auto done = [&](Status status) {
    result.status = status;
    result.stats.runtime_ms = std::chrono::duration<double, std::milli>(
                                  WallClock::now() - begin).count();
    return result;
  };
  // Finishing is free and optional, so enumerate every subset of agents standing on their goal.
  auto relax = [&](const State& positions, std::int64_t cost, const State& parent) {
    std::vector<std::size_t> may_finish;
    for (std::size_t i = 0; i < n; ++i)
      if (positions[i] % 2 == 0 && positions[i] / 2 == instance.agents[i].goal)
        may_finish.push_back(i);
    for (std::size_t mask = 0; mask < (std::size_t{1} << may_finish.size()); ++mask) {
      State s = positions;
      for (std::size_t k = 0; k < may_finish.size(); ++k)
        if (mask >> k & 1) s[may_finish[k]] += 1;
      auto it = best.find(s);
      if (it != best.end() && it->second.first <= cost) continue;
      best[s] = {cost, parent};
      open.push({cost, s});
    }
  };

  State start(n);
  for (std::size_t i = 0; i < n; ++i) start[i] = instance.agents[i].start * 2;
  relax(start, 0, {});
  while (!open.empty()) {
    const auto [cost, state] = open.top();
    open.pop();
    if (best[state].first != cost) continue;
    ++result.stats.high_level_expanded;
    if (result.stats.high_level_expanded > limits.max_oracle_states) return done(Status::kNodeLimit);
    if ((result.stats.high_level_expanded & 255) == 0 &&
        WallClock::now() - begin > limits.wall)
      return done(Status::kTimedOut);
    std::int64_t active = 0;
    for (int s : state) active += (s % 2 == 0);
    if (active == 0) {
      std::vector<State> trace;
      for (State s = state; !s.empty(); s = best[s].second) trace.push_back(s);
      std::reverse(trace.begin(), trace.end());
      result.plan.assign(n, {});
      for (std::size_t i = 0; i < n; ++i)
        for (const State& s : trace) {
          result.plan[i].push_back(s[i] / 2);
          if (s[i] % 2 == 1) break;
        }
      result.optimal = true;
      return done(Status::kSolved);
    }
    State next(n);
    auto expand = [&, cost = cost, state = state](auto&& self, std::size_t i) -> void {
      if (i == n) {
        relax(next, cost + active, state);
        return;
      }
      auto attempt = [&](VertexId to) {
        for (std::size_t j = 0; j < i; ++j) {
          if (next[j] / 2 == to) return;
          if (next[j] / 2 == state[i] / 2 && state[j] / 2 == to) return;
        }
        next[i] = to * 2 + state[i] % 2;
        self(self, i + 1);
      };
      attempt(state[i] / 2);
      if (state[i] % 2 == 0)
        for (VertexId w : instance.graph.successors(state[i] / 2)) attempt(w);
    };
    expand(expand, 0);
  }
  return done(Status::kInfeasible);
}

}  // namespace fleet_core
