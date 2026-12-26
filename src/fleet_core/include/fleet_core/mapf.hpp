// Multi-agent path finding on a unit-time graph.
//
// Shared conventions (identical for every solver):
//  * one tick per move or wait; at most one agent per vertex per tick;
//  * two agents may not traverse the same edge in opposite directions in one tick;
//  * an agent finishes at its LAST arrival at the goal and occupies it forever after;
//  * cost of an agent = that arrival tick; objective = sum of arrival ticks.
#pragma once
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "fleet_core/graph.hpp"

namespace fleet_core {

/// path[t] is the vertex at tick t; the last entry is the first tick of the goal hold.
using Path = std::vector<VertexId>;
using Plan = std::vector<Path>;

enum class Status {
  kSolved,
  kInfeasible,        ///< proven: no plan exists at any horizon
  kPriorityStuck,     ///< this fixed priority order has no plan; the instance may
  kHorizonExhausted,  ///< nothing within the horizon; says nothing beyond it
  kTimedOut,          ///< wall budget hit; NOT evidence of infeasibility
  kNodeLimit,         ///< expansion or memory cap hit; NOT evidence of infeasibility
};
const char* toString(Status status);

struct Limits {
  int horizon = 256;                         ///< latest permitted arrival tick
  std::chrono::milliseconds wall{5000};
  std::int64_t max_high_level_nodes = 200000;
  std::int64_t max_oracle_states = 5000000;
};

struct SearchStats {
  std::int64_t high_level_expanded = 0;
  std::int64_t high_level_generated = 0;
  std::int64_t low_level_expanded = 0;
  std::int64_t duplicate_nodes = 0;    ///< CBS children whose constraint set was seen before
  std::int64_t approx_peak_bytes = 0;  ///< CBS tree estimate, not process RSS
  double runtime_ms = 0.0;
};

struct Result {
  Status status = Status::kNodeLimit;
  Plan plan;
  SearchStats stats;
  std::string detail;
  /// CBS/oracle only. True when no plan of ANY length can be cheaper.
  bool optimal = false;
};

std::int64_t sumOfCosts(const Plan& plan);
std::int64_t makespan(const Plan& plan);

/// Shortest paths that ignore other agents. Diagnostic: the plan may conflict.
Result solveIndependent(const Instance& instance, const Limits& limits);

/// Space-time A* against reservations, in `order` (indices into agents; empty = file order).
Result solvePrioritized(const Instance& instance, const Limits& limits,
                        std::vector<int> order = {});

/// Conflict-Based Search (Sharon et al. 2015), sum-of-costs objective.
Result solveCbs(const Instance& instance, const Limits& limits);

/// Joint-state uniform-cost search. Shares no search code with the planners; tiny cases only.
Result solveOracle(const Instance& instance, const Limits& limits);

}  // namespace fleet_core
