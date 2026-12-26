// One-to-one assignment of idle robots to released jobs. This does not route anything.
#pragma once
#include <cstdint>
#include <vector>

#include "fleet_core/graph.hpp"

namespace fleet_core {

/// cost[robot][job]; kUnreachable marks a pair that must never be matched.
using CostMatrix = std::vector<std::vector<std::int64_t>>;

struct Assignment {
  std::vector<int> job_of_robot;  ///< -1 = unassigned
  int matched = 0;
  std::int64_t cost = 0;
};

enum class CostUnit { kHops, kMillimetres };

/// Shortest path robot->pickup plus pickup->dropoff on the traversal graph.
CostMatrix buildCostMatrix(const Graph& graph, const std::vector<Robot>& robots,
                           const std::vector<Job>& jobs, CostUnit unit = CostUnit::kHops);

/// Robots choose in index order; each takes its cheapest remaining job (ties: lowest job index).
Assignment assignGreedy(const CostMatrix& cost);

/// Hungarian algorithm (O(n^3), potentials). Maximises the number of matched pairs first, then
/// minimises total cost. Rectangular input is padded with dummy rows/columns.
Assignment assignHungarian(const CostMatrix& cost);

/// Exhaustive reference with the same lexicographic objective. For tests on small matrices.
Assignment assignBruteForce(const CostMatrix& cost);

}  // namespace fleet_core
