// Internal: single-agent space-time A* shared by prioritized planning and CBS.
#pragma once
#include <chrono>
#include <cstdint>
#include <map>
#include <set>
#include <tuple>
#include <vector>

#include "fleet_core/mapf.hpp"
#include "fleet_core/wall_clock.hpp"

namespace fleet_core::internal {

using Clock = WallClock;

/// Time-indexed obstacles for one agent.
class Reservations {
 public:
  void blockVertex(VertexId v, int tick);
  /// Forbid the move from->to that arrives at `tick`.
  void blockEdge(VertexId from, VertexId to, int tick);
  /// Forbid `v` at every tick >= `tick` (a parked agent).
  void blockVertexFrom(VertexId v, int tick);

  bool vertexBlocked(VertexId v, int tick) const;
  bool edgeBlocked(VertexId from, VertexId to, int tick) const;
  /// True if an agent parked at `v` from `tick` onwards would be hit later.
  bool blockedAtOrAfter(VertexId v, int tick) const;
  /// After this tick the reservations no longer change.
  int lastChange() const { return last_change_; }

 private:
  std::set<std::pair<VertexId, int>> vertices_;
  std::set<std::tuple<VertexId, VertexId, int>> edges_;
  std::map<VertexId, int> parked_;
  int last_change_ = 0;
};

enum class LowLevel { kFound, kImpossible, kHorizon, kTimeout };

struct LowLevelResult {
  LowLevel outcome = LowLevel::kImpossible;
  Path path;
};

/// Minimum-arrival path. `hops_to_goal` must be the exact static distance to `goal`.
/// Beyond lastChange() the world is static, so later ticks collapse into one layer. That makes
/// the search finite and lets it PROVE impossibility unless the horizon actually pruned it.
LowLevelResult spaceTimeAStar(const Graph& graph, VertexId start, VertexId goal,
                              const std::vector<std::int64_t>& hops_to_goal,
                              const Reservations& reservations, int horizon,
                              Clock::time_point deadline, std::int64_t& expanded);

}  // namespace fleet_core::internal
