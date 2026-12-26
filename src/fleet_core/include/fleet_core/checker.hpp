// Independent plan validation. Deliberately shares no code with the planners.
#pragma once
#include <string>
#include <vector>

#include "fleet_core/graph.hpp"
#include "fleet_core/mapf.hpp"

namespace fleet_core {

struct Conflict {
  enum class Kind { kVertex, kSwap } kind = Kind::kVertex;
  int tick = 0;  ///< vertex: tick of overlap; swap: tick at which the traversal ends
  int agent_a = 0;
  int agent_b = 0;
  VertexId vertex_a = 0;  ///< position of agent_a at `tick`
  VertexId vertex_b = 0;  ///< position of agent_b at `tick`
};

struct CheckReport {
  bool valid = false;                ///< structurally sound and conflict free
  std::vector<std::string> errors;   ///< wrong start/goal, illegal moves, bad shape
  std::vector<Conflict> conflicts;   ///< every pairwise conflict including goal holds
  std::int64_t sum_of_costs = 0;     ///< recomputed from the paths
  std::int64_t makespan = 0;
};

CheckReport checkPlan(const Instance& instance, const Plan& plan);

}  // namespace fleet_core
