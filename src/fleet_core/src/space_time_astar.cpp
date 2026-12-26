#include "space_time_astar.hpp"

#include <algorithm>
#include <queue>

namespace fleet_core::internal {

void Reservations::blockVertex(VertexId v, int tick) {
  vertices_.insert({v, tick});
  last_change_ = std::max(last_change_, tick);
}

void Reservations::blockEdge(VertexId from, VertexId to, int tick) {
  edges_.insert({from, to, tick});
  last_change_ = std::max(last_change_, tick);
}

void Reservations::blockVertexFrom(VertexId v, int tick) {
  const auto [it, inserted] = parked_.insert({v, tick});
  if (!inserted) it->second = std::min(it->second, tick);
  last_change_ = std::max(last_change_, tick);
}

bool Reservations::vertexBlocked(VertexId v, int tick) const {
  const auto parked = parked_.find(v);
  if (parked != parked_.end() && tick >= parked->second) return true;
  return vertices_.count({v, tick}) != 0;
}

bool Reservations::edgeBlocked(VertexId from, VertexId to, int tick) const {
  return edges_.count({from, to, tick}) != 0;
}

bool Reservations::blockedAtOrAfter(VertexId v, int tick) const {
  if (parked_.count(v)) return true;
  const auto it = vertices_.lower_bound({v, tick});
  return it != vertices_.end() && it->first == v;
}

LowLevelResult spaceTimeAStar(const Graph& graph, VertexId start, VertexId goal,
                              const std::vector<std::int64_t>& hops_to_goal,
                              const Reservations& reservations, int horizon,
                              Clock::time_point deadline, std::int64_t& expanded) {
  struct Node {
    VertexId vertex;
    int tick;
    int parent;
  };
  struct Entry {
    std::int64_t f;
    int tick;
    VertexId vertex;
    int node;
    bool operator>(const Entry& o) const {
      if (f != o.f) return f > o.f;
      if (tick != o.tick) return tick < o.tick;  // deeper first
      if (vertex != o.vertex) return vertex > o.vertex;
      return node > o.node;
    }
  };
  LowLevelResult result;
  if (hops_to_goal[static_cast<std::size_t>(start)] == kUnreachable ||
      reservations.vertexBlocked(start, 0))
    return result;

  const int static_layer = reservations.lastChange() + 1;
  const std::size_t layers = static_cast<std::size_t>(static_layer) + 1;
  std::vector<char> seen(static_cast<std::size_t>(graph.size()) * layers, 0);
  std::vector<Node> nodes;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open;
  bool pruned = false;

  auto push = [&](VertexId v, int tick, int parent) {
    const std::int64_t h = hops_to_goal[static_cast<std::size_t>(v)];
    if (h == kUnreachable) return;
    // Unit costs: the first visit to (vertex, layer) is reached in tick order for time-varying
    // layers. The static layer is marked on expansion instead, where A* order guarantees it.
    const std::size_t key = static_cast<std::size_t>(v) * layers +
                            static_cast<std::size_t>(std::min(tick, static_layer));
    if (seen[key]) return;
    if (tick + h > horizon) {
      pruned = true;
      return;
    }
    if (tick < static_layer) seen[key] = 1;
    nodes.push_back({v, tick, parent});
    open.push({tick + h, tick, v, static_cast<int>(nodes.size()) - 1});
  };

  push(start, 0, -1);
  std::int64_t local = 0;
  while (!open.empty()) {
    const Entry top = open.top();
    open.pop();
    if (top.tick >= static_layer) {
      const std::size_t key = static_cast<std::size_t>(top.vertex) * layers +
                              static_cast<std::size_t>(static_layer);
      if (seen[key]) continue;
      seen[key] = 1;
    }
    ++expanded;
    if ((++local & 1023) == 0 && Clock::now() > deadline) {
      result.outcome = LowLevel::kTimeout;
      return result;
    }
    if (top.vertex == goal && !reservations.blockedAtOrAfter(goal, top.tick)) {
      for (int i = top.node; i >= 0; i = nodes[static_cast<std::size_t>(i)].parent)
        result.path.push_back(nodes[static_cast<std::size_t>(i)].vertex);
      std::reverse(result.path.begin(), result.path.end());
      result.outcome = LowLevel::kFound;
      return result;
    }
    const int next = top.tick + 1;
    if (!reservations.vertexBlocked(top.vertex, next)) push(top.vertex, next, top.node);
    for (VertexId w : graph.successors(top.vertex))
      if (!reservations.vertexBlocked(w, next) && !reservations.edgeBlocked(top.vertex, w, next))
        push(w, next, top.node);
  }
  result.outcome = pruned ? LowLevel::kHorizon : LowLevel::kImpossible;
  return result;
}

}  // namespace fleet_core::internal
