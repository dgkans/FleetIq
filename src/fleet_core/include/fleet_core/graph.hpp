// Versioned traversal graph shared by every planner. No ROS dependency.
#pragma once
#include <cstdint>
#include <istream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace fleet_core {

using VertexId = int;
constexpr std::int64_t kUnreachable = std::numeric_limits<std::int64_t>::max();

/// Thrown for malformed files and instances that violate the problem definition.
struct InvalidInput : std::runtime_error {
  using std::runtime_error::runtime_error;
};

struct Vertex {
  std::string name;
  double x = 0.0;  ///< metres
  double y = 0.0;  ///< metres
  bool bay = false;  ///< holding bay: a robot may park here while yielding
  int capacity = 1;
};

struct Edge {
  VertexId from = 0;
  VertexId to = 0;
  bool bidirectional = true;
};

class Graph {
 public:
  VertexId addVertex(Vertex vertex);
  void addEdge(const std::string& from, const std::string& to, bool bidirectional = true);
  void addEdge(VertexId from, VertexId to, bool bidirectional = true);

  VertexId find(const std::string& name) const;  ///< throws InvalidInput if absent
  bool contains(const std::string& name) const { return index_.count(name) != 0; }
  const Vertex& vertex(VertexId id) const { return vertices_.at(static_cast<std::size_t>(id)); }
  int size() const { return static_cast<int>(vertices_.size()); }
  const std::vector<Edge>& edges() const { return edges_; }
  /// Sorted successor ids, so every search expands in a reproducible order.
  const std::vector<VertexId>& successors(VertexId id) const {
    return successors_[static_cast<std::size_t>(id)];
  }
  const std::vector<VertexId>& predecessors(VertexId id) const {
    return predecessors_[static_cast<std::size_t>(id)];
  }

  /// Hop counts from `source` (kUnreachable when disconnected).
  std::vector<std::int64_t> hopsFrom(VertexId source) const;
  /// Hop counts from every vertex to `target`, following edge direction.
  std::vector<std::int64_t> hopsTo(VertexId target) const;
  /// Metric shortest path lengths from `source`, in integer millimetres.
  std::vector<std::int64_t> millimetresFrom(VertexId source) const;

 private:
  std::vector<Vertex> vertices_;
  std::vector<Edge> edges_;
  std::vector<std::vector<VertexId>> successors_;
  std::vector<std::vector<VertexId>> predecessors_;
  std::map<std::string, VertexId> index_;
};

struct Agent {
  std::string name;
  VertexId start = 0;
  VertexId goal = 0;
};

struct Robot {
  std::string name;
  VertexId at = 0;
};

struct Job {
  std::string name;
  VertexId pickup = 0;
  VertexId dropoff = 0;
};

/// A fixed batch: MAPF agents and/or an assignment problem on one graph.
struct Instance {
  std::string name;
  Graph graph;
  std::vector<Agent> agents;
  std::vector<Robot> robots;
  std::vector<Job> jobs;
};

/// Parse "fleetiq-graph 1" / "fleetiq-instance 1" text. See docs/formats.md.
Graph parseGraph(std::istream& in);
Instance parseInstance(std::istream& in, const std::string& base_dir = ".");
Instance loadInstance(const std::string& path);

/// Enforce the MAPF assumptions: distinct starts, unique goals, unit capacity.
void validateForMapf(const Instance& instance);

}  // namespace fleet_core
