#include "fleet_core/graph.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <queue>
#include <set>
#include <sstream>

namespace fleet_core {
namespace {

std::size_t idx(VertexId id) { return static_cast<std::size_t>(id); }

void insertSorted(std::vector<VertexId>& list, VertexId value) {
  auto it = std::lower_bound(list.begin(), list.end(), value);
  if (it == list.end() || *it != value) list.insert(it, value);
}

std::vector<std::int64_t> bfs(int n, VertexId source,
                              const std::function<const std::vector<VertexId>&(VertexId)>& next) {
  std::vector<std::int64_t> dist(idx(n), kUnreachable);
  std::queue<VertexId> open;
  dist[idx(source)] = 0;
  open.push(source);
  while (!open.empty()) {
    const VertexId v = open.front();
    open.pop();
    for (VertexId w : next(v)) {
      if (dist[idx(w)] != kUnreachable) continue;
      dist[idx(w)] = dist[idx(v)] + 1;
      open.push(w);
    }
  }
  return dist;
}

[[noreturn]] void fail(int line, const std::string& message) {
  throw InvalidInput("line " + std::to_string(line) + ": " + message);
}

/// Reads non-empty, comment-stripped lines and remembers the line number.
class LineReader {
 public:
  explicit LineReader(std::istream& in) : in_(in) {}
  bool next(std::istringstream& out) {
    std::string raw;
    while (std::getline(in_, raw)) {
      ++line_;
      if (!raw.empty() && raw.back() == '\r') raw.pop_back();
      // '#' is a blocked cell inside grid rows, so only a leading "//" is a comment.
      if (raw.rfind("//", 0) == 0) continue;
      if (raw.find_first_not_of(" \t") == std::string::npos) continue;
      out.clear();
      out.str(raw);
      return true;
    }
    return false;
  }
  std::string rawRow() {
    std::string raw;
    if (!std::getline(in_, raw)) fail(line_, "grid ended early");
    ++line_;
    if (!raw.empty() && raw.back() == '\r') raw.pop_back();
    return raw;
  }
  int line() const { return line_; }

 private:
  std::istream& in_;
  int line_ = 0;
};

void readHeader(LineReader& reader, const std::string& kind) {
  std::istringstream line;
  std::string magic;
  int version = 0;
  if (!reader.next(line) || !(line >> magic >> version) || magic != kind)
    fail(reader.line(), "expected header '" + kind + " 1'");
  if (version != 1) fail(reader.line(), "unsupported version " + std::to_string(version));
}

/// Handles vertex/edge/grid records. Returns false for any other keyword.
bool parseGraphRecord(const std::string& key, std::istringstream& line, LineReader& reader,
                      Graph& graph) {
  if (key == "vertex") {
    Vertex v;
    if (!(line >> v.name >> v.x >> v.y)) fail(reader.line(), "vertex needs: name x y");
    if (!std::isfinite(v.x) || !std::isfinite(v.y)) fail(reader.line(), "non-finite coordinate");
    std::string option;
    while (line >> option) {
      if (option == "bay") {
        v.bay = true;
      } else if (option.rfind("capacity=", 0) == 0) {
        try {
          v.capacity = std::stoi(option.substr(9));
        } catch (const std::exception&) {
          fail(reader.line(), "bad capacity");
        }
        if (v.capacity < 1) fail(reader.line(), "capacity must be >= 1");
      } else {
        fail(reader.line(), "unknown vertex option '" + option + "'");
      }
    }
    graph.addVertex(v);
    return true;
  }
  if (key == "edge") {
    std::string from, to, option;
    if (!(line >> from >> to)) fail(reader.line(), "edge needs: from to");
    bool bidirectional = true;
    if (line >> option) {
      if (option != "directed") fail(reader.line(), "unknown edge option '" + option + "'");
      bidirectional = false;
    }
    graph.addEdge(from, to, bidirectional);
    return true;
  }
  if (key == "grid") {
    int width = 0, height = 0;
    double cell = 1.0;
    if (!(line >> width >> height) || width < 1 || height < 1 || width > 1000 || height > 1000)
      fail(reader.line(), "grid needs: width height [cell_metres]");
    line >> cell;
    if (!(cell > 0.0)) fail(reader.line(), "cell size must be positive");
    std::vector<std::string> rows;
    for (int y = 0; y < height; ++y) {
      rows.push_back(reader.rawRow());
      if (static_cast<int>(rows.back().size()) != width) fail(reader.line(), "grid row width");
      for (int x = 0; x < width; ++x) {
        const char c = rows.back()[idx(x)];
        if (c != '.' && c != '#' && c != 'b') fail(reader.line(), "grid cells must be . # or b");
        if (c == '#') continue;
        graph.addVertex({std::to_string(x) + "," + std::to_string(y), x * cell, y * cell,
                         c == 'b', 1});
      }
    }
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        const std::string here = std::to_string(x) + "," + std::to_string(y);
        if (!graph.contains(here)) continue;
        const std::string right = std::to_string(x + 1) + "," + std::to_string(y);
        const std::string down = std::to_string(x) + "," + std::to_string(y + 1);
        if (graph.contains(right)) graph.addEdge(here, right);
        if (graph.contains(down)) graph.addEdge(here, down);
      }
    }
    return true;
  }
  return false;
}

}  // namespace

VertexId Graph::addVertex(Vertex vertex) {
  if (index_.count(vertex.name)) throw InvalidInput("duplicate vertex '" + vertex.name + "'");
  const auto id = static_cast<VertexId>(vertices_.size());
  index_[vertex.name] = id;
  vertices_.push_back(std::move(vertex));
  successors_.emplace_back();
  predecessors_.emplace_back();
  return id;
}

void Graph::addEdge(const std::string& from, const std::string& to, bool bidirectional) {
  addEdge(find(from), find(to), bidirectional);
}

void Graph::addEdge(VertexId from, VertexId to, bool bidirectional) {
  if (from < 0 || to < 0 || from >= size() || to >= size()) throw InvalidInput("edge endpoint");
  if (from == to) throw InvalidInput("self-loop at '" + vertex(from).name + "'");
  edges_.push_back({from, to, bidirectional});
  insertSorted(successors_[idx(from)], to);
  insertSorted(predecessors_[idx(to)], from);
  if (bidirectional) {
    insertSorted(successors_[idx(to)], from);
    insertSorted(predecessors_[idx(from)], to);
  }
}

VertexId Graph::find(const std::string& name) const {
  const auto it = index_.find(name);
  if (it == index_.end()) throw InvalidInput("unknown vertex '" + name + "'");
  return it->second;
}

std::vector<std::int64_t> Graph::hopsFrom(VertexId source) const {
  return bfs(size(), source, [this](VertexId v) -> const std::vector<VertexId>& {
    return successors(v);
  });
}

std::vector<std::int64_t> Graph::hopsTo(VertexId target) const {
  return bfs(size(), target, [this](VertexId v) -> const std::vector<VertexId>& {
    return predecessors(v);
  });
}

std::vector<std::int64_t> Graph::millimetresFrom(VertexId source) const {
  std::vector<std::int64_t> dist(idx(size()), kUnreachable);
  using Item = std::pair<std::int64_t, VertexId>;
  std::priority_queue<Item, std::vector<Item>, std::greater<>> open;
  dist[idx(source)] = 0;
  open.push({0, source});
  while (!open.empty()) {
    const auto [d, v] = open.top();
    open.pop();
    if (d != dist[idx(v)]) continue;
    for (VertexId w : successors(v)) {
      const double metres = std::hypot(vertex(w).x - vertex(v).x, vertex(w).y - vertex(v).y);
      const std::int64_t nd = d + std::llround(metres * 1000.0);
      if (nd >= dist[idx(w)]) continue;
      dist[idx(w)] = nd;
      open.push({nd, w});
    }
  }
  return dist;
}

Graph parseGraph(std::istream& in) {
  LineReader reader(in);
  readHeader(reader, "fleetiq-graph");
  Graph graph;
  std::istringstream line;
  while (reader.next(line)) {
    std::string key;
    line >> key;
    if (!parseGraphRecord(key, line, reader, graph))
      fail(reader.line(), "unknown record '" + key + "'");
  }
  if (graph.size() == 0) throw InvalidInput("graph has no vertices");
  return graph;
}

Instance parseInstance(std::istream& in, const std::string& base_dir) {
  LineReader reader(in);
  readHeader(reader, "fleetiq-instance");
  Instance instance;
  std::istringstream line;
  std::set<std::string> names;
  auto unique = [&](const std::string& name) {
    if (!names.insert(name).second) fail(reader.line(), "duplicate name '" + name + "'");
  };
  while (reader.next(line)) {
    std::string key;
    line >> key;
    if (key == "name") {
      line >> instance.name;
    } else if (key == "graph") {
      std::string relative;
      line >> relative;
      if (instance.graph.size() != 0) fail(reader.line(), "graph already defined");
      std::ifstream file(std::filesystem::path(base_dir) / relative);
      if (!file) fail(reader.line(), "cannot open graph '" + relative + "'");
      instance.graph = parseGraph(file);
    } else if (key == "agent") {
      std::string name, start, goal;
      if (!(line >> name >> start >> goal)) fail(reader.line(), "agent needs: name start goal");
      unique(name);
      instance.agents.push_back({name, instance.graph.find(start), instance.graph.find(goal)});
    } else if (key == "robot") {
      std::string name, at;
      if (!(line >> name >> at)) fail(reader.line(), "robot needs: name vertex");
      unique(name);
      instance.robots.push_back({name, instance.graph.find(at)});
    } else if (key == "job") {
      std::string name, pickup, dropoff;
      if (!(line >> name >> pickup >> dropoff)) fail(reader.line(), "job needs: name from to");
      unique(name);
      instance.jobs.push_back({name, instance.graph.find(pickup), instance.graph.find(dropoff)});
    } else if (!parseGraphRecord(key, line, reader, instance.graph)) {
      fail(reader.line(), "unknown record '" + key + "'");
    }
  }
  if (instance.graph.size() == 0) throw InvalidInput("instance has no graph");
  return instance;
}

Instance loadInstance(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw InvalidInput("cannot open '" + path + "'");
  Instance instance =
      parseInstance(file, std::filesystem::path(path).parent_path().string());
  if (instance.name.empty()) instance.name = std::filesystem::path(path).stem().string();
  return instance;
}

void validateForMapf(const Instance& instance) {
  if (instance.agents.empty()) throw InvalidInput("no agents");
  for (VertexId v = 0; v < instance.graph.size(); ++v)
    if (instance.graph.vertex(v).capacity != 1)
      throw InvalidInput("MAPF solvers require unit capacity at '" +
                         instance.graph.vertex(v).name + "'");
  std::set<VertexId> starts, goals;
  for (const Agent& a : instance.agents) {
    if (!starts.insert(a.start).second) throw InvalidInput("duplicate start for " + a.name);
    if (!goals.insert(a.goal).second) throw InvalidInput("duplicate goal for " + a.name);
  }
}

}  // namespace fleet_core
