// fleetiq_plan: run and compare planners on an instance file; writes machine-readable JSON.
#include <cstdio>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <sstream>

#include "fleet_core/assignment.hpp"
#include "fleet_core/checker.hpp"
#include "fleet_core/dispatch_sim.hpp"
#include "fleet_core/mapf.hpp"

using namespace fleet_core;

namespace {

std::string quote(const std::string& s) {
  std::string out = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    if (static_cast<unsigned char>(c) < 0x20) {
      char buf[8];
      std::snprintf(buf, sizeof buf, "\\u%04x", c);
      out += buf;
    } else {
      out += c;
    }
  }
  return out + "\"";
}

template <class T, class F>
std::string array(const std::vector<T>& items, F&& render) {
  std::string out = "[";
  for (std::size_t i = 0; i < items.size(); ++i) out += (i ? "," : "") + render(items[i]);
  return out + "]";
}

std::string graphJson(const Graph& g) {
  std::ostringstream out;
  out << "{\"vertices\":[";
  for (VertexId v = 0; v < g.size(); ++v)
    out << (v ? "," : "") << "{\"name\":" << quote(g.vertex(v).name) << ",\"x\":" << g.vertex(v).x
        << ",\"y\":" << g.vertex(v).y << ",\"bay\":" << (g.vertex(v).bay ? "true" : "false") << "}";
  out << "],\"edges\":" << array(g.edges(), [](const Edge& e) {
    return "[" + std::to_string(e.from) + "," + std::to_string(e.to) + "," +
           (e.bidirectional ? "true" : "false") + "]";
  }) << "}";
  return out.str();
}

std::string resultJson(const Instance& in, const std::string& solver, const Result& r) {
  std::ostringstream out;
  out << "{\"solver\":" << quote(solver) << ",\"status\":" << quote(toString(r.status))
      << ",\"detail\":" << quote(r.detail) << ",\"proven_optimal\":" << (r.optimal ? "true" : "false")
      << ",\"runtime_ms\":" << r.stats.runtime_ms
      << ",\"high_level_expanded\":" << r.stats.high_level_expanded
      << ",\"high_level_generated\":" << r.stats.high_level_generated
      << ",\"low_level_expanded\":" << r.stats.low_level_expanded
      << ",\"duplicate_nodes\":" << r.stats.duplicate_nodes
      << ",\"approx_peak_bytes\":" << r.stats.approx_peak_bytes;
  if (r.status == Status::kSolved) {
    const CheckReport check = checkPlan(in, r.plan);
    out << ",\"sum_of_costs\":" << check.sum_of_costs << ",\"makespan\":" << check.makespan
        << ",\"checker\":{\"valid\":" << (check.valid ? "true" : "false")
        << ",\"errors\":" << array(check.errors, quote) << ",\"conflict_count\":"
        << check.conflicts.size() << ",\"conflicts\":" << array(check.conflicts, [&](const Conflict& c) {
             std::ostringstream s;
             s << "{\"kind\":" << (c.kind == Conflict::Kind::kSwap ? "\"swap\"" : "\"vertex\"")
               << ",\"tick\":" << c.tick << ",\"agents\":[" << c.agent_a << "," << c.agent_b
               << "],\"at\":[" << c.vertex_a << "," << c.vertex_b << "]}";
             return s.str();
           }) << "},\"paths\":" << array(r.plan, [](const Path& p) {
             return array(p, [](VertexId v) { return std::to_string(v); });
           });
  }
  out << "}";
  return out.str();
}

std::string assignmentJson(const Assignment& a, const Instance& in) {
  std::ostringstream out;
  out << "{\"matched\":" << a.matched << ",\"cost\":" << a.cost << ",\"pairs\":{";
  bool first = true;
  for (std::size_t r = 0; r < a.job_of_robot.size(); ++r) {
    if (a.job_of_robot[r] < 0) continue;
    out << (first ? "" : ",") << quote(in.robots[r].name) << ":"
        << quote(in.jobs[static_cast<std::size_t>(a.job_of_robot[r])].name);
    first = false;
  }
  out << "}}";
  return out.str();
}

int usage() {
  std::cerr << "usage:\n"
               "  fleetiq_plan solve  FILE [--solvers independent,prioritized,cbs,oracle]\n"
               "                      [--horizon N] [--wall-ms N] [--max-nodes N] [--out FILE]\n"
               "  fleetiq_plan assign FILE [--unit hops|mm] [--out FILE]\n"
               "  fleetiq_plan dispatch FILE --releases S,S,... [--speed M/S] [--horizon SECONDS]\n"
               "Exit codes: 0 ran (see each status), 2 bad usage or invalid instance,\n"
               "            3 a solver returned a plan the checker rejects.\n";
  return 2;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3) return usage();
  const std::string command = argv[1], file = argv[2];
  std::map<std::string, std::string> opt{{"--solvers", "independent,prioritized,cbs"},
                                         {"--horizon", "256"}, {"--wall-ms", "5000"},
                                         {"--max-nodes", "200000"}, {"--unit", "hops"},
                                         {"--out", ""}, {"--releases", ""}, {"--speed", "0.4"}};
  for (int i = 3; i < argc; i += 2) {
    if (!opt.count(argv[i]) || i + 1 >= argc) return usage();
    opt[argv[i]] = argv[i + 1];
  }
  try {
    const Instance in = loadInstance(file);
    std::ostringstream json;
    json << "{\"format\":\"fleetiq-result\",\"version\":1,\"instance\":" << quote(in.name);
    int code = 0;
    if (command == "assign") {
      if (opt["--unit"] != "hops" && opt["--unit"] != "mm") return usage();
      const auto unit = opt["--unit"] == "mm" ? CostUnit::kMillimetres : CostUnit::kHops;
      const CostMatrix cost = buildCostMatrix(in.graph, in.robots, in.jobs, unit);
      json << ",\"unit\":" << quote(opt["--unit"]) << ",\"greedy\":"
           << assignmentJson(assignGreedy(cost), in) << ",\"hungarian\":"
           << assignmentJson(assignHungarian(cost), in) << "}";
    } else if (command == "dispatch") {
      std::vector<double> releases;
      std::istringstream list(opt["--releases"]);
      for (std::string item; std::getline(list, item, ',');) releases.push_back(std::stod(item));
      json << ",\"model\":\"no traffic, constant speed\"";
      for (const bool greedy : {true, false}) {
        const DispatchResult r =
            simulateDispatch(in.graph, in.robots, in.jobs, releases, 1000 * std::stod(opt["--speed"]),
                             std::stod(opt["--horizon"]), greedy ? assignGreedy : assignHungarian);
        json << (greedy ? ",\"greedy\"" : ",\"hungarian\"") << ":{\"driven_m\":" << r.driven_mm / 1000
             << ",\"empty_m\":" << r.empty_mm / 1000 << ",\"completed_at\":"
             << array(r.completed_at, [](double t) { return t < 0 ? "null" : std::to_string(t); }) << "}";
      }
      json << "}";
    } else if (command == "solve") {
      Limits limits;
      limits.horizon = std::stoi(opt["--horizon"]);
      limits.wall = std::chrono::milliseconds(std::stol(opt["--wall-ms"]));
      limits.max_high_level_nodes = std::stoll(opt["--max-nodes"]);
      if (limits.horizon < 1 || limits.wall.count() < 1) return usage();
      const std::map<std::string, std::function<Result()>> solvers{
          {"independent", [&] { return solveIndependent(in, limits); }},
          {"prioritized", [&] { return solvePrioritized(in, limits); }},
          {"cbs", [&] { return solveCbs(in, limits); }},
          {"oracle", [&] { return solveOracle(in, limits); }}};
      json << ",\"limits\":{\"horizon\":" << limits.horizon << ",\"wall_ms\":" << limits.wall.count()
           << ",\"max_high_level_nodes\":" << limits.max_high_level_nodes << "},\"graph\":"
           << graphJson(in.graph) << ",\"agents\":" << array(in.agents, [](const Agent& a) {
                return "{\"name\":" + quote(a.name) + ",\"start\":" + std::to_string(a.start) +
                       ",\"goal\":" + std::to_string(a.goal) + "}";
              }) << ",\"results\":[";
      std::istringstream names(opt["--solvers"]);
      std::string name;
      for (bool first = true; std::getline(names, name, ','); first = false) {
        const auto it = solvers.find(name);
        if (it == solvers.end()) return usage();
        const Result r = it->second();
        json << (first ? "" : ",") << resultJson(in, name, r);
        std::cerr << in.name << " " << name << ": " << toString(r.status);
        if (r.status == Status::kSolved) {
          const CheckReport check = checkPlan(in, r.plan);
          std::cerr << " soc=" << check.sum_of_costs << " makespan=" << check.makespan
                    << " conflicts=" << check.conflicts.size();
          // The independent baseline is allowed to conflict; the planners are not.
          if (!check.errors.empty() || (name != "independent" && !check.valid)) code = 3;
        }
        std::cerr << " time_ms=" << r.stats.runtime_ms << "\n";
      }
      json << "]}";
    } else {
      return usage();
    }
    if (opt["--out"].empty()) {
      std::cout << json.str() << "\n";
    } else {
      if (std::ifstream(opt["--out"])) throw InvalidInput("refusing to overwrite " + opt["--out"]);
      std::ofstream out(opt["--out"]);
      out << json.str() << "\n";
      if (!out) throw InvalidInput("cannot write " + opt["--out"]);
    }
    return code;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 2;
  }
}
