// Executes a discrete plan on robots with uncertain timing. ROS-free; times are seconds.
//
// The plan fixes the ORDER in which robots visit each vertex; its times are only predictions.
// Invariant, independent of the plan: a leg is dispatched only if no other robot claims any vertex
// that the leg enters. A robot claims its last confirmed vertex and every vertex of an open leg.
#pragma once
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "fleet_core/mapf.hpp"

namespace fleet_core {

enum class LegState { kRejected, kRunning, kInside, kDone, kHeld, kFailed };
const char* toString(LegState state);

/// Robot-side admission of leg commands. Every command is safe to repeat, delay or reorder.
class LegGate {
 public:
  /// kRunning: start it if `fresh`. kRejected: stale version or an already superseded leg.
  struct Admission { LegState state = LegState::kRejected; bool fresh = false; };
  Admission execute(std::uint64_t version, std::uint64_t seq);
  /// Withdraw leg `seq`. A leg that never arrived is closed, so its late copy cannot start.
  LegState hold(std::uint64_t version, std::uint64_t seq);
  void update(LegState state) { state_ = state; }  ///< progress of the current leg
  std::uint64_t version() const { return version_; }
  std::uint64_t seq() const { return seq_; }
  LegState state() const { return state_; }

 private:
  std::uint64_t version_ = 0, seq_ = 0;
  LegState state_ = LegState::kDone;
};

struct LegCommand {
  int robot = 0;
  std::uint64_t version = 0;
  std::uint64_t seq = 0;
  bool hold = false;   ///< withdraw `seq` instead of executing it
  bool cross = false;  ///< the leg passes through the exclusive zone vertex
  VertexId from = 0;
  VertexId to = 0;
};

struct ScheduleConfig {
  double tick_seconds = 6.0;
  double late_after = 15.0;  ///< a leg this much longer than predicted triggers a replan
  int max_replans = 3;
  bool prioritized = false;  ///< use the prioritized planner instead of CBS
  Limits limits;
};

struct ScheduleEvent {
  double time = 0.0;
  std::string type;
  std::string robot;
  std::string detail;
};

/// Predicted occupancy of one vertex by one robot. `end` < 0 means "stays".
struct Window { int robot; VertexId vertex; double begin; double end; };

class ScheduleExecutor {
 public:
  enum class Phase { kStaging, kRunning, kSettling, kFinished, kFailed };
  /// `zone` is the vertex that stands for the whole aisle, if any.
  ScheduleExecutor(Graph graph, std::optional<VertexId> zone, std::vector<Agent> agents,
                   ScheduleConfig config);

  /// Plans version 1 and starts moving every robot to its start vertex. False if unsolved.
  bool begin(double now);
  /// Advances the schedule. Returns every command that still needs an answer; resend freely.
  std::vector<LegCommand> poll(double now);
  /// Feed the robot's answer about leg `seq`. Late and repeated answers are harmless.
  /// `gate_version` is the robot's LegGate version: proof of which commands it now refuses.
  void onReply(int robot, std::uint64_t seq, LegState state, std::uint64_t gate_version, double now);

  Phase phase() const { return phase_; }
  std::uint64_t version() const { return version_; }
  int replans() const { return replans_; }
  const Result& plan() const { return result_; }
  const std::vector<Window>& windows() const { return windows_; }
  const std::vector<ScheduleEvent>& events() const { return events_; }
  const std::vector<Agent>& agents() const { return agents_; }
  const Graph& graph() const { return graph_; }
  VertexId confirmed(int robot) const { return robots_[idx(robot)].at; }

 private:
  struct Visit { VertexId vertex; int tick; };
  struct Leg {
    std::uint64_t seq = 0;
    bool cross = false, inside = false, carried = false;
    VertexId from = 0, to = 0;
    std::size_t reaches = 0;  ///< route index confirmed when the leg is done
    double sent = 0.0, expected = 0.0;
  };
  struct RobotState {
    VertexId at = 0;
    std::vector<Visit> route;  ///< distinct vertices with predicted arrival ticks
    std::size_t progress = 0;  ///< confirmed index into route
    std::optional<Leg> leg;
    std::uint64_t next_seq = 1;
    std::uint64_t acknowledged = 0;  ///< newest version this robot is known to enforce
  };
  static std::size_t idx(int i) { return static_cast<std::size_t>(i); }
  void log(double now, const std::string& type, int robot, const std::string& detail = {});
  bool replan(double now);
  void dispatch(double now);
  bool claimedByOther(int robot, VertexId v) const;
  bool earlierVisitsDone(int robot, std::size_t visit) const;

  Graph graph_;
  std::optional<VertexId> zone_;
  std::vector<Agent> agents_;
  ScheduleConfig config_;
  Phase phase_ = Phase::kStaging;
  std::uint64_t version_ = 0;
  int replans_ = 0;
  bool limit_logged_ = false;
  double epoch_ = 0.0;
  Result result_;
  std::vector<RobotState> robots_;
  std::vector<Window> windows_;
  std::vector<ScheduleEvent> events_;
};

}  // namespace fleet_core
