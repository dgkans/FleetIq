#include "fleet_core/schedule.hpp"

#include <algorithm>
#include <cstdio>

namespace fleet_core {
namespace {
std::string seconds(double t) {
  char buffer[32];
  std::snprintf(buffer, sizeof buffer, "%.1f", t);
  return buffer;
}
}  // namespace

const char* toString(LegState state) {
  switch (state) {
    case LegState::kRejected: return "rejected";
    case LegState::kRunning: return "running";
    case LegState::kInside: return "inside";
    case LegState::kDone: return "done";
    case LegState::kHeld: return "held";
    case LegState::kFailed: return "failed";
  }
  return "unknown";
}

LegGate::Admission LegGate::execute(std::uint64_t version, std::uint64_t seq) {
  if (seq == seq_ && seq != 0) return {state_, false};  // repeat: report progress
  const bool busy = state_ == LegState::kRunning || state_ == LegState::kInside;
  if (version < version_ || seq < seq_ || busy || state_ == LegState::kFailed)
    return {LegState::kRejected, false};
  version_ = version;
  seq_ = seq;
  state_ = LegState::kRunning;
  return {state_, true};
}

LegState LegGate::hold(std::uint64_t version, std::uint64_t seq) {
  if (version < version_ || seq < seq_) return LegState::kRejected;
  if (seq > seq_) {
    if (state_ == LegState::kRunning || state_ == LegState::kInside) return LegState::kRejected;
    if (state_ == LegState::kFailed) return LegState::kFailed;
    seq_ = seq;
    state_ = LegState::kHeld;
  }
  version_ = version;
  return state_;
}

ScheduleExecutor::ScheduleExecutor(Graph graph, std::optional<VertexId> zone,
                                   std::vector<Agent> agents, ScheduleConfig config)
    : graph_(std::move(graph)), zone_(zone), agents_(std::move(agents)), config_(config) {
  if (!(config_.tick_seconds > 0) || !(config_.late_after > 0))
    throw InvalidInput("schedule times must be positive");
  for (const Agent& a : agents_) {
    if (zone_ && (a.start == *zone_ || a.goal == *zone_))
      throw InvalidInput(a.name + " may not start or stop in the zone");
    RobotState r;
    r.at = a.start;
    robots_.push_back(r);
  }
}

void ScheduleExecutor::log(double now, const std::string& type, int robot,
                           const std::string& detail) {
  events_.push_back({now, type, robot < 0 ? "" : agents_[idx(robot)].name, detail});
}

bool ScheduleExecutor::replan(double now) {
  Instance instance;
  instance.graph = graph_;
  instance.agents = agents_;
  for (std::size_t i = 0; i < robots_.size(); ++i)
    // A robot inside the aisle can only come out at the far gate, which it already claims.
    instance.agents[i].start = robots_[i].leg ? robots_[i].leg->to : robots_[i].at;
  result_ = config_.prioritized ? solvePrioritized(instance, config_.limits)
                                : solveCbs(instance, config_.limits);
  ++version_;
  const std::string label = "v" + std::to_string(version_);
  if (result_.status != Status::kSolved) {
    phase_ = Phase::kFailed;
    log(now, "plan_failed", -1, label + " " + toString(result_.status));
    return false;
  }
  epoch_ = now;
  windows_.clear();
  for (std::size_t i = 0; i < robots_.size(); ++i) {
    RobotState& r = robots_[i];
    const Path& path = result_.plan[i];
    r.route.clear();
    r.progress = 0;
    for (std::size_t t = 0; t < path.size(); ++t)
      if (r.route.empty() || r.route.back().vertex != path[t])
        r.route.push_back({path[t], static_cast<int>(t)});
    if (r.leg) {
      r.leg->reaches = 0;
      r.leg->carried = true;
      r.leg->sent = now;
    }
    for (std::size_t k = 0; k < r.route.size(); ++k)
      windows_.push_back({static_cast<int>(i), r.route[k].vertex,
                          now + r.route[k].tick * config_.tick_seconds,
                          k + 1 < r.route.size()
                              ? now + r.route[k + 1].tick * config_.tick_seconds : -1.0});
  }
  log(now, "plan", -1, label + " cost=" + std::to_string(sumOfCosts(result_.plan)) +
                           " makespan=" + std::to_string(makespan(result_.plan)));
  return true;
}

bool ScheduleExecutor::begin(double now) {
  if (version_ != 0) throw std::logic_error("begin() called twice");
  if (!replan(now)) return false;
  for (RobotState& r : robots_) {
    Leg leg;
    leg.seq = r.next_seq++;
    leg.from = leg.to = r.at;
    leg.sent = now;
    leg.expected = 2 * config_.tick_seconds;
    r.leg = leg;
  }
  return true;
}

bool ScheduleExecutor::claimedByOther(int robot, VertexId v) const {
  for (std::size_t j = 0; j < robots_.size(); ++j) {
    if (j == idx(robot)) continue;
    const RobotState& r = robots_[j];
    if (r.at == v) return true;
    if (r.leg && (r.leg->to == v || r.leg->from == v || (r.leg->cross && zone_ && *zone_ == v)))
      return true;
  }
  return false;
}

bool ScheduleExecutor::earlierVisitsDone(int robot, std::size_t visit) const {
  const Visit& mine = robots_[idx(robot)].route[visit];
  for (std::size_t j = 0; j < robots_.size(); ++j) {
    if (j == idx(robot)) continue;
    const RobotState& other = robots_[j];
    for (std::size_t k = 0; k < other.route.size(); ++k)
      if (other.route[k].vertex == mine.vertex && other.route[k].tick < mine.tick &&
          other.progress <= k)
        return false;
  }
  return true;
}

void ScheduleExecutor::dispatch(double now) {
  for (std::size_t i = 0; i < robots_.size(); ++i) {
    RobotState& r = robots_[i];
    const int me = static_cast<int>(i);
    if (r.leg || r.progress + 1 >= r.route.size()) continue;
    std::size_t reach = r.progress + 1;
    const bool cross = zone_ && r.route[reach].vertex == *zone_;
    if (cross) ++reach;  // the constructor and unique goals guarantee an exit vertex
    bool clear = true;
    for (std::size_t k = r.progress + 1; k <= reach; ++k)
      clear = clear && !claimedByOther(me, r.route[k].vertex) && earlierVisitsDone(me, k);
    if (!clear) continue;
    // Leave no sooner than planned only if someone else depends on it: order alone is enough.
    Leg leg;
    leg.seq = r.next_seq++;
    leg.cross = cross;
    leg.from = r.at;
    leg.to = r.route[reach].vertex;
    leg.reaches = reach;
    leg.sent = now;
    int travel = 0;
    for (std::size_t k = r.progress + 1; k <= reach; ++k) travel += 1;
    leg.expected = travel * config_.tick_seconds;
    r.leg = leg;
    log(now, "leg_sent", me, "v" + std::to_string(version_) + " #" + std::to_string(leg.seq) + " " +
                                 graph_.vertex(leg.from).name + "->" + graph_.vertex(leg.to).name +
                                 (cross ? " crossing" : ""));
  }
}

std::vector<LegCommand> ScheduleExecutor::poll(double now) {
  if (version_ == 0) throw std::logic_error("poll() before begin()");
  if (phase_ == Phase::kFinished || phase_ == Phase::kFailed) return {};
  if (phase_ == Phase::kStaging &&
      std::none_of(robots_.begin(), robots_.end(), [](const RobotState& r) { return r.leg.has_value(); })) {
    // Everyone stands on its start vertex: shift the predictions to the real start.
    for (Window& w : windows_) {
      w.begin += now - epoch_;
      if (w.end >= 0) w.end += now - epoch_;
    }
    epoch_ = now;
    phase_ = Phase::kRunning;
    log(now, "staged", -1);
  }
  if (phase_ == Phase::kRunning) {
    for (std::size_t i = 0; i < robots_.size(); ++i) {
      const auto& leg = robots_[i].leg;
      if (!leg || now - leg->sent <= leg->expected + config_.late_after) continue;
      if (replans_ >= config_.max_replans) {
        if (!limit_logged_) log(now, "replan_limit", static_cast<int>(i), "waiting without new plans");
        limit_logged_ = true;
        continue;
      }
      ++replans_;
      phase_ = Phase::kSettling;
      log(now, "delay_detected", static_cast<int>(i), "leg #" + std::to_string(leg->seq) + " took over " +
                                                          seconds(now - leg->sent) + " s");
      break;
    }
  }
  if (phase_ == Phase::kSettling) {
    // Plan only when each robot stands on a confirmed vertex or is confirmed inside the aisle, and
    // when each one, idle or not, already refuses every command of the old version.
    const bool settled = std::all_of(robots_.begin(), robots_.end(), [this](const RobotState& r) {
      return (!r.leg || r.leg->inside) && r.acknowledged > version_;
    });
    if (settled) {
      if (!replan(now)) return {};
      phase_ = Phase::kRunning;
    }
  }
  if (phase_ == Phase::kRunning) {
    const bool finished = std::all_of(robots_.begin(), robots_.end(), [](const RobotState& r) {
      return !r.leg && r.progress + 1 == r.route.size();
    });
    if (finished) {
      phase_ = Phase::kFinished;
      log(now, "finished", -1, "replans=" + std::to_string(replans_));
      return {};
    }
    dispatch(now);
  }
  std::vector<LegCommand> out;
  for (std::size_t i = 0; i < robots_.size(); ++i) {
    const auto& leg = robots_[i].leg;
    LegCommand c;
    c.robot = static_cast<int>(i);
    if (!leg) {
      if (phase_ != Phase::kSettling || robots_[i].acknowledged > version_) continue;
      // Idle robot: "withdraw" its last, already closed leg to announce the new version.
      c.hold = true;
      c.version = version_ + 1;
      c.seq = robots_[i].next_seq - 1;
      c.from = c.to = robots_[i].at;
      out.push_back(c);
      continue;
    }
    // While settling, withdraw under the NEXT version so that older commands are refused.
    c.hold = phase_ == Phase::kSettling;
    c.version = version_ + (c.hold ? 1 : 0);
    c.seq = leg->seq;
    c.cross = leg->cross;
    c.from = leg->from;
    c.to = leg->to;
    out.push_back(c);
  }
  return out;
}

void ScheduleExecutor::onReply(int robot, std::uint64_t seq, LegState state,
                               std::uint64_t gate_version, double now) {
  RobotState& r = robots_.at(idx(robot));
  r.acknowledged = std::max(r.acknowledged, gate_version);
  if (!r.leg || r.leg->seq != seq || phase_ == Phase::kFinished || phase_ == Phase::kFailed) return;
  switch (state) {
    case LegState::kInside:
      if (!r.leg->inside) log(now, "inside", robot, "#" + std::to_string(seq));
      r.leg->inside = true;
      break;
    case LegState::kDone: {
      r.at = r.leg->to;
      // A carried crossing ends on route index 0 of the new plan.
      if (r.leg->carried || phase_ != Phase::kStaging) r.progress = r.leg->reaches;
      const double planned = epoch_ + (r.route.empty() ? 0 : r.route[r.progress].tick) * config_.tick_seconds;
      log(now, phase_ == Phase::kStaging ? "at_start" : "leg_done", robot,
          "#" + std::to_string(seq) + " at " + graph_.vertex(r.at).name +
              (phase_ == Phase::kStaging ? "" : " planned=" + seconds(planned) + " actual=" + seconds(now)));
      r.leg.reset();
      break;
    }
    case LegState::kHeld:
      log(now, "held", robot, "#" + std::to_string(seq) + " at " + graph_.vertex(r.at).name);
      r.leg.reset();
      break;
    case LegState::kFailed:
      phase_ = Phase::kFailed;
      log(now, "robot_failed", robot, "#" + std::to_string(seq));
      break;
    case LegState::kRunning:
    case LegState::kRejected:  // keep asking; a rejection never frees a claimed vertex
      break;
  }
}

}  // namespace fleet_core
