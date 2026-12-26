#include "fleet_core/zone_coordinator.hpp"

#include <algorithm>
#include <stdexcept>
#include <tuple>

namespace fleet_core {

const char* toString(RobotPhase phase) {
  switch (phase) {
    case RobotPhase::kIdle: return "idle";
    case RobotPhase::kApproaching: return "approaching";
    case RobotPhase::kWaiting: return "waiting";
    case RobotPhase::kGranted: return "granted";
    case RobotPhase::kTraversing: return "traversing";
    case RobotPhase::kClearing: return "clearing";
    case RobotPhase::kComplete: return "complete";
    case RobotPhase::kFailed: return "failed";
    case RobotPhase::kBlocked: return "blocked";
  }
  return "unknown";
}

ZoneCoordinator::ZoneCoordinator(std::vector<std::string> robots, ZoneConfig config, double now)
    : config_(config), next_generation_(config.first_generation), started_at_(now) {
  if (robots.empty() || config.first_generation == 0)
    throw std::invalid_argument("zone coordinator needs robots and a non-zero generation");
  for (auto& name : robots) robots_[name];
  setBlocked("vacancy unproven after start", now);
}

bool ZoneCoordinator::fresh(const RobotState& r, double now) const {
  return now - r.stamp <= config_.heartbeat_timeout;
}

void ZoneCoordinator::log(double now, const std::string& type, const std::string& robot,
                          const std::string& id, const std::string& detail) {
  events_.push_back({now, type, robot, id, generation(), detail});
}

void ZoneCoordinator::setBlocked(const std::string& reason, double now) {
  if (block_reason_ == reason) return;
  const bool was_blocked = blocked();
  block_reason_ = reason;
  if (!reason.empty()) log(now, "blocked", holder_, holder_request_, reason);
  else if (was_blocked) log(now, "unblocked", holder_, holder_request_);
}

std::vector<std::string> ZoneCoordinator::queue() const {
  std::vector<std::string> names;
  for (const auto& r : queue_) names.push_back(r.robot);
  return names;
}

void ZoneCoordinator::approach(const std::string& robot, double now) {
  auto& state = robots_.at(robot);
  if (state.phase != RobotPhase::kIdle && state.phase != RobotPhase::kComplete &&
      state.phase != RobotPhase::kFailed)
    return;
  state.phase = RobotPhase::kApproaching;
  log(now, "approaching", robot);
}

Reply ZoneCoordinator::request(const std::string& robot, const std::string& id, double now,
                               double deadline) {
  const auto it = robots_.find(robot);
  if (it == robots_.end() || id.empty()) return Reply::kRejected;
  if (robot == holder_) {
    // A retry must not revive a grant the robot has already given up.
    return id == holder_request_ && !relinquished_ ? Reply::kGranted : Reply::kRejected;
  }
  for (const auto& r : queue_)
    if (r.robot == robot) return r.id == id ? Reply::kQueued : Reply::kRejected;
  if (id == it->second.last_finished_request) return Reply::kAlreadyComplete;
  Request entry{robot, id, now, deadline};
  const auto place = std::upper_bound(queue_.begin(), queue_.end(), entry,
                                      [](const Request& a, const Request& b) {
                                        return std::tie(a.time, a.robot) < std::tie(b.time, b.robot);
                                      });
  queue_.insert(place, entry);
  it->second.phase = RobotPhase::kWaiting;
  log(now, "requested", robot, id);
  return Reply::kQueued;
}

void ZoneCoordinator::heartbeat(const std::string& robot, Occupancy occupancy, double stamp,
                                double now) {
  const auto it = robots_.find(robot);
  if (it == robots_.end()) return;
  auto& state = it->second;
  if (stamp <= state.stamp || stamp > now + config_.clock_tolerance) return;
  const Occupancy before = state.occupancy;
  state.stamp = stamp;
  state.occupancy = occupancy;
  if (robot == holder_) {
    if (occupancy == Occupancy::kInside && !entered_) {
      entered_ = true;
      entered_at_ = now;
      state.phase = RobotPhase::kTraversing;
      log(now, "entered", robot, holder_request_);
    } else if (occupancy == Occupancy::kInside && state.phase == RobotPhase::kClearing) {
      state.phase = RobotPhase::kTraversing;  // reversed back across the boundary
      log(now, "reentered", robot, holder_request_);
    } else if (occupancy == Occupancy::kOutside && state.phase == RobotPhase::kTraversing) {
      state.phase = RobotPhase::kClearing;
      log(now, "footprint_clear", robot, holder_request_);
    }
  } else if (occupancy == Occupancy::kInside && before != Occupancy::kInside) {
    log(now, "unauthorized_entry", robot);
  }
}

Reply ZoneCoordinator::release(const std::string& robot, const std::string& id,
                               std::uint64_t generation, double now) {
  if (robot.empty() || robot != holder_ || id != holder_request_ || generation != generation_) {
    log(now, "stale_release", robot, id, "message generation " + std::to_string(generation));
    return Reply::kRejected;
  }
  if (!relinquished_) {
    relinquished_ = true;
    relinquished_at_ = now;
    log(now, "release_requested", robot, id);
  }
  return Reply::kAccepted;
}

Reply ZoneCoordinator::cancel(const std::string& robot, const std::string& id, double now) {
  const auto queued = std::find_if(queue_.begin(), queue_.end(), [&](const Request& r) {
    return r.robot == robot && r.id == id;
  });
  if (queued != queue_.end()) {
    queue_.erase(queued);
    robots_.at(robot).phase = RobotPhase::kFailed;
    robots_.at(robot).last_finished_request = id;
    log(now, "cancelled_before_grant", robot, id);
    return Reply::kAccepted;
  }
  if (robot.empty() || robot != holder_ || id != holder_request_) return Reply::kRejected;
  if (!cancelled_) {
    cancelled_ = true;
    log(now, entered_ ? "cancelled_inside" : "cancelled_before_entry", robot, id);
  }
  return release(robot, id, generation_, now);
}

bool ZoneCoordinator::operatorClear(const std::string& operator_name, double now) {
  if (!blocked() || operator_name.empty()) return false;
  // Fresh telemetry that contradicts the operator wins.
  for (const auto& [name, r] : robots_)
    if (fresh(r, now) && r.occupancy != Occupancy::kOutside) return false;
  log(now, "operator_clear", holder_, holder_request_, "by " + operator_name);
  for (auto& [name, r] : robots_)
    if (!fresh(r, now)) r.occupancy = Occupancy::kOutside;
  needs_vacancy_proof_ = false;
  if (!holder_.empty()) clearHolder(RobotPhase::kFailed, now, "operator recovery");
  setBlocked("", now);
  return true;
}

void ZoneCoordinator::clearHolder(RobotPhase phase, double now, const std::string& why) {
  log(now, "released", holder_, holder_request_, why);
  auto& state = robots_.at(holder_);
  state.phase = phase;
  state.last_finished_request = holder_request_;
  holder_.clear();
  holder_request_.clear();
  entered_ = relinquished_ = cancelled_ = false;
}

void ZoneCoordinator::tick(double now) {
  for (auto it = queue_.begin(); it != queue_.end();) {
    if (it->deadline > 0.0 && now > it->deadline) {
      robots_.at(it->robot).phase = RobotPhase::kFailed;
      robots_.at(it->robot).last_finished_request = it->id;
      log(now, "deadline_missed", it->robot, it->id);
      it = queue_.erase(it);
    } else {
      ++it;
    }
  }

  if (needs_vacancy_proof_) {
    // Evidence must postdate this process, so a replayed old heartbeat proves nothing.
    needs_vacancy_proof_ = std::any_of(robots_.begin(), robots_.end(), [&](const auto& item) {
      const RobotState& r = item.second;
      return r.occupancy != Occupancy::kOutside || r.stamp <= started_at_ || !fresh(r, now);
    });
    if (needs_vacancy_proof_) return;
  }

  if (!holder_.empty()) {
    auto& state = robots_.at(holder_);
    const bool current = fresh(state, now);
    if (current && relinquished_ && state.occupancy == Occupancy::kOutside &&
        state.stamp > relinquished_at_) {
      clearHolder(cancelled_ ? RobotPhase::kFailed : RobotPhase::kComplete, now,
                  "footprint confirmed outside");
    } else {
      std::string reason;
      if (!current) reason = "holder heartbeat lost";
      else if (state.occupancy == Occupancy::kUncertain) reason = "holder position uncertain";
      else if (!entered_ && now - granted_at_ > config_.entry_timeout) reason = "entry overdue";
      else if (entered_ && now - entered_at_ > config_.traverse_timeout) reason = "exit overdue";
      setBlocked(reason, now);
      if (blocked()) {
        state.phase = RobotPhase::kBlocked;
      } else if (state.phase == RobotPhase::kBlocked) {
        state.phase = !entered_ ? RobotPhase::kGranted
                      : state.occupancy == Occupancy::kInside ? RobotPhase::kTraversing
                                                              : RobotPhase::kClearing;
      }
      return;
    }
  }

  // Free. A robot without a grant may only be ignored if it was last seen outside.
  for (const auto& [name, r] : robots_) {
    if (r.occupancy != Occupancy::kOutside) {
      setBlocked("possible occupancy by " + name, now);
      return;
    }
  }
  setBlocked("", now);
  if (queue_.empty()) return;
  const Request next = queue_.front();
  if (!fresh(robots_.at(next.robot), now)) return;  // strict FIFO: do not overtake
  queue_.erase(queue_.begin());
  holder_ = next.robot;
  holder_request_ = next.id;
  generation_ = next_generation_++;
  granted_at_ = now;
  robots_.at(holder_).phase = RobotPhase::kGranted;
  log(now, "granted", holder_, holder_request_);
}

bool ZoneCoordinator::mayEnter(const std::string& robot, std::uint64_t generation,
                               double now) const {
  return !robot.empty() && robot == holder_ && generation == generation_ && !relinquished_ &&
         !blocked() && fresh(robots_.at(robot), now);
}

}  // namespace fleet_core
