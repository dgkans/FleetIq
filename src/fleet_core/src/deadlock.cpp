#include "fleet_core/deadlock.hpp"

#include <algorithm>
#include <set>

namespace fleet_core {

const char* toString(DeadlockPhase phase) {
  switch (phase) {
    case DeadlockPhase::kClear: return "clear";
    case DeadlockPhase::kSuspected: return "suspected";
    case DeadlockPhase::kAwaitingAck: return "awaiting_cancel_ack";
    case DeadlockPhase::kYielding: return "yielding";
    case DeadlockPhase::kReplan: return "replan";
    case DeadlockPhase::kStopped: return "stopped";
  }
  return "unknown";
}

std::vector<std::vector<std::string>> findWaitCycles(const std::vector<AgentState>& agents) {
  std::map<std::string, std::string> holder;
  for (const auto& a : agents)
    for (const auto& zone : a.holds) holder[zone] = a.name;
  // Exclusive zones and one open request per robot give each node at most one successor.
  std::map<std::string, std::string> waits_on;
  for (const auto& a : agents) {
    if (!a.waits_for) continue;
    const auto it = holder.find(*a.waits_for);
    if (it != holder.end() && it->second != a.name) waits_on[a.name] = it->second;
  }
  std::set<std::vector<std::string>> cycles;
  for (const auto& [start, unused] : waits_on) {
    std::vector<std::string> trail;
    std::string at = start;
    while (waits_on.count(at) && std::find(trail.begin(), trail.end(), at) == trail.end()) {
      trail.push_back(at);
      at = waits_on[at];
    }
    if (at != start || !waits_on.count(at)) continue;  // led into a cycle, or to a free agent
    std::rotate(trail.begin(), std::min_element(trail.begin(), trail.end()), trail.end());
    cycles.insert(trail);
  }
  return {cycles.begin(), cycles.end()};
}

DeadlockDecision DeadlockResolver::stop(std::string reason) {
  decision_.phase = DeadlockPhase::kStopped;
  decision_.yielder.clear();
  decision_.bay.clear();
  decision_.reason = std::move(reason);
  return decision_;
}

DeadlockDecision DeadlockResolver::update(const std::vector<AgentState>& agents, double now) {
  auto find = [&](const std::string& name) {
    return std::find_if(agents.begin(), agents.end(),
                        [&](const AgentState& a) { return a.name == name; });
  };
  auto stale = [&](const std::string& name) {
    const auto it = find(name);
    return it == agents.end() || now - it->last_update > config_.stale_after;
  };

  if (decision_.phase == DeadlockPhase::kAwaitingAck) {
    if (now - cancel_sent_ > config_.ack_timeout) return stop("cancellation not acknowledged");
    return decision_;
  }
  if (decision_.phase == DeadlockPhase::kYielding) {
    if (stale(decision_.yielder)) return stop("lost telemetry from the yielding robot");
    return decision_;
  }
  if (decision_.phase == DeadlockPhase::kReplan) return decision_;

  const auto cycles = findWaitCycles(agents);
  if (cycles.empty()) {
    decision_ = {};
    return decision_;
  }
  const auto& cycle = cycles.front();
  if (cycle != decision_.cycle) {
    decision_ = {};
    decision_.cycle = cycle;
    cycle_since_ = now;
  }
  for (const auto& name : cycle)
    if (stale(name)) return stop("stale telemetry from " + name);

  double newest_progress = cycle_since_;
  for (const auto& name : cycle)
    newest_progress = std::max(newest_progress, find(name)->last_progress);
  if (now - newest_progress < config_.no_progress_for) {
    decision_.phase = DeadlockPhase::kSuspected;
    decision_.reason = "cycle observed; waiting for persistence";
    return decision_;
  }
  // Deterministic: the largest name with a confirmed free, reachable bay gives way.
  for (auto it = cycle.size(); it-- > 0;) {
    std::vector<std::string> ordered = cycle;
    std::sort(ordered.begin(), ordered.end());
    const auto agent = find(ordered[it]);
    if (agent->reachable_free_bays.empty()) continue;
    decision_.phase = DeadlockPhase::kAwaitingAck;
    decision_.yielder = agent->name;
    decision_.bay = agent->reachable_free_bays.front();
    decision_.reason = "persistent cycle without progress";
    cancel_sent_ = now;
    return decision_;
  }
  return stop("no reachable free bay");
}

void DeadlockResolver::onCancelAcknowledged(const std::string& agent, double now) {
  if (decision_.phase != DeadlockPhase::kAwaitingAck || agent != decision_.yielder) return;
  if (now - cancel_sent_ > config_.ack_timeout) {
    stop("cancellation acknowledged too late");
    return;
  }
  decision_.phase = DeadlockPhase::kYielding;
}

void DeadlockResolver::onYielderParked(const std::string& agent) {
  if (decision_.phase == DeadlockPhase::kYielding && agent == decision_.yielder)
    decision_.phase = DeadlockPhase::kReplan;
}

void DeadlockResolver::onReplanned() {
  if (decision_.phase == DeadlockPhase::kReplan) decision_ = {};
}

}  // namespace fleet_core
