// Wait-for graph diagnosis and a conservative yield protocol. Times are caller-supplied seconds.
#pragma once
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace fleet_core {

/// One robot's live resource state, built from current holders and open requests.
struct AgentState {
  std::string name;
  std::vector<std::string> holds;
  std::optional<std::string> waits_for;
  double last_update = 0.0;    ///< time of the newest telemetry
  double last_progress = 0.0;  ///< time it last made measurable progress
  std::vector<std::string> reachable_free_bays;  ///< confirmed clear, in preference order
};

/// Cycles in the wait-for graph; each starts at its smallest name and the list is sorted.
/// A cycle alone is a diagnostic, not proof of deadlock.
std::vector<std::vector<std::string>> findWaitCycles(const std::vector<AgentState>& agents);

struct DeadlockConfig {
  double stale_after = 2.0;       ///< telemetry older than this is not trusted
  double no_progress_for = 15.0;  ///< the cycle must persist this long without progress
  double ack_timeout = 5.0;       ///< a cancellation must be acknowledged within this time
};

enum class DeadlockPhase {
  kClear,          ///< no cycle
  kSuspected,      ///< a cycle exists but has not persisted long enough
  kAwaitingAck,    ///< yield chosen; its navigation goal must be cancelled first
  kYielding,       ///< cancellation confirmed; the yielder may move to the bay
  kReplan,         ///< yielder parked; every member needs a fresh plan
  kStopped,        ///< state uncertain or no safe yield: nobody moves
};
const char* toString(DeadlockPhase phase);

struct DeadlockDecision {
  DeadlockPhase phase = DeadlockPhase::kClear;
  std::vector<std::string> cycle;
  std::string yielder;
  std::string bay;
  std::string reason;
};

/// Drives detect -> persist -> cancel -> ack -> yield -> replan for one cycle at a time.
class DeadlockResolver {
 public:
  explicit DeadlockResolver(DeadlockConfig config = {}) : config_(config) {}
  DeadlockDecision update(const std::vector<AgentState>& agents, double now);
  void onCancelAcknowledged(const std::string& agent, double now);
  void onYielderParked(const std::string& agent);
  void onReplanned();  ///< the caller installed new plans; return to monitoring
  const DeadlockDecision& decision() const { return decision_; }

 private:
  DeadlockDecision stop(std::string reason);
  DeadlockConfig config_;
  DeadlockDecision decision_;
  double cycle_since_ = 0.0;
  double cancel_sent_ = 0.0;
};

}  // namespace fleet_core
