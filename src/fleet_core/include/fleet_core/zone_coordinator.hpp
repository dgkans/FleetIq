// Single authority for one exclusive aisle. ROS-free; every time is a caller-supplied second.
//
// Safety rule: the zone becomes free only when the holder has given the grant up AND a later,
// fresh heartbeat shows its full footprint outside. No timer ever frees the zone. This is
// simulation software and is not safety certified.
#pragma once
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "fleet_core/zone_geometry.hpp"

namespace fleet_core {

enum class RobotPhase {
  kIdle, kApproaching, kWaiting, kGranted, kTraversing, kClearing, kComplete, kFailed, kBlocked
};
const char* toString(RobotPhase phase);

struct ZoneConfig {
  double heartbeat_timeout = 1.0;   ///< evidence older than this is stale
  double entry_timeout = 30.0;      ///< granted but not inside for this long: report blocked
  double traverse_timeout = 60.0;   ///< inside for this long: report blocked
  double clock_tolerance = 0.1;     ///< heartbeats stamped further in the future are rejected
  std::uint64_t first_generation = 1;  ///< must exceed every generation used before a restart
};

enum class Reply { kQueued, kGranted, kAlreadyComplete, kRejected, kAccepted };

struct ZoneEvent {
  double time = 0.0;
  std::string type;
  std::string robot;
  std::string request_id;
  std::uint64_t generation = 0;
  std::string detail;
};

class ZoneCoordinator {
 public:
  /// Starts blocked: every registered robot must first report itself outside.
  ZoneCoordinator(std::vector<std::string> robots, ZoneConfig config, double now);

  void approach(const std::string& robot, double now);
  /// Idempotent per request id. `deadline` <= 0 means none; it applies only while queued.
  Reply request(const std::string& robot, const std::string& request_id, double now,
                double deadline = 0.0);
  /// `stamp` is when the pose was measured, not when the message arrived.
  void heartbeat(const std::string& robot, Occupancy occupancy, double stamp, double now);
  /// The holder promises not to (re-)enter under this generation. Frees nothing by itself.
  Reply release(const std::string& robot, const std::string& request_id, std::uint64_t generation,
                double now);
  /// Queued: removed at once. Holding: treated like a release, so exit evidence is still needed.
  Reply cancel(const std::string& robot, const std::string& request_id, double now);
  /// Documented manual recovery for a blocked zone after a human confirmed it is empty.
  bool operatorClear(const std::string& operator_name, double now);

  /// Applies timeouts, frees the zone when justified, and issues at most one grant.
  void tick(double now);

  /// The check a robot must pass immediately before crossing the entry line.
  bool mayEnter(const std::string& robot, std::uint64_t generation, double now) const;

  std::string holder() const { return holder_; }
  const std::string& holderRequest() const { return holder_request_; }
  std::uint64_t generation() const { return holder_.empty() ? 0 : generation_; }
  bool blocked() const { return !block_reason_.empty(); }
  const std::string& blockReason() const { return block_reason_; }
  std::vector<std::string> queue() const;
  RobotPhase phase(const std::string& robot) const { return robots_.at(robot).phase; }
  const std::vector<ZoneEvent>& events() const { return events_; }

 private:
  struct RobotState {
    RobotPhase phase = RobotPhase::kIdle;
    Occupancy occupancy = Occupancy::kUncertain;
    double stamp = -1e300;
    std::string last_finished_request;
  };
  struct Request {
    std::string robot;
    std::string id;
    double time = 0.0;
    double deadline = 0.0;
  };
  bool fresh(const RobotState& r, double now) const;
  void log(double now, const std::string& type, const std::string& robot = {},
           const std::string& id = {}, const std::string& detail = {});
  void setBlocked(const std::string& reason, double now);
  void clearHolder(RobotPhase phase, double now, const std::string& why);

  ZoneConfig config_;
  std::map<std::string, RobotState> robots_;
  std::vector<Request> queue_;  ///< ordered by (time, robot)
  std::string holder_;
  std::string holder_request_;
  std::uint64_t generation_ = 0;
  std::uint64_t next_generation_ = 1;
  double granted_at_ = 0.0;
  double entered_at_ = 0.0;
  bool entered_ = false;
  bool relinquished_ = false;
  bool cancelled_ = false;
  double relinquished_at_ = 0.0;
  bool needs_vacancy_proof_ = true;  ///< after a restart, no grant until everyone is seen outside
  double started_at_ = 0.0;
  std::string block_reason_;
  std::vector<ZoneEvent> events_;
};

}  // namespace fleet_core
