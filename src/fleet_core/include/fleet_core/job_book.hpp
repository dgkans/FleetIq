// Life cycle of transport jobs: release, offer, pickup, deadline, cancellation and reassignment.
// Times are seconds on the caller's clock. No ROS dependency.
#pragma once
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace fleet_core {

struct JobSpec {
  std::string id, pickup, dropoff;
  std::string robot;      ///< only this robot may serve it; empty = any
  double release = 0.0;
  double deadline = 0.0;  ///< 0 = none. Must be collected by then; a later delivery counts as late
  bool operator==(const JobSpec& o) const {
    return id == o.id && pickup == o.pickup && dropoff == o.dropoff && robot == o.robot &&
           release == o.release && deadline == o.deadline;
  }
};

enum class JobState { kPending, kOffered, kActive, kCancelling, kDone, kFailed, kExpired, kCancelled };
enum class AddResult { kAdded, kDuplicate, kConflict };
const char* toString(JobState state);

class JobBook {
 public:
  struct Entry {
    JobSpec spec;
    JobState state = JobState::kPending;
    std::string owner;
    bool collected = false, released = false, late = false;
    bool cancel_wanted = false;  ///< asked for by a caller, as opposed to an expired deadline
    double offered_at = 0.0;
  };
  struct Event {
    std::string type, robot, id, detail;
  };

  /// Repeating an identical submission changes nothing; reusing an id for other work is refused.
  AddResult add(const JobSpec& spec);

  /// Apply deadlines and close jobs nobody can serve any more. Call before `open`.
  void tick(double now, const std::vector<std::string>& robots);
  /// Released jobs waiting for a robot, in submission order.
  std::vector<std::size_t> open(double now);

  void offer(std::size_t job, const std::string& robot, double now);
  void answer(const std::string& id, const std::string& robot, bool accepted);
  /// Offers without an answer after `patience`. Repeat them to the SAME robot: it may have accepted.
  std::vector<std::size_t> unanswered(double now, double patience);

  /// False once the load is on board, or if the job is unknown or already over.
  bool requestCancel(const std::string& id);
  /// Robots that must be asked (again) to give a job back.
  std::vector<std::pair<std::string, std::string>> cancelsToSend() const;

  /// "accepted", "picked_up", "completed", "failed" or "cancelled", as confirmed by the robot.
  /// Only the owner's own confirmation can free an uncollected job for another robot.
  void agentEvent(const std::string& type, const std::string& robot, const std::string& id, double now);

  bool finished() const;
  bool down(const std::string& robot) const { return down_.count(robot) != 0; }
  const std::vector<Entry>& jobs() const { return jobs_; }
  std::vector<Event> takeEvents() { return std::exchange(events_, {}); }

 private:
  static bool over(const Entry& e) { return e.state >= JobState::kDone; }
  Entry* find(const std::string& id);
  void close(Entry& e, JobState state, const std::string& detail = {});

  std::vector<Entry> jobs_;
  std::set<std::string> down_;
  std::vector<Event> events_;
};

}  // namespace fleet_core
