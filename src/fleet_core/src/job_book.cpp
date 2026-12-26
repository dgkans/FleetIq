#include "fleet_core/job_book.hpp"

#include <algorithm>

namespace fleet_core {

const char* toString(JobState s) {
  switch (s) {
    case JobState::kPending: return "pending";
    case JobState::kOffered: return "offered";
    case JobState::kActive: return "active";
    case JobState::kCancelling: return "cancelling";
    case JobState::kDone: return "done";
    case JobState::kFailed: return "job_failed";
    case JobState::kExpired: return "expired";
    case JobState::kCancelled: return "job_cancelled";
  }
  return "?";
}

JobBook::Entry* JobBook::find(const std::string& id) {
  for (auto& e : jobs_)
    if (e.spec.id == id) return &e;
  return nullptr;
}

void JobBook::close(Entry& e, JobState state, const std::string& detail) {
  e.state = state;
  events_.push_back({toString(state), e.owner, e.spec.id, detail});
}

AddResult JobBook::add(const JobSpec& spec) {
  if (spec.id.empty()) return AddResult::kConflict;
  if (const Entry* e = find(spec.id))
    return e->spec == spec ? AddResult::kDuplicate : AddResult::kConflict;
  Entry e;
  e.spec = spec;
  jobs_.push_back(e);
  return AddResult::kAdded;
}

void JobBook::tick(double now, const std::vector<std::string>& robots) {
  const bool all_down = std::all_of(robots.begin(), robots.end(),
                                    [this](const std::string& r) { return down(r); });
  for (auto& e : jobs_) {
    const bool overdue = e.spec.deadline > 0 && now > e.spec.deadline;
    if (e.state == JobState::kPending) {
      if (overdue) close(e, JobState::kExpired, "not collected by its deadline");
      else if (all_down || (!e.spec.robot.empty() && down(e.spec.robot)))
        close(e, JobState::kFailed, "no robot left to serve it");
    } else if (e.state == JobState::kActive && !e.collected && overdue) {
      e.state = JobState::kCancelling;
      events_.push_back({"recall", e.owner, e.spec.id, "deadline passed before pickup"});
    }
  }
}

std::vector<std::size_t> JobBook::open(double now) {
  std::vector<std::size_t> out;
  for (std::size_t i = 0; i < jobs_.size(); ++i) {
    Entry& e = jobs_[i];
    if (e.state != JobState::kPending || now < e.spec.release) continue;
    if (!e.released) events_.push_back({"job_released", "", e.spec.id, ""});
    e.released = true;
    out.push_back(i);
  }
  return out;
}

void JobBook::offer(std::size_t job, const std::string& robot, double now) {
  Entry& e = jobs_.at(job);
  if (e.state != JobState::kPending && !(e.state == JobState::kOffered && e.owner == robot)) return;
  e.state = JobState::kOffered;
  e.owner = robot;
  e.offered_at = now;
}

void JobBook::answer(const std::string& id, const std::string& robot, bool accepted) {
  Entry* e = find(id);
  if (!e || e->state != JobState::kOffered || e->owner != robot) return;
  if (accepted) {
    e->state = e->cancel_wanted ? JobState::kCancelling : JobState::kActive;
    events_.push_back({"assigned", robot, id, ""});
  } else {
    e->state = JobState::kPending;
    e->owner.clear();
    if (e->cancel_wanted) close(*e, JobState::kCancelled);
  }
}

std::vector<std::size_t> JobBook::unanswered(double now, double patience) {
  std::vector<std::size_t> out;
  for (std::size_t i = 0; i < jobs_.size(); ++i)
    if (jobs_[i].state == JobState::kOffered && now - jobs_[i].offered_at > patience) out.push_back(i);
  return out;
}

bool JobBook::requestCancel(const std::string& id) {
  Entry* e = find(id);
  if (!e || e->collected) return false;
  if (over(*e)) return e->state == JobState::kCancelled;
  e->cancel_wanted = true;
  if (e->state == JobState::kPending) close(*e, JobState::kCancelled);
  else if (e->state == JobState::kActive) e->state = JobState::kCancelling;
  return true;  // an offered job is cancelled as soon as the robot has answered
}

std::vector<std::pair<std::string, std::string>> JobBook::cancelsToSend() const {
  std::vector<std::pair<std::string, std::string>> out;
  for (const auto& e : jobs_)
    if (e.state == JobState::kCancelling) out.push_back({e.owner, e.spec.id});
  return out;
}

void JobBook::agentEvent(const std::string& type, const std::string& robot, const std::string& id,
                         double now) {
  if (type == "failed") down_.insert(robot);  // a failed robot stays out until it is restarted
  Entry* e = find(id);
  if (!e || over(*e) || e->state == JobState::kPending || e->owner != robot) return;
  if (e->state == JobState::kOffered) answer(id, robot, true);  // the event overtook the reply
  if (type == "picked_up") {
    e->collected = true;
    if (e->state == JobState::kCancelling) {
      e->state = JobState::kActive;
      events_.push_back({"cancel_too_late", robot, id, "already collected"});
    }
  } else if (type == "completed") {
    e->late = e->spec.deadline > 0 && now > e->spec.deadline;
    close(*e, JobState::kDone, e->late ? "late" : "");
  } else if (type == "cancelled") {
    close(*e, e->cancel_wanted ? JobState::kCancelled : JobState::kExpired, "returned by its robot");
  } else if (type == "failed") {
    if (e->collected) return close(*e, JobState::kFailed, "robot failed with the load on board");
    if (e->state == JobState::kCancelling)
      return close(*e, e->cancel_wanted ? JobState::kCancelled : JobState::kExpired, "robot failed");
    events_.push_back({"requeued", robot, id, "robot failed before pickup"});
    e->state = JobState::kPending;
    e->owner.clear();
  }
}

bool JobBook::finished() const { return std::all_of(jobs_.begin(), jobs_.end(), over); }

}  // namespace fleet_core
