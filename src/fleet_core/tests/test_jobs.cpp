#include <gtest/gtest.h>

#include <algorithm>

#include "fleet_core/dispatch_sim.hpp"
#include "fleet_core/job_book.hpp"

using namespace fleet_core;

namespace {
const std::vector<std::string> kRobots{"r1", "r2"};
JobSpec spec(const std::string& id, double release = 0, double deadline = 0, const std::string& robot = "") {
  return {id, "A", "B", robot, release, deadline};
}
bool has(const std::vector<JobBook::Event>& events, const std::string& type) {
  return std::any_of(events.begin(), events.end(), [&](const auto& e) { return e.type == type; });
}
/// A book with job "j" already accepted by r1.
JobBook active(double deadline = 0, const std::string& robot = "") {
  JobBook b;
  b.add(spec("j", 0, deadline, robot));
  b.offer(b.open(0).at(0), "r1", 0);
  b.answer("j", "r1", true);
  return b;
}
}  // namespace

TEST(JobBook, SubmissionIsIdempotentAndIdsAreNotReused) {
  JobBook b;
  EXPECT_EQ(b.add(spec("j")), AddResult::kAdded);
  EXPECT_EQ(b.add(spec("j")), AddResult::kDuplicate);
  EXPECT_EQ(b.add(spec("j", 5)), AddResult::kConflict);
  EXPECT_EQ(b.add(spec("")), AddResult::kConflict);
  EXPECT_EQ(b.jobs().size(), 1u);
}

TEST(JobBook, NothingIsOpenBeforeItsRelease) {
  JobBook b;
  b.add(spec("j", 10));
  EXPECT_TRUE(b.open(9.9).empty());
  EXPECT_EQ(b.open(10).size(), 1u);
}

TEST(JobBook, AFailedOwnerFreesAnUncollectedJob) {
  JobBook b = active();
  b.agentEvent("failed", "r1", "j", 5);
  EXPECT_TRUE(b.down("r1"));
  EXPECT_EQ(b.jobs()[0].state, JobState::kPending);
  b.tick(5, kRobots);
  b.offer(b.open(5).at(0), "r2", 5);
  b.answer("j", "r2", true);
  b.agentEvent("completed", "r1", "j", 6);  // late message from the old owner
  EXPECT_EQ(b.jobs()[0].state, JobState::kActive);
  b.agentEvent("completed", "r2", "j", 9);
  EXPECT_EQ(b.jobs()[0].state, JobState::kDone);
}

TEST(JobBook, SilenceNeverReassigns) {
  JobBook b = active();
  b.tick(1e6, kRobots);
  EXPECT_TRUE(b.open(1e6).empty());
  EXPECT_EQ(b.jobs()[0].owner, "r1");
}

TEST(JobBook, ACollectedJobIsNeverReassigned) {
  JobBook b = active();
  b.agentEvent("picked_up", "r1", "j", 3);
  EXPECT_FALSE(b.requestCancel("j"));
  b.agentEvent("failed", "r1", "j", 5);
  EXPECT_EQ(b.jobs()[0].state, JobState::kFailed);
  EXPECT_TRUE(b.finished());
}

TEST(JobBook, DeadlineBeforePickupRecallsTheJob) {
  JobBook b = active(20);
  b.tick(20, kRobots);
  EXPECT_TRUE(b.cancelsToSend().empty());
  b.tick(20.1, kRobots);
  ASSERT_EQ(b.cancelsToSend().size(), 1u);
  EXPECT_FALSE(b.finished()) << "expired only once the robot confirms";
  b.agentEvent("cancelled", "r1", "j", 21);
  EXPECT_EQ(b.jobs()[0].state, JobState::kExpired);
}

TEST(JobBook, PickupThatRacesARecallWins) {
  JobBook b = active(20);
  b.tick(21, kRobots);
  b.agentEvent("picked_up", "r1", "j", 21);
  EXPECT_TRUE(b.cancelsToSend().empty());
  b.agentEvent("completed", "r1", "j", 40);
  EXPECT_EQ(b.jobs()[0].state, JobState::kDone);
  EXPECT_TRUE(b.jobs()[0].late);
}

TEST(JobBook, PendingJobExpiresOrFailsWithoutRobots) {
  JobBook b;
  b.add(spec("late", 0, 10));
  b.add(spec("mine", 0, 0, "r1"));
  b.add(spec("any"));
  b.agentEvent("failed", "r1", "other", 1);
  b.tick(11, kRobots);
  EXPECT_EQ(b.jobs()[0].state, JobState::kExpired);
  EXPECT_EQ(b.jobs()[1].state, JobState::kFailed);
  EXPECT_EQ(b.jobs()[2].state, JobState::kPending);
  b.agentEvent("failed", "r2", "other", 12);
  b.tick(12, kRobots);
  EXPECT_TRUE(b.finished());
}

TEST(JobBook, ALostReplyIsRepeatedToTheSameRobotOnly) {
  JobBook b;
  b.add(spec("j"));
  b.offer(b.open(0).at(0), "r1", 0);
  EXPECT_TRUE(b.unanswered(1, 2).empty());
  ASSERT_EQ(b.unanswered(3, 2).size(), 1u);
  b.offer(0, "r2", 3);
  EXPECT_EQ(b.jobs()[0].owner, "r1") << "r1 may have accepted";
  b.agentEvent("completed", "r1", "j", 9);  // the reply never came, the work was done
  EXPECT_EQ(b.jobs()[0].state, JobState::kDone);
}

TEST(JobBook, CancelWhileOfferedWaitsForTheAnswer) {
  for (bool accepted : {true, false}) {
    JobBook b;
    b.add(spec("j"));
    b.offer(b.open(0).at(0), "r1", 0);
    EXPECT_TRUE(b.requestCancel("j"));
    b.answer("j", "r1", accepted);
    EXPECT_EQ(b.cancelsToSend().size(), accepted ? 1u : 0u);
    b.agentEvent("cancelled", "r1", "j", 2);
    EXPECT_EQ(b.jobs()[0].state, JobState::kCancelled);
    EXPECT_TRUE(has(b.takeEvents(), "job_cancelled"));
  }
}

namespace {
/// a - b - c - d on a line, 1 m apart.
Graph line() {
  Graph g;
  for (int i = 0; i < 4; ++i) g.addVertex({std::string(1, static_cast<char>('a' + i)), double(i), 0, false, 1});
  for (int i = 0; i < 3; ++i) g.addEdge(i, i + 1);
  return g;
}
}  // namespace

TEST(DispatchSim, HandComputedRun) {
  // One robot at a: job 1 b->c takes 2 s, job 2 (released at 1 s) d->c starts at 2 s and takes 2 s.
  const auto r = simulateDispatch(line(), {{"r", 0}}, {{"1", 1, 2}, {"2", 3, 2}}, {0, 1}, 1000, 100, assignGreedy);
  EXPECT_EQ(r.completed_at, (std::vector<double>{2, 4}));
  EXPECT_DOUBLE_EQ(r.driven_mm, 4000);
  EXPECT_DOUBLE_EQ(r.empty_mm, 2000);
}

TEST(DispatchSim, HorizonCutsUnfinishedWork) {
  const auto r = simulateDispatch(line(), {{"r", 0}}, {{"1", 2, 3}}, {0}, 1000, 2.5, assignHungarian);
  EXPECT_LT(r.completed_at[0], 0);
  EXPECT_DOUBLE_EQ(r.driven_mm, 2500);
  EXPECT_DOUBLE_EQ(r.empty_mm, 2000);
}
