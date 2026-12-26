#include <gtest/gtest.h>

#include "fleet_core/deadlock.hpp"

using namespace fleet_core;

namespace {
AgentState agent(const std::string& name, const std::string& holds, const std::string& waits,
                 double now, std::vector<std::string> bays = {}) {
  AgentState a;
  a.name = name;
  if (!holds.empty()) a.holds = {holds};
  if (!waits.empty()) a.waits_for = waits;
  a.last_update = now;
  a.reachable_free_bays = std::move(bays);
  return a;
}
std::vector<AgentState> twoZoneCycle(double now) {
  return {agent("r1", "A", "B", now, {"bay1"}), agent("r2", "B", "A", now, {"bay2"})};
}
}  // namespace

TEST(WaitFor, OneZoneQueueIsNotACycle) {
  EXPECT_TRUE(findWaitCycles({agent("r1", "A", "", 0), agent("r2", "", "A", 0),
                              agent("r3", "", "A", 0)}).empty());
}

TEST(WaitFor, FindsTwoAndThreeZoneCyclesOnce) {
  const auto two = findWaitCycles(twoZoneCycle(0));
  ASSERT_EQ(two.size(), 1u);
  EXPECT_EQ(two[0], (std::vector<std::string>{"r1", "r2"}));
  const auto three = findWaitCycles({agent("r3", "C", "A", 0), agent("r1", "A", "B", 0),
                                     agent("r2", "B", "C", 0), agent("r4", "", "A", 0)});
  ASSERT_EQ(three.size(), 1u);
  EXPECT_EQ(three[0].front(), "r1");
  EXPECT_EQ(three[0].size(), 3u);
}

TEST(Deadlock, CompletesTheYieldProtocolInOrder) {
  DeadlockResolver resolver;
  EXPECT_EQ(resolver.update(twoZoneCycle(0), 0).phase, DeadlockPhase::kSuspected);
  EXPECT_EQ(resolver.update(twoZoneCycle(14), 14).phase, DeadlockPhase::kSuspected);
  const auto d = resolver.update(twoZoneCycle(15), 15);
  EXPECT_EQ(d.phase, DeadlockPhase::kAwaitingAck);
  EXPECT_EQ(d.yielder, "r2");
  EXPECT_EQ(d.bay, "bay2");
  resolver.onYielderParked("r2");  // out of order: ignored
  resolver.onCancelAcknowledged("r1", 16);  // wrong robot: ignored
  EXPECT_EQ(resolver.decision().phase, DeadlockPhase::kAwaitingAck);
  resolver.onCancelAcknowledged("r2", 16);
  EXPECT_EQ(resolver.update(twoZoneCycle(17), 17).phase, DeadlockPhase::kYielding);
  resolver.onYielderParked("r2");
  EXPECT_EQ(resolver.decision().phase, DeadlockPhase::kReplan);
  resolver.onReplanned();
  EXPECT_EQ(resolver.decision().phase, DeadlockPhase::kClear);
}

TEST(Deadlock, TemporaryQueueClearsWithoutIntervention) {
  DeadlockResolver resolver;
  EXPECT_EQ(resolver.update(twoZoneCycle(0), 0).phase, DeadlockPhase::kSuspected);
  EXPECT_EQ(resolver.update({agent("r1", "A", "", 10), agent("r2", "", "A", 10)}, 10).phase,
            DeadlockPhase::kClear);
  // The persistence clock restarts when the cycle comes back.
  EXPECT_EQ(resolver.update(twoZoneCycle(20), 20).phase, DeadlockPhase::kSuspected);
}

TEST(Deadlock, RecentProgressPostponesIntervention) {
  DeadlockResolver resolver;
  resolver.update(twoZoneCycle(0), 0);
  auto agents = twoZoneCycle(20);
  agents[0].last_progress = 10;
  EXPECT_EQ(resolver.update(agents, 20).phase, DeadlockPhase::kSuspected);
}

TEST(Deadlock, StaleStateMeansStop) {
  DeadlockResolver resolver;
  resolver.update(twoZoneCycle(0), 0);
  auto agents = twoZoneCycle(30);
  agents[1].last_update = 5;
  const auto d = resolver.update(agents, 30);
  EXPECT_EQ(d.phase, DeadlockPhase::kStopped);
  EXPECT_TRUE(d.yielder.empty());
}

TEST(Deadlock, MissingAckOrBayMeansStop) {
  DeadlockResolver resolver;
  resolver.update(twoZoneCycle(0), 0);
  resolver.update(twoZoneCycle(15), 15);
  EXPECT_EQ(resolver.update(twoZoneCycle(21), 21).phase, DeadlockPhase::kStopped);
  resolver.onCancelAcknowledged("r2", 22);  // late ack cannot revive the yield
  EXPECT_EQ(resolver.decision().phase, DeadlockPhase::kStopped);

  DeadlockResolver boxed;
  auto no_bays = [](double t) {
    return std::vector<AgentState>{agent("r1", "A", "B", t), agent("r2", "B", "A", t)};
  };
  boxed.update(no_bays(0), 0);
  EXPECT_EQ(boxed.update(no_bays(15), 15).phase, DeadlockPhase::kStopped);
}

TEST(Deadlock, LosingTheYielderMidwayStops) {
  DeadlockResolver resolver;
  resolver.update(twoZoneCycle(0), 0);
  resolver.update(twoZoneCycle(15), 15);
  resolver.onCancelAcknowledged("r2", 16);
  EXPECT_EQ(resolver.update(twoZoneCycle(16), 25).phase, DeadlockPhase::kStopped);
}
