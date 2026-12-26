#include <gtest/gtest.h>

#include <map>
#include <random>
#include <set>

#include "fleet_core/schedule.hpp"

using namespace fleet_core;

namespace {
// Two halves joined by one aisle vertex, like the warehouse.
Graph warehouse() {
  Graph g;
  const char* names[] = {"W1", "W2", "wh", "wg", "Z", "eg", "eh", "E1", "E2", "we", "ee"};
  for (const char* n : names) g.addVertex({n, 0, 0, false, 1});
  const char* edges[][2] = {{"W1", "wh"}, {"wh", "wg"}, {"W1", "we"}, {"W2", "we"}, {"we", "wg"},
                            {"wg", "Z"}, {"Z", "eg"}, {"eg", "eh"}, {"eg", "ee"}, {"ee", "E1"},
                            {"ee", "E2"}, {"eh", "E2"}};
  for (auto& e : edges) g.addEdge(e[0], e[1]);
  return g;
}
std::vector<Agent> swapAgents(const Graph& g) {
  return {{"r1", g.find("W1"), g.find("E2")}, {"r2", g.find("E2"), g.find("W1")}};
}
ScheduleConfig quick() {
  ScheduleConfig c;
  c.tick_seconds = 2.0;
  c.late_after = 6.0;
  return c;
}

/// A robot that obeys LegGate and moves with random speed.
struct SimRobot {
  LegGate gate;
  LegCommand leg;
  VertexId at = 0;
  double entered_at = 1e18, done_at = 1e18;
  bool moving = false;
  std::set<VertexId> occupies(VertexId zone) const {
    if (!moving) return {at};
    std::set<VertexId> s{leg.from, leg.to};
    if (leg.cross) s.insert(zone);
    return s;
  }
};
struct Wire { double due; bool reply; LegCommand command; LegState state; std::uint64_t version; };
}  // namespace

TEST(LegGate, RefusesStaleAndSupersededCommands) {
  LegGate gate;
  EXPECT_TRUE(gate.execute(1, 1).fresh);
  EXPECT_FALSE(gate.execute(1, 1).fresh);  // repeat
  EXPECT_EQ(gate.execute(1, 2).state, LegState::kRejected);  // still busy
  gate.update(LegState::kDone);
  EXPECT_EQ(gate.execute(1, 1).state, LegState::kDone);
  EXPECT_EQ(gate.hold(2, 2), LegState::kHeld);  // leg 2 is withdrawn before it arrives
  EXPECT_FALSE(gate.execute(1, 2).fresh);       // its late copy must not start
  EXPECT_EQ(gate.execute(1, 3).state, LegState::kRejected);  // old version
  EXPECT_TRUE(gate.execute(2, 3).fresh);
  EXPECT_EQ(gate.hold(2, 3), LegState::kRunning);  // the robot decides when it has stopped
}

TEST(Schedule, OrdersTheAisleAndFinishes) {
  const Graph g = warehouse();
  ScheduleExecutor ex(g, g.find("Z"), swapAgents(g), quick());
  ASSERT_TRUE(ex.begin(0));
  EXPECT_TRUE(ex.plan().optimal);
  double now = 0;
  for (; now < 200 && ex.phase() != ScheduleExecutor::Phase::kFinished; now += 1)
    for (const auto& c : ex.poll(now)) ex.onReply(c.robot, c.seq, LegState::kDone, c.version, now);
  EXPECT_EQ(ex.phase(), ScheduleExecutor::Phase::kFinished);
  EXPECT_EQ(ex.replans(), 0);
  EXPECT_EQ(ex.confirmed(0), g.find("E2"));
  EXPECT_EQ(ex.confirmed(1), g.find("W1"));
}

TEST(Schedule, DelayInsideHoldsOthersAndKeepsTheAisle) {
  const Graph g = warehouse();
  ScheduleExecutor ex(g, g.find("Z"), swapAgents(g), quick());
  ASSERT_TRUE(ex.begin(0));
  int inside = -1;
  std::set<std::uint64_t> versions;
  for (double now = 0; now < 60; now += 0.5) {
    for (const auto& c : ex.poll(now)) {
      versions.insert(c.version);
      if (c.cross && inside < 0) inside = c.robot;
      if (inside >= 0) ASSERT_TRUE(!c.cross || c.robot == inside) << "aisle given away at " << now;
      ex.onReply(c.robot, c.seq, c.robot == inside ? LegState::kInside : LegState::kDone, c.version, now);
    }
  }
  ASSERT_GE(inside, 0);
  EXPECT_EQ(ex.replans(), 3);  // bounded
  EXPECT_EQ(ex.version(), 4u);
  for (double now = 60; now < 200; now += 0.5)
    for (const auto& c : ex.poll(now)) ex.onReply(c.robot, c.seq, LegState::kDone, c.version, now);
  EXPECT_EQ(ex.phase(), ScheduleExecutor::Phase::kFinished);
}

TEST(Schedule, WaitsForUnconfirmedRobotsBeforeReplanning) {
  const Graph g = warehouse();
  ScheduleExecutor ex(g, g.find("Z"), swapAgents(g), quick());
  ex.begin(0);
  for (const auto& c : ex.poll(1)) ex.onReply(c.robot, c.seq, LegState::kDone, c.version, 1);
  ex.poll(2);
  for (double now = 2; now < 100; now += 1)  // both robots stay silent
    for (const auto& c : ex.poll(now)) ex.onReply(c.robot, c.seq, LegState::kRunning, c.version, now);
  EXPECT_EQ(ex.phase(), ScheduleExecutor::Phase::kSettling);
  EXPECT_EQ(ex.version(), 1u);  // acknowledged, but nobody has a confirmed position
}

// Regression: found in Gazebo. An idle robot never heard about version 2 and accepted a version 1
// command that arrived late.
TEST(Schedule, IdleRobotsRefuseTheOldVersionBeforeANewPlanExists) {
  const Graph g = warehouse();
  ScheduleExecutor ex(g, g.find("Z"), swapAgents(g), quick());
  ex.begin(0);
  std::vector<LegGate> gates(2);
  int inside = -1;
  for (double now = 0; now < 60 && ex.version() < 2; now += 0.5)
    for (const auto& c : ex.poll(now)) {
      LegGate& gate = gates[static_cast<std::size_t>(c.robot)];
      if (c.hold) {
        gate.hold(c.version, c.seq);
      } else if (gate.execute(c.version, c.seq).fresh) {
        if (c.cross) inside = c.robot;
        gate.update(c.cross ? LegState::kInside : LegState::kDone);
      }
      ex.onReply(c.robot, c.seq, gate.state(), gate.version(), now);
    }
  ASSERT_EQ(ex.version(), 2u);
  ASSERT_GE(inside, 0);
  for (LegGate& gate : gates) EXPECT_EQ(gate.execute(1, 99).state, LegState::kRejected);
}

TEST(Schedule, FailuresAndBadInputAreReported) {
  const Graph g = warehouse();
  EXPECT_THROW(ScheduleExecutor(g, g.find("Z"), {{"r", g.find("Z"), g.find("E1")}}, quick()), InvalidInput);
  ScheduleExecutor ex(g, g.find("Z"), swapAgents(g), quick());
  ex.begin(0);
  const auto c = ex.poll(0).front();
  ex.onReply(c.robot, c.seq, LegState::kFailed, c.version, 1);
  EXPECT_EQ(ex.phase(), ScheduleExecutor::Phase::kFailed);
  EXPECT_TRUE(ex.poll(2).empty());
}

// Commands and replies are lost, duplicated, delayed and reordered; robots stall at random.
TEST(ScheduleFuzz, NoVertexIsEverSharedAndEveryRunEnds) {
  const Graph g = warehouse();
  const VertexId zone = g.find("Z");
  int replanned = 0, held = 0, stale = 0;
  for (unsigned seed = 0; seed < 300; ++seed) {
    std::mt19937 rng(seed);
    auto agents = swapAgents(g);
    if (seed % 3 == 0) agents.push_back({"r3", g.find("W2"), g.find("E1")});
    ScheduleConfig config = quick();
    config.prioritized = seed % 5 == 0 && agents.size() == 2;
    ScheduleExecutor ex(g, zone, agents, config);
    if (!ex.begin(0)) {
      ASSERT_TRUE(config.prioritized);
      continue;
    }
    std::vector<SimRobot> robots(agents.size());
    for (std::size_t i = 0; i < robots.size(); ++i) robots[i].at = agents[i].start;
    std::vector<Wire> wire;
    double now = 0;
    for (int k = 0; k < 12000 && ex.phase() != ScheduleExecutor::Phase::kFinished; ++k) {
      now = k * 0.1;
      if (k % 5 == 0)
        for (const auto& c : ex.poll(now))
          for (int copies = static_cast<int>(rng() % 3); copies-- > 0;)
            wire.push_back({now + 0.1 * (rng() % 40), false, c, LegState::kRejected, 0});
      for (std::size_t w = 0; w < wire.size();) {
        if (wire[w].due > now) { ++w; continue; }
        const Wire m = wire[w];
        wire.erase(wire.begin() + static_cast<std::ptrdiff_t>(w));
        if (m.reply) { ex.onReply(m.command.robot, m.command.seq, m.state, m.version, now); continue; }
        SimRobot& r = robots[static_cast<std::size_t>(m.command.robot)];
        LegState answer;
        if (m.command.hold) {
          answer = r.gate.hold(m.command.version, m.command.seq);
          if (answer == LegState::kRunning && r.leg.cross && now < r.entered_at) {
            r.moving = false;  // stopped before the entry line and went back
            r.gate.update(answer = LegState::kHeld);
          }
          held += answer == LegState::kHeld;
        } else {
          const auto a = r.gate.execute(m.command.version, m.command.seq);
          answer = a.state;
          stale += answer == LegState::kRejected;
          if (a.fresh) {
            ASSERT_EQ(r.at, m.command.from);
            r.leg = m.command;
            r.moving = true;
            r.entered_at = now + 1;
            r.done_at = now + 2 + 0.1 * (rng() % 20) + (rng() % 6 == 0 ? 15 : 0);
          }
        }
        if (rng() % 4) wire.push_back({now + 0.1 * (rng() % 40), true, m.command, answer, r.gate.version()});
      }
      for (SimRobot& r : robots) {
        if (!r.moving) continue;
        if (now >= r.done_at) {
          r.moving = false;
          r.at = r.leg.to;
          r.gate.update(LegState::kDone);
        } else if (r.leg.cross && now >= r.entered_at) {
          r.gate.update(LegState::kInside);
        }
      }
      std::set<VertexId> all;
      std::size_t total = 0;
      for (const SimRobot& r : robots) {
        const auto mine = r.occupies(zone);
        total += mine.size();
        all.insert(mine.begin(), mine.end());
      }
      ASSERT_EQ(all.size(), total) << "shared vertex, seed " << seed << " t=" << now;
    }
    ASSERT_EQ(ex.phase(), ScheduleExecutor::Phase::kFinished) << "seed " << seed;
    replanned += ex.replans() > 0;
  }
  std::cout << "replanned runs " << replanned << ", held answers " << held << ", stale commands refused "
            << stale << "\n";
  EXPECT_GT(replanned, 50);
  EXPECT_GT(held, 10);
  EXPECT_GT(stale, 10);
}
