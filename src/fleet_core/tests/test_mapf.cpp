#include <gtest/gtest.h>

#include <algorithm>
#include <numeric>
#include <random>
#include <sstream>

#include "fleet_core/checker.hpp"
#include "fleet_core/mapf.hpp"

using namespace fleet_core;

namespace {

Instance parse(const std::string& text) {
  std::istringstream in("fleetiq-instance 1\n" + text);
  return parseInstance(in);
}

Limits quick(int horizon = 40) {
  Limits l;
  l.horizon = horizon;
  l.wall = std::chrono::milliseconds(5000);
  return l;
}

const std::string kCrossing = "grid 3 3\n#.#\n...\n#.#\nagent r1 0,1 2,1\nagent r2 1,0 1,2\n";
const std::string kPassingBay = "grid 5 2\n.....\n##.##\nagent r1 0,0 4,0\nagent r2 4,0 0,0\n";
const std::string kCorridorSwap = "grid 3 1\n...\nagent r1 0,0 2,0\nagent r2 2,0 0,0\n";
// r1's goal is in the corridor r2 must use; r1 first means r2 can never pass.
const std::string kGoalBlocking = "grid 4 1\n....\nagent r1 0,0 1,0\nagent r2 3,0 2,0\n";
const std::string kPriorityTrap = "grid 4 2\n....\n#.##\nagent r1 1,0 2,0\nagent r2 0,0 3,0\n";

void expectValid(const Instance& in, const Result& r) {
  ASSERT_EQ(r.status, Status::kSolved) << toString(r.status) << " " << r.detail;
  const auto check = checkPlan(in, r.plan);
  EXPECT_TRUE(check.valid);
  EXPECT_EQ(check.sum_of_costs, sumOfCosts(r.plan));
  EXPECT_EQ(check.makespan, makespan(r.plan));
}

}  // namespace

TEST(Checker, FlagsVertexSwapGoalHoldAndIllegalMoves) {
  const auto in = parse(kCorridorSwap);
  EXPECT_EQ(checkPlan(in, {{0, 1, 2}, {2, 1, 0}}).conflicts.size(), 1u);
  const auto swap = checkPlan(in, {{0, 1, 2}, {2, 2, 1, 0}});
  ASSERT_FALSE(swap.conflicts.empty());
  EXPECT_EQ(swap.conflicts[0].kind, Conflict::Kind::kSwap);
  EXPECT_FALSE(checkPlan(in, {{0, 2}, {2, 1, 0}}).errors.empty());
  EXPECT_FALSE(checkPlan(in, {{0, 1}, {2, 1, 0}}).errors.empty());
  EXPECT_FALSE(checkPlan(in, {{0, 1, 2}}).errors.empty());
  EXPECT_FALSE(checkPlan(in, {{}, {2, 1, 0}}).errors.empty());
  // The parked agent is hit after its own path ended.
  const auto trap = parse(kPriorityTrap);
  const auto hold = checkPlan(trap, {{1, 2}, {0, 0, 0, 1, 2, 3}});
  ASSERT_EQ(hold.conflicts.size(), 1u);
  EXPECT_EQ(hold.conflicts[0].tick, 4);
}

TEST(Mapf, IndependentPathsRevealTheCrossing) {
  const auto in = parse(kCrossing);
  const auto r = solveIndependent(in, quick());
  ASSERT_EQ(r.status, Status::kSolved);
  EXPECT_EQ(checkPlan(in, r.plan).conflicts.size(), 1u);
}

TEST(Mapf, CrossingCostsOneWait) {
  const auto in = parse(kCrossing);
  for (const auto& r : {solvePrioritized(in, quick()), solveCbs(in, quick())}) {
    expectValid(in, r);
    EXPECT_EQ(sumOfCosts(r.plan), 5);
  }
}

TEST(Mapf, PassingBayMatchesOracle) {
  const auto in = parse(kPassingBay);
  const auto cbs = solveCbs(in, quick());
  const auto oracle = solveOracle(in, quick());
  expectValid(in, cbs);
  expectValid(in, oracle);
  EXPECT_EQ(sumOfCosts(cbs.plan), sumOfCosts(oracle.plan));
  EXPECT_TRUE(cbs.optimal);
}

TEST(Mapf, HeadOnSwapWithoutEscapeIsNeverReportedSolvedOrFalselyProven) {
  const auto in = parse(kCorridorSwap);
  EXPECT_EQ(solveOracle(in, quick()).status, Status::kInfeasible);  // finite state space: a proof
  Limits limits = quick(8);
  EXPECT_EQ(solveCbs(in, limits).status, Status::kHorizonExhausted);
  EXPECT_EQ(solvePrioritized(in, quick()).status, Status::kPriorityStuck);
}

TEST(Mapf, DisconnectedGoalIsInfeasibleEverywhere) {
  const auto in = parse("grid 3 1\n.#.\nagent r1 0,0 2,0\n");
  EXPECT_EQ(solveIndependent(in, quick()).status, Status::kInfeasible);
  EXPECT_EQ(solvePrioritized(in, quick()).status, Status::kInfeasible);
  EXPECT_EQ(solveCbs(in, quick()).status, Status::kInfeasible);
  EXPECT_EQ(solveOracle(in, quick()).status, Status::kInfeasible);
}

TEST(Mapf, FixedPriorityFailsWhereCbsSucceeds) {
  const auto in = parse(kPriorityTrap);
  // r1 parks at its goal in the corridor and r2 is sealed off.
  EXPECT_EQ(solvePrioritized(in, quick(), {0, 1}).status, Status::kPriorityStuck);
  const auto cbs = solveCbs(in, quick());
  const auto oracle = solveOracle(in, quick());
  expectValid(in, cbs);
  EXPECT_EQ(sumOfCosts(cbs.plan), sumOfCosts(oracle.plan));
  // The opposite order works, so the failure belongs to the order and not to the instance.
  expectValid(in, solvePrioritized(in, quick(), {1, 0}));
}

TEST(Mapf, AgentStartingOnItsGoalMakesWayAndReturns) {
  // Future constraint on the goal: r1 is already home but r2 has to pass through.
  const auto in = parse("grid 3 2\n...\n#.#\nagent r1 1,0 1,0\nagent r2 0,0 2,0\n");
  const auto cbs = solveCbs(in, quick());
  expectValid(in, cbs);
  EXPECT_EQ(sumOfCosts(cbs.plan), sumOfCosts(solveOracle(in, quick()).plan));
  EXPECT_GT(cbs.plan[0].size(), 1u);
}

TEST(Mapf, IndependentGoalsInCorridorNeedNoWaiting) {
  const auto in = parse(kGoalBlocking);
  const auto cbs = solveCbs(in, quick());
  expectValid(in, cbs);
  EXPECT_EQ(sumOfCosts(cbs.plan), 2);
}

TEST(Mapf, SimultaneousConflictsAtOneVertex) {
  const auto in = parse(
      "grid 3 3\n...\n...\n...\nagent r1 0,1 2,1\nagent r2 1,0 1,2\nagent r3 2,1 0,1\n");
  const auto cbs = solveCbs(in, quick());
  expectValid(in, cbs);
  EXPECT_EQ(sumOfCosts(cbs.plan), sumOfCosts(solveOracle(in, quick()).plan));
}

TEST(Mapf, LimitsProduceDistinctStatuses) {
  const auto in = parse(kPassingBay);
  EXPECT_EQ(solveCbs(in, quick(3)).status, Status::kHorizonExhausted);
  Limits nodes = quick();
  nodes.max_high_level_nodes = 1;
  EXPECT_EQ(solveCbs(in, nodes).status, Status::kNodeLimit);
  Limits wall = quick();
  wall.wall = std::chrono::milliseconds(-1);
  EXPECT_EQ(solveCbs(in, wall).status, Status::kTimedOut);
}

TEST(Mapf, RejectsBadPriorityOrder) {
  const auto in = parse(kCrossing);
  EXPECT_THROW(solvePrioritized(in, quick(), {0, 0}), InvalidInput);
  EXPECT_THROW(solvePrioritized(in, quick(), {0}), InvalidInput);
}

TEST(Mapf, RandomTinyInstancesAgreeWithOracle) {
  std::mt19937 rng(7);  // mt19937 output is specified by the standard
  int solved = 0, stuck = 0, suboptimal = 0;
  for (int trial = 0; trial < 150; ++trial) {
    std::string text = "grid 4 3\n";
    std::vector<std::string> free;
    for (int y = 0; y < 3; ++y) {
      for (int x = 0; x < 4; ++x) {
        const bool blocked = rng() % 4 == 0;
        text += blocked ? '#' : '.';
        if (!blocked) free.push_back(std::to_string(x) + "," + std::to_string(y));
      }
      text += '\n';
    }
    const std::size_t agents = 2 + rng() % 2;
    if (free.size() < agents + 1) continue;
    auto shuffled = [&] {
      auto v = free;
      for (std::size_t i = v.size(); i-- > 1;) std::swap(v[i], v[rng() % (i + 1)]);
      return v;
    };
    const auto starts = shuffled(), goals = shuffled();
    for (std::size_t i = 0; i < agents; ++i)
      text += "agent r" + std::to_string(i) + " " + starts[i] + " " + goals[i] + "\n";
    const auto in = parse(text);
    const auto oracle = solveOracle(in, quick());
    Limits limits = quick(30);
    limits.max_high_level_nodes = 3000;
    const auto cbs = solveCbs(in, limits);
    const auto pp = solvePrioritized(in, limits);
    ASSERT_NE(oracle.status, Status::kTimedOut);
    if (cbs.status == Status::kSolved) {
      ++solved;
      ASSERT_EQ(oracle.status, Status::kSolved) << text;
      expectValid(in, cbs);
      ASSERT_TRUE(cbs.optimal);
      ASSERT_EQ(sumOfCosts(cbs.plan), sumOfCosts(oracle.plan)) << text;
      // Reversing the agent list must not change the optimum.
      Instance reversed = in;
      std::reverse(reversed.agents.begin(), reversed.agents.end());
      const auto again = solveCbs(reversed, limits);
      if (again.status == Status::kSolved) {
        ASSERT_EQ(sumOfCosts(again.plan), sumOfCosts(cbs.plan));
      }
    } else if (cbs.status == Status::kInfeasible) {
      ASSERT_EQ(oracle.status, Status::kInfeasible) << text;
    }
    if (pp.status == Status::kSolved) {
      ASSERT_EQ(oracle.status, Status::kSolved) << text;
      expectValid(in, pp);
      ASSERT_GE(sumOfCosts(pp.plan), sumOfCosts(oracle.plan)) << text;
      suboptimal += sumOfCosts(pp.plan) > sumOfCosts(oracle.plan);
    } else if (oracle.status == Status::kSolved) {
      ++stuck;
    }
  }
  RecordProperty("cbs_solved", solved);
  RecordProperty("prioritized_failed_on_solvable", stuck);
  RecordProperty("prioritized_suboptimal", suboptimal);
  std::cout << "cbs solved " << solved << ", prioritized failed on " << stuck
            << " solvable, suboptimal on " << suboptimal << "\n";
  EXPECT_GT(solved, 60);
}

TEST(Mapf, RepeatedRunsAreIdentical) {
  const auto in = parse(kPassingBay);
  EXPECT_EQ(solveCbs(in, quick()).plan, solveCbs(in, quick()).plan);
  EXPECT_EQ(solvePrioritized(in, quick()).plan, solvePrioritized(in, quick()).plan);
}
