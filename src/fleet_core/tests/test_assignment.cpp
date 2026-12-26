#include <gtest/gtest.h>

#include <random>
#include <sstream>

#include "fleet_core/assignment.hpp"

using namespace fleet_core;

TEST(Assignment, HungarianBeatsOrderedGreedy) {
  const CostMatrix cost{{1, 2}, {1, 100}};
  EXPECT_EQ(assignGreedy(cost).cost, 101);
  const auto best = assignHungarian(cost);
  EXPECT_EQ(best.cost, 3);
  EXPECT_EQ(best.job_of_robot, (std::vector<int>{1, 0}));
}

TEST(Assignment, EmptyAndFullyForbiddenBatches) {
  EXPECT_EQ(assignHungarian({}).matched, 0);
  EXPECT_EQ(assignHungarian({{}, {}}).job_of_robot, (std::vector<int>{-1, -1}));
  const CostMatrix none{{kUnreachable}, {kUnreachable}};
  EXPECT_EQ(assignHungarian(none).matched, 0);
  EXPECT_EQ(assignGreedy(none).matched, 0);
  EXPECT_THROW(assignHungarian({{1, 2}, {1}}), InvalidInput);
  EXPECT_THROW(assignHungarian({{-1}}), InvalidInput);
}

TEST(Assignment, PrefersMoreMatchesOverLowerCost) {
  // Greedy takes the shared job first and strands robot 1.
  const CostMatrix cost{{1, 50}, {1, kUnreachable}};
  EXPECT_EQ(assignGreedy(cost).matched, 1);
  EXPECT_EQ(assignHungarian(cost).matched, 2);
  EXPECT_EQ(assignHungarian(cost).cost, 51);
}

TEST(Assignment, TiesAreStable) {
  const CostMatrix cost{{5, 5, 5}, {5, 5, 5}};
  EXPECT_EQ(assignGreedy(cost).job_of_robot, (std::vector<int>{0, 1}));
  EXPECT_EQ(assignHungarian(cost).job_of_robot, assignHungarian(cost).job_of_robot);
  EXPECT_EQ(assignHungarian(cost).cost, 10);
}

TEST(Assignment, MatchesBruteForceOnRandomRectangles) {
  std::mt19937 rng(11);
  for (int trial = 0; trial < 500; ++trial) {
    const std::size_t rows = 1 + rng() % 5, cols = 1 + rng() % 5;
    CostMatrix cost(rows, std::vector<std::int64_t>(cols));
    for (auto& row : cost)
      for (auto& c : row) c = rng() % 4 == 0 ? kUnreachable : static_cast<std::int64_t>(rng() % 12);
    const auto fast = assignHungarian(cost), exact = assignBruteForce(cost);
    ASSERT_EQ(fast.matched, exact.matched) << "trial " << trial;
    ASSERT_EQ(fast.cost, exact.cost) << "trial " << trial;
    ASSERT_LE(assignGreedy(cost).matched, exact.matched);
  }
}

TEST(Assignment, CostIsApproachPlusServiceAndRespectsWalls) {
  std::istringstream text(
      "fleetiq-instance 1\ngrid 4 2 0.5\n..#.\n..#.\nrobot r1 0,0\nrobot r2 3,0\n"
      "job j1 1,0 1,1\njob j2 0,1 3,1\n");
  const auto in = parseInstance(text);
  const auto hops = buildCostMatrix(in.graph, in.robots, in.jobs);
  EXPECT_EQ(hops[0][0], 2);
  EXPECT_EQ(hops[0][1], kUnreachable);  // drop-off behind the wall
  EXPECT_EQ(hops[1][0], kUnreachable);  // pickup behind the wall
  EXPECT_EQ(buildCostMatrix(in.graph, in.robots, in.jobs, CostUnit::kMillimetres)[0][0], 1000);
}
