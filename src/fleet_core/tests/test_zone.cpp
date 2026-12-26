#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "fleet_core/zone_coordinator.hpp"

using namespace fleet_core;

namespace {
constexpr auto kIn = Occupancy::kInside;
constexpr auto kOut = Occupancy::kOutside;

struct Fixture : ::testing::Test {
  ZoneConfig config;
  double now = 0.0;
  ZoneCoordinator zone{{"r1", "r2", "r3"}, config, 0.0};

  /// Advance time with healthy telemetry; every robot not listed is outside.
  void step(double dt, std::map<std::string, Occupancy> where = {},
            std::vector<std::string> silent = {}) {
    now += dt;
    for (const std::string r : {"r1", "r2", "r3"}) {
      if (std::find(silent.begin(), silent.end(), r) != silent.end()) continue;
      zone.heartbeat(r, where.count(r) ? where[r] : kOut, now, now);
    }
    zone.tick(now);
  }
  int count(const std::string& type) const {
    int n = 0;
    for (const auto& e : zone.events()) n += e.type == type;
    return n;
  }
};
using Zone = Fixture;
const std::vector<Point> kBody{{0.3, 0.2}, {-0.3, 0.2}, {-0.3, -0.2}, {0.3, -0.2}};
const ZoneRect kAisle{0.0, 0.0, 4.0, 1.0};
}  // namespace

TEST(ZoneGeometry, UsesTheWholeFootprintNotTheCentre) {
  auto at = [](double x, double yaw) {
    return classifyOccupancy({x, 0.5, yaw}, kBody, kAisle, 0.0, 0.0, 0.2);
  };
  EXPECT_EQ(at(2.0, 0.0), kIn);
  EXPECT_EQ(at(4.29, 0.0), kIn);   // centre is out, tail is still in
  EXPECT_EQ(at(4.31, 0.0), kOut);
  EXPECT_EQ(at(4.29, std::acos(-1.0) / 2), kOut);  // sideways the body is narrower
}

TEST(ZoneGeometry, RotatedCornerNearZoneCornerNeedsBothAxes) {
  // Bounding boxes overlap here, but the rotated body does not touch the zone.
  EXPECT_EQ(classifyOccupancy({4.24, 1.24, -std::acos(-1.0) / 4}, kBody, kAisle, 0, 0, 0.2), kOut);
}

TEST(ZoneGeometry, MarginSigmaAndBadInput) {
  EXPECT_EQ(classifyOccupancy({4.35, 0.5, 0}, kBody, kAisle, 0.1, 0.0, 0.2), kIn);
  EXPECT_EQ(classifyOccupancy({4.35, 0.5, 0}, kBody, kAisle, 0.0, 0.05, 0.2), kIn);
  EXPECT_EQ(classifyOccupancy({9, 9, 0}, kBody, kAisle, 0, 0.5, 0.2), Occupancy::kUncertain);
  EXPECT_EQ(classifyOccupancy({NAN, 9, 0}, kBody, kAisle, 0, 0, 0.2), Occupancy::kUncertain);
  EXPECT_EQ(classifyOccupancy({9, 9, 0}, {}, kAisle, 0, 0, 0.2), Occupancy::kUncertain);
}

TEST_F(Zone, StartsBlockedUntilEveryRobotIsSeenOutside) {
  zone.request("r1", "a", 0);
  step(0.5, {}, {"r3"});
  EXPECT_TRUE(zone.blocked());
  EXPECT_EQ(zone.holder(), "");
  step(0.1);
  EXPECT_FALSE(zone.blocked());
  EXPECT_EQ(zone.holder(), "r1");
}

TEST_F(Zone, NormalTraversalWalksThroughEveryPhase) {
  step(0.1);
  zone.approach("r1", now);
  EXPECT_EQ(zone.phase("r1"), RobotPhase::kApproaching);
  EXPECT_EQ(zone.request("r1", "a", now), Reply::kQueued);
  EXPECT_EQ(zone.phase("r1"), RobotPhase::kWaiting);
  step(0.1);
  EXPECT_EQ(zone.phase("r1"), RobotPhase::kGranted);
  const auto g = zone.generation();
  EXPECT_TRUE(zone.mayEnter("r1", g, now));
  EXPECT_FALSE(zone.mayEnter("r2", g, now));
  EXPECT_FALSE(zone.mayEnter("r1", g + 1, now));
  step(0.1, {{"r1", kIn}});
  EXPECT_EQ(zone.phase("r1"), RobotPhase::kTraversing);
  step(0.1);
  EXPECT_EQ(zone.phase("r1"), RobotPhase::kClearing);
  EXPECT_EQ(zone.holder(), "r1");  // outside, but not yet released
  EXPECT_EQ(zone.release("r1", "a", g, now), Reply::kAccepted);
  zone.tick(now);
  EXPECT_EQ(zone.holder(), "r1");  // needs evidence newer than the release
  step(0.1);
  EXPECT_EQ(zone.holder(), "");
  EXPECT_EQ(zone.phase("r1"), RobotPhase::kComplete);
  EXPECT_EQ(zone.request("r1", "a", now), Reply::kAlreadyComplete);
}

TEST_F(Zone, SimultaneousRequestsUseAStableTieBreakAndFifoIsFair) {
  step(0.1);
  zone.request("r3", "c", now);
  zone.request("r1", "a", now);
  zone.request("r2", "b", now);
  EXPECT_EQ(zone.queue(), (std::vector<std::string>{"r1", "r2", "r3"}));
  std::vector<std::string> served;
  for (int round = 0; round < 6; ++round) {
    step(0.1);
    const std::string who = zone.holder();
    served.push_back(who);
    const std::string id = round < 3 ? (who == "r1" ? "a" : who == "r2" ? "b" : "c")
                                     : who + "-again";
    step(0.1, {{who, kIn}});
    ASSERT_EQ(zone.release(who, id, zone.generation(), now), Reply::kAccepted);
    now += 0.01;
    zone.heartbeat(who, kOut, now, now);
    zone.tick(now);
    zone.request(who, who + "-again", now);  // greedy re-request goes to the back
  }
  EXPECT_EQ(served, (std::vector<std::string>{"r1", "r2", "r3", "r1", "r2", "r3"}));
}

TEST_F(Zone, DuplicatesAreIdempotentAndConflictingRequestsRejected) {
  step(0.1);
  zone.request("r2", "b", now);
  EXPECT_EQ(zone.request("r2", "b", now), Reply::kQueued);
  EXPECT_EQ(zone.request("r2", "other", now), Reply::kRejected);
  EXPECT_EQ(zone.request("ghost", "x", now), Reply::kRejected);
  step(0.1);
  EXPECT_EQ(zone.request("r2", "b", now), Reply::kGranted);
  EXPECT_EQ(count("requested"), 1);
  EXPECT_EQ(count("granted"), 1);
}

TEST_F(Zone, StaleReleaseCannotFreeANewerGrant) {
  step(0.1);
  zone.request("r1", "a", now);
  step(0.1);
  const auto old = zone.generation();
  zone.release("r1", "a", old, now);
  step(0.1);
  zone.request("r1", "b", now);
  step(0.1);
  ASSERT_GT(zone.generation(), old);
  EXPECT_EQ(zone.release("r1", "a", old, now), Reply::kRejected);
  EXPECT_EQ(zone.release("r1", "b", old, now), Reply::kRejected);
  step(0.1);
  EXPECT_EQ(zone.holder(), "r1");
}

TEST_F(Zone, LostHeartbeatBlocksForeverUntilEvidenceReturns) {
  step(0.1);
  zone.request("r1", "a", now);
  step(0.1);
  const auto g = zone.generation();
  step(0.1, {{"r1", kIn}});
  zone.request("r2", "b", now);
  for (int i = 0; i < 1000; ++i) step(1.0, {}, {"r1"});
  EXPECT_EQ(zone.holder(), "r1");
  EXPECT_TRUE(zone.blocked());
  EXPECT_EQ(zone.phase("r1"), RobotPhase::kBlocked);
  zone.release("r1", "a", g, now);  // a release without evidence is not enough
  step(0.5, {}, {"r1"});
  EXPECT_EQ(zone.holder(), "r1");
  step(0.1);  // r1 is back and outside
  EXPECT_EQ(zone.holder(), "r2");
}

TEST_F(Zone, DelayedOldHeartbeatIsNotEvidence) {
  step(0.1);
  zone.request("r1", "a", now);
  step(0.1);
  const auto g = zone.generation();
  step(1.0, {{"r1", kIn}});
  zone.release("r1", "a", g, now);
  zone.heartbeat("r1", kOut, now - 0.5, now + 0.1);  // reordered: older than the inside sample
  zone.heartbeat("r1", kOut, now + 9.0, now + 0.1);  // from the future
  zone.tick(now + 0.1);
  EXPECT_EQ(zone.holder(), "r1");
}

TEST_F(Zone, CancelBeforeEntryAndInside) {
  step(0.1);
  zone.request("r1", "a", now);
  zone.request("r2", "b", now);
  zone.request("r3", "c", now);
  EXPECT_EQ(zone.cancel("r2", "b", now), Reply::kAccepted);  // queued: gone at once
  EXPECT_EQ(zone.queue(), (std::vector<std::string>{"r1", "r3"}));
  step(0.1);
  zone.cancel("r1", "a", now);
  EXPECT_FALSE(zone.mayEnter("r1", zone.generation(), now));
  EXPECT_EQ(zone.holder(), "r1");
  step(0.1);
  EXPECT_EQ(zone.phase("r1"), RobotPhase::kFailed);
  EXPECT_EQ(zone.holder(), "r3");
  step(0.1, {{"r3", kIn}});
  zone.cancel("r3", "c", now);
  for (int i = 0; i < 20; ++i) step(0.5, {{"r3", kIn}});
  EXPECT_EQ(zone.holder(), "r3");  // cancelled inside: still occupied
  step(0.1);
  EXPECT_EQ(zone.holder(), "");
}

TEST_F(Zone, ReversingAcrossTheBoundaryKeepsTheZone) {
  step(0.1);
  zone.request("r1", "a", now);
  step(0.1);
  step(0.1, {{"r1", kIn}});
  step(0.1);
  EXPECT_EQ(zone.phase("r1"), RobotPhase::kClearing);
  step(0.1, {{"r1", kIn}});
  EXPECT_EQ(zone.phase("r1"), RobotPhase::kTraversing);
  EXPECT_EQ(count("reentered"), 1);
  zone.release("r1", "a", zone.generation(), now);
  step(0.1, {{"r1", kIn}});
  EXPECT_EQ(zone.holder(), "r1");
}

TEST_F(Zone, TimeoutsReportButNeverFree) {
  step(0.1);
  zone.request("r1", "a", now);
  step(0.1);
  for (int i = 0; i < 70; ++i) step(0.5);
  EXPECT_EQ(zone.blockReason(), "entry overdue");
  EXPECT_FALSE(zone.mayEnter("r1", zone.generation(), now));
  step(0.1, {{"r1", kIn}});
  for (int i = 0; i < 130; ++i) step(0.5, {{"r1", kIn}});
  EXPECT_EQ(zone.blockReason(), "exit overdue");
  EXPECT_EQ(zone.holder(), "r1");
}

TEST_F(Zone, QueuedDeadlineExpires) {
  step(0.1);
  zone.request("r1", "a", now);
  step(0.1, {});
  zone.request("r2", "b", now, now + 1.0);
  step(0.9, {{"r1", kIn}});
  EXPECT_EQ(zone.queue().size(), 1u);
  step(0.9, {{"r1", kIn}});
  EXPECT_TRUE(zone.queue().empty());
  EXPECT_EQ(zone.phase("r2"), RobotPhase::kFailed);
}

TEST_F(Zone, IntruderStopsNewGrants) {
  step(0.1);
  step(0.1, {{"r3", kIn}});
  zone.request("r1", "a", now);
  step(0.1, {{"r3", kIn}});
  EXPECT_EQ(zone.holder(), "");
  EXPECT_TRUE(zone.blocked());
  EXPECT_EQ(count("unauthorized_entry"), 1);
  for (int i = 0; i < 20; ++i) step(1.0, {}, {"r3"});  // it then goes silent
  EXPECT_EQ(zone.holder(), "");
  step(0.1);
  EXPECT_EQ(zone.holder(), "r1");
}

TEST_F(Zone, ReorderedHeartbeatCannotHideAnIntruder) {
  step(0.1);
  step(0.5, {{"r3", kIn}});
  zone.request("r1", "a", now);
  zone.heartbeat("r3", kOut, now - 0.3, now);  // measured before it drove in, delivered late
  zone.tick(now);
  EXPECT_EQ(zone.holder(), "");
  EXPECT_TRUE(zone.blocked());
}

TEST_F(Zone, RestartUsesNewGenerationsAndNeedsFreshProof) {
  step(0.1);
  zone.request("r1", "a", now);
  step(0.1);
  const auto old = zone.generation();
  ZoneConfig next = config;
  next.first_generation = old + 1;
  ZoneCoordinator restarted({"r1", "r2"}, next, now);
  restarted.request("r2", "b", now);
  restarted.heartbeat("r1", kOut, now - 0.05, now + 0.1);  // measured before the restart
  restarted.heartbeat("r2", kOut, now + 0.1, now + 0.1);
  restarted.tick(now + 0.1);
  EXPECT_EQ(restarted.holder(), "");
  EXPECT_FALSE(restarted.mayEnter("r1", old, now + 0.1));
  restarted.heartbeat("r1", kOut, now + 0.2, now + 0.2);
  restarted.tick(now + 0.2);
  EXPECT_EQ(restarted.holder(), "r2");
  EXPECT_GT(restarted.generation(), old);
}

TEST_F(Zone, OperatorCannotOverrideContradictingTelemetry) {
  EXPECT_FALSE(zone.operatorClear("", now));
  step(0.1);
  EXPECT_FALSE(zone.operatorClear("op", now));  // not blocked
  zone.request("r1", "a", now);
  step(0.1);
  step(0.1, {{"r1", kIn}});
  for (int i = 0; i < 70; ++i) step(1.0, {{"r1", kIn}});
  EXPECT_FALSE(zone.operatorClear("op", now));  // it is visibly still inside
  for (int i = 0; i < 5; ++i) step(1.0, {}, {"r1"});
  EXPECT_TRUE(zone.operatorClear("op", now));
  EXPECT_EQ(zone.holder(), "");
  EXPECT_EQ(count("operator_clear"), 1);
}

// Robots obey mayEnter() but telemetry is dropped, delayed and reordered. Physical truth is
// tracked separately from what the coordinator is told.
TEST(ZoneFuzz, NeverTwoRobotsInsideUnderLossyTelemetry) {
  struct Body { bool inside = false; int left = 0; std::string id; bool released = true; };
  struct Message { double due; std::string robot; Occupancy where; double stamp; };
  int traversals = 0;
  for (unsigned seed = 0; seed < 60; ++seed) {
    std::mt19937 rng(seed);
    const std::vector<std::string> names{"r1", "r2", "r3"};
    ZoneCoordinator zone(names, {}, 0.0);
    std::map<std::string, Body> bodies;
    std::vector<Message> wire;
    int serial = 0;
    for (int k = 1; k <= 3000; ++k) {
      const double now = k * 0.1;
      int inside = 0;
      for (const auto& n : names) {
        Body& b = bodies[n];
        if (!b.inside && b.released && rng() % 20 == 0) {
          b.id = n + std::to_string(serial++);
          b.released = false;
        }
        if (!b.released) zone.request(n, b.id, now);
        if (b.inside && --b.left <= 0) {
          b.inside = false;
          b.released = true;
          zone.release(n, b.id, zone.generation(), now);
          ++traversals;
        } else if (!b.inside && !b.released && zone.holder() == n &&
                   zone.mayEnter(n, zone.generation(), now) && rng() % 3 == 0) {
          b.inside = true;
          b.left = 3 + static_cast<int>(rng() % 20);
        }
        inside += b.inside;
        if (rng() % 10 < 6)
          wire.push_back({now + 0.1 * (rng() % 8), n, b.inside ? kIn : kOut, now});
      }
      ASSERT_LE(inside, 1) << "seed " << seed << " t=" << now;
      for (std::size_t i = 0; i < wire.size();) {
        if (wire[i].due > now) { ++i; continue; }
        zone.heartbeat(wire[i].robot, wire[i].where, wire[i].stamp, now);
        wire.erase(wire.begin() + static_cast<std::ptrdiff_t>(i));
      }
      zone.tick(now);
    }
    std::uint64_t last = 0;
    for (const auto& e : zone.events())
      if (e.type == "granted") {
        ASSERT_GT(e.generation, last);
        last = e.generation;
      }
  }
  EXPECT_GT(traversals, 500);
}
