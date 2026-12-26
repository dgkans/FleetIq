#include <gtest/gtest.h>

#include <sstream>

#include "fleet_core/graph.hpp"

using namespace fleet_core;

namespace {
Instance parse(const std::string& text) {
  std::istringstream in(text);
  return parseInstance(in);
}
}  // namespace

TEST(Graph, DirectedEdgesAreOneWay) {
  const auto in = parse("fleetiq-instance 1\nvertex a 0 0\nvertex b 3 4\nedge a b directed\n");
  EXPECT_EQ(in.graph.hopsFrom(0)[1], 1);
  EXPECT_EQ(in.graph.hopsFrom(1)[0], kUnreachable);
  EXPECT_EQ(in.graph.hopsTo(1)[0], 1);
  EXPECT_EQ(in.graph.millimetresFrom(0)[1], 5000);
}

TEST(Graph, GridParsesBlockedCellsAndBays) {
  const auto in = parse("fleetiq-instance 1\ngrid 3 2 0.5\n.#.\n..b\n");
  EXPECT_EQ(in.graph.size(), 5);
  EXPECT_FALSE(in.graph.contains("1,0"));
  EXPECT_TRUE(in.graph.vertex(in.graph.find("2,1")).bay);
  EXPECT_DOUBLE_EQ(in.graph.vertex(in.graph.find("2,1")).x, 1.0);
  EXPECT_EQ(in.graph.hopsFrom(in.graph.find("0,0"))[static_cast<std::size_t>(in.graph.find("2,0"))], 4);
}

TEST(Graph, RejectsMalformedFiles) {
  const char* bad[] = {"", "fleetiq-instance 2\n", "fleetiq-graph 1\nvertex a 0 0\n",
                       "fleetiq-instance 1\n",
                       "fleetiq-instance 1\nvertex a 0 0\nvertex a 1 1\n",
                       "fleetiq-instance 1\nvertex a 0 0\nedge a a\n",
                       "fleetiq-instance 1\nvertex a 0 0\nedge a z\n",
                       "fleetiq-instance 1\nvertex a 0 0 capacity=0\n",
                       "fleetiq-instance 1\nvertex a 0 0 capacity=x\n",
                       "fleetiq-instance 1\ngrid 3 1\n..\n", "fleetiq-instance 1\ngrid 2 2\n..\n",
                       "fleetiq-instance 1\nvertex a 0 0\nagent r1 a\n",
                       "fleetiq-instance 1\nvertex a 0 0\nbogus\n"};
  for (const char* text : bad) EXPECT_THROW(parse(text), InvalidInput) << text;
}

TEST(Graph, MapfAssumptionsAreEnforced) {
  const std::string g = "fleetiq-instance 1\nvertex a 0 0\nvertex b 1 0\nvertex c 2 0\nedge a b\nedge b c\n";
  EXPECT_NO_THROW(validateForMapf(parse(g + "agent r1 a c\nagent r2 b a\n")));
  EXPECT_THROW(validateForMapf(parse(g)), InvalidInput);
  EXPECT_THROW(validateForMapf(parse(g + "agent r1 a c\nagent r2 a b\n")), InvalidInput);
  EXPECT_THROW(validateForMapf(parse(g + "agent r1 a c\nagent r2 b c\n")), InvalidInput);
  EXPECT_THROW(validateForMapf(parse("fleetiq-instance 1\nvertex a 0 0 capacity=2\nagent r a a\n")),
               InvalidInput);
}
