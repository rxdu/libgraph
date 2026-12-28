/*
 * search_precondition_test.cpp
 *
 * What a search does with an argument or a graph it cannot search: an edge
 * cost that is negative or NaN, a sum of costs that does not fit the cost
 * type, a comparator that reverses the order of costs, a null graph.
 * docs/adr/0017 holds the decision behind each test.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/tree.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

namespace {

struct Node {
  int64_t id;
};

double ZeroHeuristic(Node, Node) { return 0.0; }

std::vector<int64_t> Ids(const std::vector<Node>& path) {
  std::vector<int64_t> ids;
  for (const Node& node : path) ids.push_back(node.id);
  return ids;
}

const double kNaN = std::numeric_limits<double>::quiet_NaN();

// ---------------------------------------------------------------------
// An edge cost that is negative or NaN
// ---------------------------------------------------------------------

class BadEdgeCostTest : public testing::TestWithParam<double> {};

TEST_P(BadEdgeCostTest, DijkstraThrowsForAnEdgeItLooksAt) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{1}, Node{2}, GetParam());
  graph.AddEdge(Node{2}, Node{3}, 1.0);
  SearchContext<Node> context;

  EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{3}),
               InvalidArgumentError);
  EXPECT_THROW(Dijkstra::Search(&graph, Node{0}, Node{3}),
               InvalidArgumentError);
  EXPECT_THROW(Dijkstra::SearchAll(graph, context, Node{0}),
               InvalidArgumentError);
  EXPECT_THROW(Dijkstra::SearchMultiGoal(graph, context, Node{0},
                                         std::vector<Node>{Node{3}}),
               InvalidArgumentError);
}

TEST_P(BadEdgeCostTest, AStarThrowsForAnEdgeItLooksAt) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{1}, Node{2}, GetParam());
  graph.AddEdge(Node{2}, Node{3}, 1.0);
  SearchContext<Node> context;

  EXPECT_THROW(AStar::Search(graph, context, Node{0}, Node{3}, ZeroHeuristic),
               InvalidArgumentError);
  EXPECT_THROW(AStar::SearchMultiGoal(graph, context, Node{0},
                                      std::vector<Node>{Node{3}},
                                      ZeroHeuristic),
               InvalidArgumentError);
}

TEST_P(BadEdgeCostTest, TheErrorNamesTheEdge) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{17}, 1.0);
  graph.AddEdge(Node{17}, Node{23}, GetParam());
  try {
    Dijkstra::Search(graph, Node{0}, Node{23});
    FAIL() << "expected InvalidArgumentError";
  } catch (const InvalidArgumentError& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("from vertex 17 to vertex 23"), std::string::npos)
        << what;
  }
}

// The edge leads back to a vertex the search has finished with. The search
// has no use for it, and it is still an edge the search looked at.
TEST_P(BadEdgeCostTest, AnEdgeToAFinishedVertexIsLookedAt) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{1}, Node{0}, GetParam());
  graph.AddEdge(Node{1}, Node{2}, 1.0);

  EXPECT_THROW(Dijkstra::Search(graph, Node{0}, Node{2}),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(graph, Node{0}, Node{2}, ZeroHeuristic),
               InvalidArgumentError);
}

// BFS and DFS do not read a cost
TEST_P(BadEdgeCostTest, BfsAndDfsDoNotReadTheCost) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, GetParam());
  EXPECT_EQ(BFS::Search(graph, Node{0}, Node{1}).size(), 2u);
  EXPECT_EQ(DFS::Search(graph, Node{0}, Node{1}).size(), 2u);
}

TEST_P(BadEdgeCostTest, TheGraphCheckFindsIt) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  EXPECT_NO_THROW(graph.ValidateAllEdgeWeights());

  // Not the only edge of its vertex, and not the first
  graph.AddEdge(Node{5}, Node{7}, 1.0);
  graph.AddEdge(Node{5}, Node{6}, GetParam());
  graph.AddEdge(Node{5}, Node{8}, 1.0);
  try {
    graph.ValidateAllEdgeWeights();
    FAIL() << "expected InvalidArgumentError";
  } catch (const InvalidArgumentError& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("from vertex 5 to vertex 6"), std::string::npos)
        << what;
  }
  EXPECT_THROW(graph.ValidateEdgeWeight(GetParam()), InvalidArgumentError);
}

INSTANTIATE_TEST_SUITE_P(NegativeAndNaN, BadEdgeCostTest,
                         testing::Values(-5.0, -1e-300, kNaN));

// A search stops at its goal, so it does not see every edge. The graph of
// this test has a cheaper path through an edge of negative cost, and the
// search returns the dearer one without an error. Only the check of the
// whole graph reports the edge.
TEST(BadEdgeCostTest, ASearchThatStopsAtItsGoalDoesNotSeeEveryEdge) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{0}, Node{2}, 2.0);
  graph.AddEdge(Node{2}, Node{1}, -5.0);

  EXPECT_EQ(Ids(Dijkstra::Search(graph, Node{0}, Node{1})),
            (std::vector<int64_t>{0, 1}));
  EXPECT_THROW(graph.ValidateAllEdgeWeights(), InvalidArgumentError);
}

TEST(BadEdgeCostTest, ACostOfZeroIsAccepted) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 0.0);
  graph.AddEdge(Node{1}, Node{2}, -0.0);
  EXPECT_NO_THROW(graph.ValidateAllEdgeWeights());
  EXPECT_EQ(Dijkstra::Search(graph, Node{0}, Node{2}).size(), 3u);
  EXPECT_EQ(AStar::Search(graph, Node{0}, Node{2}, ZeroHeuristic).size(), 3u);
}

TEST(BadEdgeCostTest, ASignedIntegerCostThatIsNegative) {
  Graph<Node, int> graph;
  graph.AddEdge(Node{0}, Node{1}, 2);
  EXPECT_NO_THROW(graph.ValidateAllEdgeWeights());
  EXPECT_NO_THROW(graph.ValidateEdgeWeight(0));
  EXPECT_THROW(graph.ValidateEdgeWeight(-1), InvalidArgumentError);

  graph.AddEdge(Node{1}, Node{2}, -1);
  EXPECT_THROW(graph.ValidateAllEdgeWeights(), InvalidArgumentError);
  EXPECT_THROW(Dijkstra::Search(graph, Node{0}, Node{2}),
               InvalidArgumentError);
  EXPECT_THROW(
      AStar::Search(graph, Node{0}, Node{2}, [](Node, Node) { return 0; }),
      InvalidArgumentError);
}

TEST(BadEdgeCostTest, TheGraphCheckRefusesAnInfiniteCost) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, std::numeric_limits<double>::infinity());
  EXPECT_THROW(graph.ValidateAllEdgeWeights(), InvalidArgumentError);
}

// A cost type that is not arithmetic has no sign the library knows of:
// nothing is checked, and the functions compile.
struct Rank {
  int value = 0;
  Rank() = default;
  explicit Rank(int v) : value(v) {}
  bool operator<(const Rank& other) const { return value < other.value; }
  Rank operator+(const Rank& other) const { return Rank(value + other.value); }
};

// ---------------------------------------------------------------------
// A comparator that reverses the order of costs
// ---------------------------------------------------------------------

// With std::greater an unreached vertex, which holds infinity(), has the
// best cost there is, so no vertex is ever improved. Release 3.x returned
// "no path" for a path that exists.
TEST(ReversedComparatorTest, DijkstraAndAStarRefuseIt) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  SearchContext<Node> context;
  const std::greater<double> reversed;
  const std::vector<Node> goals{Node{1}};
  const SearchLimits limits = SearchLimits::MaxExpansions(10);

  EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{1}, reversed),
               InvalidArgumentError);
  EXPECT_THROW(Dijkstra::Search(graph, Node{0}, Node{1}, reversed),
               InvalidArgumentError);
  EXPECT_THROW(
      Dijkstra::SearchWithResult(graph, context, Node{0}, Node{1}, reversed),
      InvalidArgumentError);
  EXPECT_THROW(Dijkstra::SearchWithLimits(graph, context, Node{0}, Node{1},
                                          limits, reversed),
               InvalidArgumentError);
  EXPECT_THROW(Dijkstra::SearchAll(graph, context, Node{0}, reversed),
               InvalidArgumentError);
  EXPECT_THROW(
      Dijkstra::SearchMultiGoal(graph, context, Node{0}, goals, reversed),
      InvalidArgumentError);

  EXPECT_THROW(AStar::Search(graph, context, Node{0}, Node{1}, ZeroHeuristic,
                             reversed),
               InvalidArgumentError);
  EXPECT_THROW(
      AStar::Search(graph, Node{0}, Node{1}, ZeroHeuristic, reversed),
      InvalidArgumentError);
  EXPECT_THROW(AStar::SearchWithResult(graph, context, Node{0}, Node{1},
                                       ZeroHeuristic, reversed),
               InvalidArgumentError);
  EXPECT_THROW(AStar::SearchWithLimits(graph, context, Node{0}, Node{1},
                                       ZeroHeuristic, limits, reversed),
               InvalidArgumentError);
  EXPECT_THROW(AStar::SearchMultiGoal(graph, context, Node{0}, goals,
                                      ZeroHeuristic, reversed),
               InvalidArgumentError);

  // The start is its own goal: still an error, the comparator is wrong
  EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{0}, reversed),
               InvalidArgumentError);
}

TEST(ReversedComparatorTest, AComparatorInTheRightOrderIsAccepted) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  SearchContext<Node> context;
  const std::less<double> less;
  // A coarser ordering in the same direction is as good
  const auto by_tenths = [](double a, double b) {
    return std::floor(a * 10) < std::floor(b * 10);
  };

  EXPECT_EQ(Dijkstra::Search(graph, context, Node{0}, Node{1}, less).size(),
            2u);
  EXPECT_EQ(
      Dijkstra::Search(graph, context, Node{0}, Node{1}, by_tenths).size(),
      2u);
  EXPECT_EQ(AStar::Search(graph, context, Node{0}, Node{1}, ZeroHeuristic,
                          by_tenths)
                .size(),
            2u);
}

// ---------------------------------------------------------------------
// A null graph
// ---------------------------------------------------------------------

TEST(NullGraphTest, DijkstraAndAStarThrow) {
  const Graph<Node>* none = nullptr;
  SearchContext<Node> context;
  const std::vector<Node> goals{Node{1}};

  EXPECT_THROW(Dijkstra::Search(none, context, Node{0}, Node{1}),
               InvalidArgumentError);
  EXPECT_THROW(Dijkstra::Search(none, Node{0}, Node{1}), InvalidArgumentError);
  EXPECT_THROW(Dijkstra::SearchAll(none, context, Node{0}),
               InvalidArgumentError);
  EXPECT_THROW(Dijkstra::SearchMultiGoal(none, context, Node{0}, goals),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(none, context, Node{0}, Node{1}, ZeroHeuristic),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(none, Node{0}, Node{1}, ZeroHeuristic),
               InvalidArgumentError);
  EXPECT_THROW(
      AStar::SearchMultiGoal(none, context, Node{0}, goals, ZeroHeuristic),
      InvalidArgumentError);
}

// A vertex that is not in the graph has no path to it: that is "no path",
// and HasVertex() tells it from a goal that cannot be reached.
TEST(NullGraphTest, AStartOrGoalOutsideTheGraphStillGivesNoPath) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  SearchContext<Node> context;

  EXPECT_TRUE(Dijkstra::Search(graph, context, Node{7}, Node{1}).empty());
  EXPECT_TRUE(Dijkstra::Search(graph, context, Node{0}, Node{7}).empty());
  EXPECT_FALSE(Dijkstra::SearchAll(graph, context, Node{7}));
  EXPECT_TRUE(
      AStar::Search(graph, context, Node{7}, Node{1}, ZeroHeuristic).empty());
  EXPECT_TRUE(BFS::Search(graph, context, Node{0}, Node{7}).empty());
  EXPECT_TRUE(DFS::Search(graph, context, Node{7}, Node{1}).empty());
  EXPECT_FALSE(BFS::IsReachable(graph, Node{7}, Node{1}));
}

}  // namespace

namespace xmotion {
template <>
struct CostTraits<Rank> {
  static Rank infinity() { return Rank(1000000); }
};
}  // namespace xmotion

namespace {

TEST(BadEdgeCostTest, ACostTypeThatIsNotArithmeticIsNotChecked) {
  Graph<Node, Rank> graph;
  graph.AddEdge(Node{0}, Node{1}, Rank(-3));
  EXPECT_NO_THROW(graph.ValidateEdgeWeight(Rank(-3)));
  EXPECT_NO_THROW(graph.ValidateAllEdgeWeights());
  EXPECT_EQ(Dijkstra::Search(graph, Node{0}, Node{1}).size(), 2u);

  Graph<Node, unsigned> counts;
  counts.AddEdge(Node{0}, Node{1}, 0u);
  EXPECT_NO_THROW(counts.ValidateAllEdgeWeights());
  EXPECT_EQ(Dijkstra::Search(counts, Node{0}, Node{1}).size(), 2u);
}

TEST(BadEdgeCostTest, ATreeChecksItsEdgesAsAGraphDoes) {
  Tree<Node> tree;
  tree.AddRoot(Node{0});
  tree.AddEdge(Node{0}, Node{1}, 1.0);
  EXPECT_NO_THROW(tree.ValidateAllEdgeWeights());
  tree.AddEdge(Node{1}, Node{2}, -1.0);
  EXPECT_THROW(tree.ValidateAllEdgeWeights(), InvalidArgumentError);
}

}  // namespace
