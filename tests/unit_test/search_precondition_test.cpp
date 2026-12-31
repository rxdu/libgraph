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
#include "graph/search/traversal_support.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"

namespace xmotion {
// A program may choose the value that stands for a vertex not reached.
// Every file of a program must see the same CostTraits of a type, or the
// program breaks the one-definition rule and each file may get either one.
// char32_t is an integer type that is never another name for a type some
// other test file uses as a cost.
template <>
struct CostTraits<char32_t> {
  static char32_t infinity() { return 1000; }
};
}  // namespace xmotion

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
const double kInfinity = std::numeric_limits<double>::infinity();

// ---------------------------------------------------------------------
// An edge cost that is negative, NaN or infinite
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

// The loop of a search with a limit is another one
TEST_P(BadEdgeCostTest, ASearchWithALimitThrowsAsWell) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{1}, Node{2}, GetParam());
  graph.AddEdge(Node{2}, Node{3}, 1.0);
  SearchContext<Node> context;

  // An hour: the test does not come near it
  for (const SearchLimits& limits :
       {SearchLimits::MaxExpansions(100), SearchLimits::Timeout(3600000)}) {
    EXPECT_THROW(Dijkstra::SearchWithLimits(graph, context, Node{0}, Node{3},
                                            limits),
                 InvalidArgumentError);
    EXPECT_THROW(AStar::SearchWithLimits(graph, context, Node{0}, Node{3},
                                         ZeroHeuristic, limits),
                 InvalidArgumentError);
  }
}

// The goal counts as expanded, and its edges are not looked at
TEST_P(BadEdgeCostTest, AnEdgeOutOfTheGoalIsNotLookedAt) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{1}, Node{2}, GetParam());
  SearchContext<Node> context;

  EXPECT_EQ(Dijkstra::Search(graph, context, Node{0}, Node{1}).size(), 2u);
  EXPECT_EQ(context.GetNodesExpanded(), 2u);
  EXPECT_EQ(Dijkstra::Search(graph, context, Node{1}, Node{1}).size(), 1u);
  EXPECT_EQ(AStar::Search(graph, context, Node{0}, Node{1}, ZeroHeuristic)
                .size(),
            2u);
  EXPECT_EQ(Dijkstra::SearchMultiGoal(graph, context, Node{0},
                                      std::vector<Node>{Node{2}, Node{1}})
                .path.size(),
            2u);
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

  SearchContext<Node> context;
  const SearchLimits limits = SearchLimits::MaxExpansions(100);
  EXPECT_THROW(Dijkstra::SearchWithLimits(graph, context, Node{0}, Node{2},
                                          limits),
               InvalidArgumentError);
  EXPECT_THROW(AStar::SearchWithLimits(graph, context, Node{0}, Node{2},
                                       ZeroHeuristic, limits),
               InvalidArgumentError);
  const std::vector<Node> goals{Node{2}};
  EXPECT_THROW(Dijkstra::SearchMultiGoal(graph, context, Node{0}, goals),
               InvalidArgumentError);
  EXPECT_THROW(AStar::SearchMultiGoal(graph, context, Node{0}, goals,
                                      ZeroHeuristic),
               InvalidArgumentError);
}

// The edge leads to a vertex that waits in the open list, with a cost an
// earlier edge gave it
TEST_P(BadEdgeCostTest, AnEdgeToAWaitingVertexIsLookedAt) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{0}, Node{2}, 5.0);
  graph.AddEdge(Node{1}, Node{2}, GetParam());
  graph.AddEdge(Node{2}, Node{3}, 1.0);
  SearchContext<Node> context;
  const SearchLimits limits = SearchLimits::MaxExpansions(100);
  const std::vector<Node> goals{Node{3}};

  EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{3}),
               InvalidArgumentError);
  EXPECT_THROW(Dijkstra::SearchWithLimits(graph, context, Node{0}, Node{3},
                                          limits),
               InvalidArgumentError);
  EXPECT_THROW(Dijkstra::SearchMultiGoal(graph, context, Node{0}, goals),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(graph, context, Node{0}, Node{3}, ZeroHeuristic),
               InvalidArgumentError);
  EXPECT_THROW(AStar::SearchWithLimits(graph, context, Node{0}, Node{3},
                                       ZeroHeuristic, limits),
               InvalidArgumentError);
  EXPECT_THROW(AStar::SearchMultiGoal(graph, context, Node{0}, goals,
                                      ZeroHeuristic),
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

INSTANTIATE_TEST_SUITE_P(NegativeNaNAndInfinite, BadEdgeCostTest,
                         testing::Values(-5.0, -1e-300, kNaN, kInfinity,
                                         -kInfinity));

// The three values at the top of the range. CostTraits<double>::infinity()
// is the largest finite double, which a vertex holds that the search has
// not reached.
// - One step below it: a cost like any other; the path is found.
// - At it: the edge is in order as an edge cost, and the search throws when
//   it relaxes the edge, since a path must cost less than infinity()
//   (docs/adr/0021, Q26).
// - Positive infinity, which is above it: the search throws for the edge.
TEST(BadEdgeCostTest, TheCostsAtTheTopOfTheRange) {
  const double unreached = CostTraits<double>::infinity();
  ASSERT_EQ(unreached, std::numeric_limits<double>::max());
  const double below = std::nextafter(unreached, 0.0);
  SearchContext<Node> context;

  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, below);
  const auto found = Dijkstra::SearchWithResult(graph, context, Node{0}, Node{1});
  ASSERT_TRUE(found.found);
  EXPECT_EQ(found.total_cost, below);
  EXPECT_EQ(AStar::Search(graph, Node{0}, Node{1}, ZeroHeuristic).size(), 2u);
  EXPECT_NO_THROW(graph.ValidateAllEdgeWeights());

  Graph<Node> at;
  at.AddEdge(Node{0}, Node{1}, unreached);
  EXPECT_NO_THROW(at.ValidateAllEdgeWeights());
  try {
    Dijkstra::SearchWithResult(at, context, Node{0}, Node{1});
    FAIL() << "expected InvalidArgumentError";
  } catch (const InvalidArgumentError& error) {
    // The error is that of a path cost, not that of an edge cost
    EXPECT_NE(std::string(error.what()).find("the cost of a path to vertex 1"),
              std::string::npos)
        << error.what();
  }
  EXPECT_THROW(AStar::Search(at, Node{0}, Node{1}, ZeroHeuristic),
               InvalidArgumentError);

  Graph<Node> above;
  above.AddEdge(Node{0}, Node{1}, kInfinity);
  EXPECT_THROW(Dijkstra::SearchWithResult(above, context, Node{0}, Node{1}),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(above, Node{0}, Node{1}, ZeroHeuristic),
               InvalidArgumentError);

  // A cost type of another width
  Graph<Node, float> narrow;
  narrow.AddEdge(Node{0}, Node{1},
                 std::nextafter(std::numeric_limits<float>::max(), 0.0f));
  EXPECT_EQ(Dijkstra::Search(narrow, Node{0}, Node{1}).size(), 2u);
  narrow.AddEdge(Node{1}, Node{2}, std::numeric_limits<float>::infinity());
  EXPECT_THROW(Dijkstra::Search(narrow, Node{0}, Node{2}),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(narrow, Node{0}, Node{2},
                             [](Node, Node) { return 0.0f; }),
               InvalidArgumentError);
}

// The message says what a cost must not be
TEST(BadEdgeCostTest, TheErrorOfAnInfiniteCostSaysSo) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, kInfinity);
  try {
    Dijkstra::Search(graph, Node{0}, Node{1});
    FAIL() << "expected InvalidArgumentError";
  } catch (const InvalidArgumentError& error) {
    EXPECT_NE(std::string(error.what()).find("infinite"), std::string::npos)
        << error.what();
  }
}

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

// Every signed type is checked, whatever its width
template <typename Cost>
class NegativeCostTest : public testing::Test {};

using SignedCosts = testing::Types<signed char, short, int, long, long long,
                                   float, double, long double>;
TYPED_TEST_SUITE(NegativeCostTest, SignedCosts);

TYPED_TEST(NegativeCostTest, ItIsRefusedByTheGraphCheckAndBySearches) {
  const auto no_estimate = [](Node, Node) { return TypeParam(0); };
  Graph<Node, TypeParam> graph;
  graph.AddEdge(Node{0}, Node{1}, TypeParam(-1));
  EXPECT_THROW(graph.ValidateAllEdgeWeights(), InvalidArgumentError);
  EXPECT_THROW(Dijkstra::Search(graph, Node{0}, Node{1}),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(graph, Node{0}, Node{1}, no_estimate),
               InvalidArgumentError);

  // An edge from a vertex to itself is on no shortest path, and is looked
  // at all the same
  Graph<Node, TypeParam> loop;
  loop.AddEdge(Node{0}, Node{0}, TypeParam(-1));
  loop.AddEdge(Node{0}, Node{1}, TypeParam(1));
  EXPECT_THROW(Dijkstra::Search(loop, Node{0}, Node{1}), InvalidArgumentError);
  EXPECT_THROW(AStar::Search(loop, Node{0}, Node{1}, no_estimate),
               InvalidArgumentError);
}

template <typename Cost>
void ExpectAnInfiniteCostIsRefused() {
  Graph<Node, Cost> graph;
  graph.AddEdge(Node{0}, Node{1}, std::numeric_limits<Cost>::infinity());
  EXPECT_THROW(graph.ValidateAllEdgeWeights(), InvalidArgumentError);
}

TEST(BadEdgeCostTest, TheGraphCheckRefusesAnInfiniteCostOfEachType) {
  ExpectAnInfiniteCostIsRefused<float>();
  ExpectAnInfiniteCostIsRefused<double>();
  ExpectAnInfiniteCostIsRefused<long double>();
}

template <typename Cost>
void ExpectTheSmallestNegativeCostIsRefused() {
  const Cost cost = -std::numeric_limits<Cost>::denorm_min();
  Graph<Node, Cost> graph;
  graph.AddEdge(Node{0}, Node{1}, cost);
  EXPECT_THROW(graph.ValidateAllEdgeWeights(), InvalidArgumentError);
  EXPECT_THROW(Dijkstra::Search(graph, Node{0}, Node{1}), InvalidArgumentError);
}

// The least cost above zero is a subnormal number
template <typename Cost>
void ExpectTheSmallestPositiveCostIsAccepted() {
  const Cost cost = std::numeric_limits<Cost>::denorm_min();
  Graph<Node, Cost> graph;
  graph.AddEdge(Node{0}, Node{1}, cost);
  graph.AddEdge(Node{1}, Node{2}, cost);
  EXPECT_NO_THROW(graph.ValidateAllEdgeWeights());
  SearchContext<Node, Cost> context;
  const auto result =
      Dijkstra::SearchWithResult(graph, context, Node{0}, Node{2});
  EXPECT_TRUE(result.found);
  EXPECT_EQ(result.total_cost, cost + cost);
}

TEST(BadEdgeCostTest, ThePositiveCostNearestToZeroIsAccepted) {
  ExpectTheSmallestPositiveCostIsAccepted<float>();
  ExpectTheSmallestPositiveCostIsAccepted<double>();
  ExpectTheSmallestPositiveCostIsAccepted<long double>();
}

TEST(BadEdgeCostTest, TheNegativeCostNearestToZeroIsRefused) {
  ExpectTheSmallestNegativeCostIsRefused<float>();
  ExpectTheSmallestNegativeCostIsRefused<double>();
  ExpectTheSmallestNegativeCostIsRefused<long double>();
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

  // The start is its own goal, or has no edge: still an error, the
  // comparator is wrong
  for (const Node start : {Node{0}, Node{1}}) {
    EXPECT_THROW(Dijkstra::Search(graph, context, start, Node{0}, reversed),
                 InvalidArgumentError);
    EXPECT_THROW(AStar::Search(graph, context, start, Node{0}, ZeroHeuristic,
                               reversed),
                 InvalidArgumentError);
  }
}

// A search that cannot start returns its empty result, as it does with any
// comparator: the check belongs to the start of a search.
TEST(ReversedComparatorTest, ASearchThatCannotStartReturnsItsEmptyResult) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  SearchContext<Node> context;
  const std::greater<double> reversed;
  const std::vector<Node> absent{Node{7}};
  const std::vector<Node> none;
  const SearchLimits limits = SearchLimits::MaxExpansions(10);

  EXPECT_TRUE(Dijkstra::Search(graph, context, Node{7}, Node{1}, reversed).empty());
  EXPECT_TRUE(Dijkstra::Search(graph, context, Node{0}, Node{7}, reversed).empty());
  EXPECT_FALSE(Dijkstra::SearchWithResult(graph, context, Node{0}, Node{7},
                                          reversed).found);
  EXPECT_FALSE(Dijkstra::SearchWithLimits(graph, context, Node{7}, Node{1},
                                          limits, reversed).found);
  EXPECT_FALSE(Dijkstra::SearchAll(graph, context, Node{7}, reversed));
  EXPECT_FALSE(
      Dijkstra::SearchMultiGoal(graph, context, Node{0}, absent, reversed).found);
  EXPECT_FALSE(
      Dijkstra::SearchMultiGoal(graph, context, Node{0}, none, reversed).found);

  EXPECT_TRUE(AStar::Search(graph, context, Node{0}, Node{7}, ZeroHeuristic,
                            reversed).empty());
  EXPECT_FALSE(AStar::SearchWithLimits(graph, context, Node{7}, Node{1},
                                       ZeroHeuristic, limits, reversed).found);
  EXPECT_FALSE(AStar::SearchMultiGoal(graph, context, Node{0}, absent,
                                      ZeroHeuristic, reversed).found);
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
// A sum of costs that does not fit an integer cost type
// ---------------------------------------------------------------------

template <typename Cost>
Graph<Node, Cost> Chain(std::initializer_list<Cost> costs) {
  Graph<Node, Cost> graph;
  int64_t id = 0;
  for (Cost cost : costs) {
    graph.AddEdge(Node{id}, Node{id + 1}, cost);
    ++id;
  }
  return graph;
}

template <typename Cost>
Cost NoEstimate(Node, Node) {
  return Cost{};
}

// 2^53 + 3 is no value of a double, which has 2^53 + 2 and 2^53 + 4
TEST(IntegerPathCostTest, APathCostKeepsEveryDigitOf64Bits) {
  const int64_t large = int64_t{1} << 53;
  const auto graph = Chain<int64_t>({large, 3, 2});
  SearchContext<Node, int64_t> context;
  Dijkstra::Search(graph, context, Node{0}, Node{3});
  EXPECT_EQ(context.GetSearchInfo(2).GetGCost(), large + 3);
  EXPECT_EQ(context.GetSearchInfo(3).GetGCost(), large + 5);
  AStar::Search(graph, context, Node{0}, Node{3}, NoEstimate<int64_t>);
  EXPECT_EQ(context.GetSearchInfo(2).GetGCost(), large + 3);
  EXPECT_EQ(context.GetSearchInfo(3).GetGCost(), large + 5);
}

template <typename Cost>
class PathCostRangeTest : public ::testing::Test {};

using IntegerCosts = ::testing::Types<int, unsigned, std::uint8_t, std::int8_t,
                                      std::int64_t, std::uint64_t>;
TYPED_TEST_SUITE(PathCostRangeTest, IntegerCosts);

// The largest value of the type stands for "not reached", so a path may
// cost one less and no more.
TYPED_TEST(PathCostRangeTest, APathCostBelowTheLargestValueIsFound) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost half = static_cast<Cost>(largest / 2);
  // half + half is largest - 1
  const auto graph = Chain<Cost>({half, half});
  SearchContext<Node, Cost> context;

  const auto dijkstra =
      Dijkstra::SearchWithResult(graph, context, Node{0}, Node{2});
  EXPECT_TRUE(dijkstra.found);
  EXPECT_EQ(dijkstra.total_cost, static_cast<Cost>(largest - 1));

  const auto astar = AStar::SearchWithResult(graph, context, Node{0}, Node{2},
                                             NoEstimate<Cost>);
  EXPECT_TRUE(astar.found);
  EXPECT_EQ(astar.total_cost, static_cast<Cost>(largest - 1));
}

TYPED_TEST(PathCostRangeTest, APathCostThatReachesTheLargestValueThrows) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost half = static_cast<Cost>(largest / 2);
  SearchContext<Node, Cost> context;

  // One edge of the largest value, and two that add up to it
  for (const auto& graph :
       {Chain<Cost>({largest, Cost{0}}),
        Chain<Cost>({half, static_cast<Cost>(half + 1)})}) {
    EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{2}),
                 InvalidArgumentError);
    EXPECT_THROW(
        AStar::Search(graph, context, Node{0}, Node{2}, NoEstimate<Cost>),
        InvalidArgumentError);
    EXPECT_THROW(Dijkstra::SearchAll(graph, context, Node{0}),
                 InvalidArgumentError);
  }
}

TYPED_TEST(PathCostRangeTest, APathCostThatPassesTheLargestValueThrows) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost most = static_cast<Cost>(largest - 1);
  SearchContext<Node, Cost> context;
  const std::vector<Node> goals{Node{2}};

  // most + most wraps to largest - 3 in an unsigned type, and is undefined
  // in a signed one
  const auto graph = Chain<Cost>({most, most});
  EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{2}),
               InvalidArgumentError);
  EXPECT_THROW(Dijkstra::SearchWithResult(graph, context, Node{0}, Node{2}),
               InvalidArgumentError);
  EXPECT_THROW(Dijkstra::SearchMultiGoal(graph, context, Node{0}, goals),
               InvalidArgumentError);
  EXPECT_THROW(
      AStar::Search(graph, context, Node{0}, Node{2}, NoEstimate<Cost>),
      InvalidArgumentError);
  EXPECT_THROW(AStar::SearchMultiGoal(graph, context, Node{0}, goals,
                                      NoEstimate<Cost>),
               InvalidArgumentError);

  // With a limit the search does not end as one that finds no path
  const SearchLimits limits = SearchLimits::MaxExpansions(100);
  EXPECT_THROW(Dijkstra::SearchWithLimits(graph, context, Node{0}, Node{2},
                                          limits),
               InvalidArgumentError);
  EXPECT_THROW(AStar::SearchWithLimits(graph, context, Node{0}, Node{2},
                                       NoEstimate<Cost>, limits),
               InvalidArgumentError);
}

// The vertex waits in the open list with a cost that fits. A second way to
// it that does not fit is refused as the first one would be.
TYPED_TEST(PathCostRangeTest, ASecondWayThatReachesTheLargestValueThrows) {
  using Cost = TypeParam;
  const Cost most = static_cast<Cost>(std::numeric_limits<Cost>::max() - 1);
  Graph<Node, Cost> graph;
  graph.AddEdge(Node{0}, Node{1}, Cost{1});
  graph.AddEdge(Node{0}, Node{2}, Cost{5});
  graph.AddEdge(Node{1}, Node{2}, most);
  graph.AddEdge(Node{2}, Node{3}, Cost{1});
  SearchContext<Node, Cost> context;
  EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{3}),
               InvalidArgumentError);
  EXPECT_THROW(
      AStar::Search(graph, context, Node{0}, Node{3}, NoEstimate<Cost>),
      InvalidArgumentError);
}

// ---------------------------------------------------------------------
// A sum of costs that reaches the largest value of a floating-point type
// ---------------------------------------------------------------------
// infinity() of a floating-point type is its largest finite value. A sum
// past it is the IEEE infinity, and a sum can also round to it exactly.
// Neither is smaller than infinity(), so neither can be the cost of a path.

template <typename Cost>
class FloatingPathCostRangeTest : public ::testing::Test {};

using FloatingCosts = ::testing::Types<float, double, long double>;
TYPED_TEST_SUITE(FloatingPathCostRangeTest, FloatingCosts);

TYPED_TEST(FloatingPathCostRangeTest, APathCostBelowTheLargestValueIsFound) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  ASSERT_EQ(CostTraits<Cost>::infinity(), largest);
  const Cost half = largest / 2;
  const Cost below_half = std::nextafter(half, Cost{0});
  ASSERT_LT(half + below_half, largest);
  const auto graph = Chain<Cost>({half, below_half});
  SearchContext<Node, Cost> context;

  const auto dijkstra =
      Dijkstra::SearchWithResult(graph, context, Node{0}, Node{2});
  EXPECT_TRUE(dijkstra.found);
  EXPECT_EQ(dijkstra.total_cost, half + below_half);

  const auto astar = AStar::SearchWithResult(graph, context, Node{0}, Node{2},
                                             NoEstimate<Cost>);
  EXPECT_TRUE(astar.found);
  EXPECT_EQ(astar.total_cost, half + below_half);
}

TYPED_TEST(FloatingPathCostRangeTest, APathCostThatReachesTheLargestValueThrows) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost half = largest / 2;
  ASSERT_EQ(half + half, largest);
  ASSERT_TRUE(std::isinf(largest + half));
  SearchContext<Node, Cost> context;
  const std::vector<Node> goals{Node{2}};

  // One edge of the largest value; two that add up to it exactly; two whose
  // sum is the IEEE infinity
  for (const auto& graph :
       {Chain<Cost>({largest, Cost{0}}), Chain<Cost>({half, half}),
        Chain<Cost>({largest, half})}) {
    EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{2}),
                 InvalidArgumentError);
    EXPECT_THROW(Dijkstra::SearchWithResult(graph, context, Node{0}, Node{2}),
                 InvalidArgumentError);
    EXPECT_THROW(Dijkstra::SearchAll(graph, context, Node{0}),
                 InvalidArgumentError);
    EXPECT_THROW(Dijkstra::SearchMultiGoal(graph, context, Node{0}, goals),
                 InvalidArgumentError);
    EXPECT_THROW(
        AStar::Search(graph, context, Node{0}, Node{2}, NoEstimate<Cost>),
        InvalidArgumentError);
    EXPECT_THROW(AStar::SearchMultiGoal(graph, context, Node{0}, goals,
                                        NoEstimate<Cost>),
                 InvalidArgumentError);
  }
}

// The rule is that of an integer type: the search throws at the relaxation,
// also when the sum lies on a path the answer does not use (ADR 0017, Q15).
TYPED_TEST(FloatingPathCostRangeTest, TheSumIsRefusedOnAPathTheAnswerDoesNotUse) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost half = largest / 2;
  // 0 -> 2 -> 3 costs 0.625 of the largest value; 0 -> 1 -> 3 would cost it
  Graph<Node, Cost> graph;
  graph.AddEdge(Node{0}, Node{1}, half);
  graph.AddEdge(Node{1}, Node{3}, half);
  graph.AddEdge(Node{0}, Node{2}, half + half / 4);
  graph.AddEdge(Node{2}, Node{3}, Cost{1});
  SearchContext<Node, Cost> context;
  EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{3}),
               InvalidArgumentError);
}

// A sum can round to the largest value: the value below it, and three
// quarters of the gap between the two. A quarter of the gap rounds back.
TYPED_TEST(FloatingPathCostRangeTest, ASumThatRoundsToTheLargestValueThrows) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost below = std::nextafter(largest, Cost{0});
  const Cost gap = largest - below;
  const Cost most_of_gap = gap / 2 + gap / 4;
  volatile Cost rounds_up = below + most_of_gap;
  volatile Cost rounds_down = below + gap / 4;
  ASSERT_EQ(rounds_up, largest);
  ASSERT_EQ(rounds_down, below);
  SearchContext<Node, Cost> context;

  const auto reaches = Chain<Cost>({below, most_of_gap});
  EXPECT_THROW(Dijkstra::Search(reaches, context, Node{0}, Node{2}),
               InvalidArgumentError);
  EXPECT_THROW(
      AStar::Search(reaches, context, Node{0}, Node{2}, NoEstimate<Cost>),
      InvalidArgumentError);

  const auto stays_below = Chain<Cost>({below, static_cast<Cost>(gap / 4)});
  const auto dijkstra =
      Dijkstra::SearchWithResult(stays_below, context, Node{0}, Node{2});
  EXPECT_TRUE(dijkstra.found);
  EXPECT_EQ(dijkstra.total_cost, below);
  const auto astar = AStar::SearchWithResult(stays_below, context, Node{0},
                                             Node{2}, NoEstimate<Cost>);
  EXPECT_TRUE(astar.found);
  EXPECT_EQ(astar.total_cost, below);
}

// A sum past the largest finite value is refused. The second and the third
// graph hold the sum that lies half a gap past the largest value: it rounds
// to the IEEE infinity, and the largest value less its first cost rounds to
// its second cost, so a test of one cost against that difference lets it
// by. tests/fenv/overflow_flag_test.cpp searches the same graphs for the
// overflow flag.
TYPED_TEST(FloatingPathCostRangeTest, ASumPastTheLargestValueThrows) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost below = std::nextafter(largest, Cost{0});
  const Cost gap = largest - below;
  const Cost three_quarters = largest / 2 + largest / 4;
  SearchContext<Node, Cost> context;

  for (const auto& graph :
       {Chain<Cost>({three_quarters, three_quarters}),
        Chain<Cost>({static_cast<Cost>(gap + gap / 2), below}),
        Chain<Cost>({below, static_cast<Cost>(gap + gap / 2)})}) {
    EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{2}),
                 InvalidArgumentError);
    EXPECT_THROW(
        AStar::Search(graph, context, Node{0}, Node{2}, NoEstimate<Cost>),
        InvalidArgumentError);
  }
}

// A* adds a heuristic value to a path cost to order its open list. That sum
// is an estimate and not the cost of a path, so it stops at the largest
// finite value. tests/fenv/overflow_flag_test.cpp holds the test that the
// search forms no sum past it. A consistent heuristic
// may give a vertex that cannot reach the goal a value as large as it likes:
// vertex 3 is such a vertex in both graphs. In the second the two values add
// up to half a gap past the largest value, the sum that a test of one value
// against the largest value less the other lets by.
TYPED_TEST(FloatingPathCostRangeTest,
           TheSumOfAPathCostAndAnEstimateStopsAtTheLargestValue) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost below = std::nextafter(largest, Cost{0});
  const Cost gap = largest - below;
  struct Case {
    Cost to_dead_end;
    Cost estimate_of_dead_end;
  };
  for (const Case& c : {Case{largest / 4, largest},
                        Case{static_cast<Cost>(gap + gap / 2), below}}) {
    // 0 -> 3 is the way to the dead end, and 0 -> 2 the way to the goal
    Graph<Node, Cost> graph;
    graph.AddEdge(Node{0}, Node{3}, c.to_dead_end);
    graph.AddEdge(Node{0}, Node{2}, c.to_dead_end);
    const Cost estimate = c.estimate_of_dead_end;
    const auto heuristic = [estimate](Node from, Node) {
      return from.id == 3 ? estimate : Cost{0};
    };
    SearchContext<Node, Cost> context;

    const auto result = AStar::SearchWithResult(graph, context, Node{0},
                                                Node{2}, heuristic);
    EXPECT_TRUE(result.found);
    EXPECT_EQ(result.total_cost, c.to_dead_end);
    ASSERT_TRUE(context.HasSearchInfo(3));
    EXPECT_EQ(context.GetSearchInfo(3).GetFCost(), largest);
  }
}

// The test of a sum takes the value that stands for "not reached". A program
// may choose a value below the largest one of the type, or the IEEE
// infinity. With the IEEE infinity a path may cost the largest finite value;
// a sum past that value is refused, also where it would round back to it.
TYPED_TEST(FloatingPathCostRangeTest, TheTestOfASumTakesTheValueOfNotReached) {
  using Cost = TypeParam;
  using cost_checks::SumReaches;
  const Cost chosen = 1000;
  EXPECT_FALSE(SumReaches<Cost>(400, 400, chosen));
  EXPECT_FALSE(SumReaches<Cost>(0, 999, chosen));
  EXPECT_TRUE(SumReaches<Cost>(400, 600, chosen));
  EXPECT_TRUE(SumReaches<Cost>(600, 600, chosen));
  EXPECT_TRUE(SumReaches<Cost>(0, 1000, chosen));

  const Cost ieee = std::numeric_limits<Cost>::infinity();
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost half = largest / 2;
  const Cost below = std::nextafter(largest, Cost{0});
  const Cost gap = largest - below;
  EXPECT_FALSE(SumReaches<Cost>(half, half, ieee));
  EXPECT_FALSE(SumReaches<Cost>(largest, 0, ieee));
  EXPECT_FALSE(SumReaches<Cost>(below, gap, ieee));
  EXPECT_TRUE(SumReaches<Cost>(largest, gap / 4, ieee));
  EXPECT_TRUE(SumReaches<Cost>(largest, half, ieee));
  EXPECT_TRUE(SumReaches<Cost>(half, largest, ieee));
}

// ---------------------------------------------------------------------
// A value for "not reached" that the program chooses
// ---------------------------------------------------------------------
// CostTraits<char32_t>::infinity() is 1000 in this program, see the top of the
// file. The rule holds for that value: a path may cost 999 and no more.

TEST(ChosenInfinityTest, APathCostBelowTheChosenInfinityIsFound) {
  ASSERT_EQ(CostTraits<char32_t>::infinity(), char32_t{1000});
  const auto graph = Chain<char32_t>({400, 599});
  SearchContext<Node, char32_t> context;

  const auto dijkstra =
      Dijkstra::SearchWithResult(graph, context, Node{0}, Node{2});
  EXPECT_TRUE(dijkstra.found);
  EXPECT_EQ(dijkstra.total_cost, char32_t{999});

  const auto astar = AStar::SearchWithResult(graph, context, Node{0}, Node{2},
                                             NoEstimate<char32_t>);
  EXPECT_TRUE(astar.found);
  EXPECT_EQ(astar.total_cost, char32_t{999});
}

TEST(ChosenInfinityTest, APathCostThatReachesTheChosenInfinityThrows) {
  SearchContext<Node, char32_t> context;
  // One edge of the chosen value; two that add up to it; two that pass it
  for (const auto& graph :
       {Chain<char32_t>({1000, 0}), Chain<char32_t>({400, 600}),
        Chain<char32_t>({600, 600})}) {
    EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{2}),
                 InvalidArgumentError);
    EXPECT_THROW(
        AStar::Search(graph, context, Node{0}, Node{2}, NoEstimate<char32_t>),
        InvalidArgumentError);
  }
}

// The search adds the cost of an edge when it relaxes the edge. It stops at
// its goal, so an edge beyond the goal is not added.
TYPED_TEST(PathCostRangeTest, AnEdgeTheSearchDoesNotRelaxIsNotAdded) {
  using Cost = TypeParam;
  const Cost most = static_cast<Cost>(std::numeric_limits<Cost>::max() - 1);
  // 0 -> 1 is the search; 1 -> 2 -> 3 lies beyond the goal
  const auto graph = Chain<Cost>({Cost{1}, most, most});
  SearchContext<Node, Cost> context;

  const auto result =
      Dijkstra::SearchWithResult(graph, context, Node{0}, Node{1});
  EXPECT_TRUE(result.found);
  EXPECT_EQ(result.total_cost, Cost{1});
}

TYPED_TEST(PathCostRangeTest, TheMessageNamesTheVertex) {
  using Cost = TypeParam;
  const Cost most = static_cast<Cost>(std::numeric_limits<Cost>::max() - 1);
  const auto graph = Chain<Cost>({most, most});
  SearchContext<Node, Cost> context;
  try {
    Dijkstra::Search(graph, context, Node{0}, Node{2});
    FAIL() << "no exception";
  } catch (const InvalidArgumentError& error) {
    EXPECT_NE(std::string(error.what()).find("vertex 2"), std::string::npos)
        << error.what();
  }
  try {
    AStar::Search(graph, context, Node{0}, Node{2}, NoEstimate<Cost>);
    FAIL() << "no exception";
  } catch (const InvalidArgumentError& error) {
    EXPECT_NE(std::string(error.what()).find("vertex 2"), std::string::npos)
        << error.what();
  }
}

// A* adds a heuristic value to a path cost to order its open list. A
// consistent heuristic may give any value for a vertex that cannot reach
// the goal, so that sum is not an error: it stops at the largest value.
TYPED_TEST(PathCostRangeTest, TheEstimateOfAStarStopsAtTheLargestValue) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost far = static_cast<Cost>(largest / 2 + 10);

  // 0 -> 1 -> 2 is the path; 0 -> 3 is a dead end a long way off
  Graph<Node, Cost> graph;
  graph.AddEdge(Node{0}, Node{1}, Cost{1});
  graph.AddEdge(Node{1}, Node{2}, Cost{1});
  graph.AddEdge(Node{0}, Node{3}, far);
  const auto estimate = [far](Node from, Node) {
    return from.id == 3 ? far : Cost{0};
  };
  SearchContext<Node, Cost> context;

  const auto result = AStar::SearchWithResult(graph, context, Node{0}, Node{2},
                                              estimate);
  EXPECT_TRUE(result.found);
  EXPECT_EQ(result.total_cost, Cost{2});
  EXPECT_EQ(context.GetSearchInfo(3).GetGCost(), far);
  EXPECT_EQ(context.GetSearchInfo(3).GetHCost(), far);
  EXPECT_EQ(context.GetSearchInfo(3).GetFCost(), largest);

  const auto multi = AStar::SearchMultiGoal(
      graph, context, Node{0}, std::vector<Node>{Node{2}}, estimate);
  EXPECT_TRUE(multi.found);
  EXPECT_EQ(multi.total_cost, Cost{2});
  EXPECT_EQ(context.GetSearchInfo(3).GetHCost(), far);
  EXPECT_EQ(context.GetSearchInfo(3).GetFCost(), largest);
}

// BFS and DFS add no costs while they search. Their results hold the sum
// of the edge costs of the path, and an edge cost may be negative there.
TYPED_TEST(PathCostRangeTest, TheCostOfABfsOrDfsPathMayBeTheLargestValue) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost half = static_cast<Cost>(largest / 2);
  const auto graph = Chain<Cost>({half, static_cast<Cost>(half + 1)});
  SearchContext<Node, Cost> context;

  EXPECT_EQ(BFS::SearchWithResult(graph, context, Node{0}, Node{2}).total_cost,
            largest);
  EXPECT_EQ(DFS::SearchWithResult(graph, context, Node{0}, Node{2}).total_cost,
            largest);
}

TYPED_TEST(PathCostRangeTest, TheCostOfABfsOrDfsPathThatDoesNotFitThrows) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost half = static_cast<Cost>(largest / 2);
  // half + (half + 2) is one more than the largest value
  const auto graph = Chain<Cost>({half, static_cast<Cost>(half + 2)});
  SearchContext<Node, Cost> context;
  const std::vector<Node> goals{Node{2}};

  EXPECT_THROW(BFS::SearchWithResult(graph, context, Node{0}, Node{2}),
               InvalidArgumentError);
  EXPECT_THROW(DFS::SearchWithResult(graph, context, Node{0}, Node{2}),
               InvalidArgumentError);
  EXPECT_THROW(BFS::SearchMultiGoal(graph, context, Node{0}, goals),
               InvalidArgumentError);
  EXPECT_THROW(DFS::SearchMultiGoal(graph, context, Node{0}, goals),
               InvalidArgumentError);
  const SearchLimits limits = SearchLimits::MaxExpansions(100);
  EXPECT_THROW(BFS::SearchWithLimits(graph, context, Node{0}, Node{2}, limits),
               InvalidArgumentError);
  EXPECT_THROW(DFS::SearchWithLimits(graph, context, Node{0}, Node{2}, limits),
               InvalidArgumentError);

  // The search itself is sound: the path is there without its cost
  EXPECT_EQ(BFS::Search(graph, context, Node{0}, Node{2}).size(), 3u);
  Cost cost{};
  EXPECT_THROW(context.ReconstructPath(&graph, 2, cost), InvalidArgumentError);
  EXPECT_EQ(context.ReconstructPath(&graph, 2).size(), 3u);
}

// Counts the edges of a path and reads no edge cost, so a search with it
// forms no path cost. Only its result adds the costs up.
template <typename Cost>
struct CountsEdges
    : SearchStrategy<CountsEdges<Cost>, Node, Cost, DefaultIndexer<Node>> {
  using Base =
      SearchStrategy<CountsEdges<Cost>, Node, Cost, DefaultIndexer<Node>>;
  using vertex_iterator = typename Base::vertex_iterator;
  using SearchInfo = typename Base::SearchInfo;
  using Context = SearchContext<Node, Cost>;
  Cost GetPriorityImpl(const SearchInfo& info) const { return info.GetGCost(); }
  void InitializeVertexImpl(SearchInfo& info, vertex_iterator, vertex_iterator,
                            Context&) const {
    info.SetGCost(Cost{0});
  }
  bool RelaxVertexImpl(SearchInfo& current, SearchInfo& successor,
                       vertex_iterator, vertex_iterator, const Cost&,
                       Context&) const {
    const Cost edges = static_cast<Cost>(current.GetGCost() + 1);
    if (!(edges < successor.GetGCost())) return false;
    successor.SetGCost(edges);
    return true;
  }
  using Base::IsGoalReachedImpl;
  using Base::ProcessVertexImpl;
};

TYPED_TEST(PathCostRangeTest, TheCostOfAPathOfACallersStrategyThatDoesNotFitThrows) {
  using Cost = TypeParam;
  using Algorithm =
      SearchAlgorithm<CountsEdges<Cost>, Node, Cost, DefaultIndexer<Node>>;
  const Cost half = static_cast<Cost>(std::numeric_limits<Cost>::max() / 2);
  const auto graph = Chain<Cost>({half, static_cast<Cost>(half + 2)});
  const auto start = graph.FindVertex(0);
  const auto goal = graph.FindVertex(2);
  const CountsEdges<Cost> strategy;
  SearchContext<Node, Cost> context;

  EXPECT_EQ(Algorithm::Search(&graph, context, start, goal, strategy).size(),
            3u);
  EXPECT_THROW(
      Algorithm::SearchWithResult(&graph, context, start, goal, strategy),
      InvalidArgumentError);
  EXPECT_THROW(Algorithm::SearchWithLimits(&graph, context, start, goal,
                                           strategy,
                                           SearchLimits::MaxExpansions(100)),
               InvalidArgumentError);
  EXPECT_THROW(
      Algorithm::SearchMultiGoal(&graph, context, start, {goal}, strategy),
      InvalidArgumentError);
}

TEST(PathCostSumTest, ANegativeSumOfABfsPathThatDoesNotFitThrows) {
  const int smallest = std::numeric_limits<int>::min();
  SearchContext<Node, int> context;

  // -1073741824 twice is the smallest int
  const auto fits = Chain<int>({smallest / 2, smallest / 2});
  EXPECT_EQ(BFS::SearchWithResult(fits, context, Node{0}, Node{2}).total_cost,
            smallest);

  const auto below = Chain<int>({smallest / 2, smallest / 2 - 1});
  EXPECT_THROW(BFS::SearchWithResult(below, context, Node{0}, Node{2}),
               InvalidArgumentError);

  // A cost above the range and one below it, which add up within it
  const auto mixed = Chain<int>({2000000000, 2000000000, -2000000000});
  EXPECT_THROW(BFS::SearchWithResult(mixed, context, Node{0}, Node{3}),
               InvalidArgumentError)
      << "the costs are added from the first edge to the last";
}

// A floating-point sum has no value that wraps: nothing is checked
TEST(PathCostSumTest, AFloatingPointCostIsNotChecked) {
  const double big = std::numeric_limits<double>::max() / 4;
  const auto graph = Chain<double>({big, big});
  SearchContext<Node, double> context;
  const auto result =
      Dijkstra::SearchWithResult(graph, context, Node{0}, Node{2});
  EXPECT_TRUE(result.found);
  EXPECT_EQ(result.total_cost, big + big);
}

// ---------------------------------------------------------------------
// A null graph
// ---------------------------------------------------------------------

// The one test every entry point calls, asked directly: a search that skipped
// it would read through the null pointer
TEST(NullGraphTest, TheTestOfTheGraphPointerThrowsForNull) {
  const Graph<Node>* none = nullptr;
  EXPECT_THROW(traversal::RequireGraph(none), InvalidArgumentError);
  const Graph<Node> graph;
  EXPECT_NO_THROW(traversal::RequireGraph(&graph));
}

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

// Whether the search reached the goal does not matter. The context keeps
// what it holds, so a call with the graph gives the path after that.
TEST(NullGraphTest, ReconstructPathThrows) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 2.0);
  graph.AddVertex(Node{2});
  SearchContext<Node> context;
  ASSERT_TRUE(Dijkstra::SearchAll(graph, context, Node{0}));
  const Graph<Node>* none = nullptr;
  double cost = 5.0;
  for (const int64_t goal : {0, 1, 2}) {
    SCOPED_TRACE(goal);
    EXPECT_THROW(context.ReconstructPath(none, goal), InvalidArgumentError);
    EXPECT_THROW(context.ReconstructPath(none, goal, cost),
                 InvalidArgumentError);
  }
  EXPECT_EQ(cost, 5.0);
  EXPECT_EQ(context.ReconstructPath(&graph, 1, cost).size(), 2u);
  EXPECT_EQ(cost, 2.0);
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

// The library does not check the values of such a cost. That its comparator
// has the order reversed is tested all the same.
TEST(ReversedComparatorTest, ACostOfAClassTypeIsNoExcuse) {
  Graph<Node, Rank> graph;
  graph.AddEdge(Node{0}, Node{1}, Rank(3));
  SearchContext<Node, Rank> context;
  const auto reversed = [](const Rank& a, const Rank& b) { return b < a; };
  const auto no_estimate = [](Node, Node) { return Rank(0); };
  EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{1}, reversed),
               InvalidArgumentError);
  EXPECT_THROW(AStar::Search(graph, context, Node{0}, Node{1}, no_estimate,
                             reversed),
               InvalidArgumentError);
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
