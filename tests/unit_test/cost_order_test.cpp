/*
 * cost_order_test.cpp
 *
 * Are the conditions that docs/guides/advanced_features.md, "Custom
 * Comparators", states for a cost type enough for a shortest path? The test
 * takes every addition on three values that is commutative and associative
 * and leaves 0 unchanged, with every order in which costs can tie, keeps the
 * pairs that meet the conditions, and searches a small graph with every
 * choice of edge costs. The expected cost comes from trying every path.
 *
 * That holds for Dijkstra. On a finite set of values, the condition for A*
 * and the one that adding never gives a smaller cost make every path tie, so
 * a test of A* there could not fail. A* is tested with pairs of integers,
 * which have no largest value, under orders with ties and without.
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <type_traits>
#include <vector>

#include "gtest/gtest.h"

#include "graph/exceptions.hpp"
#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

namespace {

constexpr int kValues = 3;
constexpr int kInfinity = kValues;  // above every value

// The addition and the order under test
int g_sum[kValues + 1][kValues + 1];
int g_rank[kValues + 1];

struct SmallCost {
  int value;
  explicit SmallCost(int v = 0) : value(v) {}
  SmallCost operator+(const SmallCost& other) const {
    return SmallCost(g_sum[value][other.value]);
  }
  bool operator<(const SmallCost& other) const {
    return g_rank[value] < g_rank[other.value];
  }
};

// The names of the edges of a path, in their order. The shorter list is the
// better one. Adding in the other order gives another cost.
struct EdgeNames {
  std::string names;
  EdgeNames operator+(const EdgeNames& other) const {
    return EdgeNames{names + other.names};
  }
  bool operator<(const EdgeNames& other) const {
    return names.size() < other.names.size();
  }
};

}  // namespace

namespace xmotion {
template <>
struct CostTraits<EdgeNames> {
  static EdgeNames infinity() { return EdgeNames{std::string(100, '#')}; }
};

template <>
struct CostTraits<SmallCost> {
  static SmallCost infinity() { return SmallCost(kInfinity); }
};
}  // namespace xmotion

namespace {

struct Place {
  int64_t id;
};

// From 0 to 3, by 1, by 2, or by 1 and 2
constexpr int kEdges = 5;
constexpr int kFrom[kEdges] = {0, 0, 1, 1, 2};
constexpr int kTo[kEdges] = {1, 2, 2, 3, 3};

bool AdditionIsAssociative() {
  for (int a = 0; a < kValues; ++a)
    for (int b = 0; b < kValues; ++b)
      for (int c = 0; c < kValues; ++c)
        if (g_sum[g_sum[a][b]][c] != g_sum[a][g_sum[b][c]]) return false;
  return true;
}

// The two conditions of the guide that concern the addition. With `ties`
// false, the last one is asked only of an `a` that is smaller than `b`.
bool MeetsTheConditions(bool ties) {
  for (int a = 0; a < kValues; ++a)
    for (int c = 0; c < kValues; ++c) {
      if (g_rank[g_sum[a][c]] < g_rank[a]) return false;
      for (int b = 0; b < kValues; ++b) {
        const bool asked = ties ? g_rank[a] <= g_rank[b] : g_rank[a] < g_rank[b];
        if (asked && g_rank[g_sum[b][c]] < g_rank[g_sum[a][c]]) return false;
      }
    }
  return true;
}

int BestRank(const int (&cost)[kEdges]) {
  const auto rank = [&](int a, int b) { return g_rank[g_sum[a][b]]; };
  return std::min({rank(cost[0], cost[3]), rank(cost[1], cost[4]),
                   rank(g_sum[cost[0]][cost[2]], cost[4])});
}

struct Outcome {
  int pairs = 0;              // that meet the conditions
  int pairs_with_a_miss = 0;  // for which a search missed the best path
};

template <typename SearchEveryWay>
Outcome TryEveryPair(bool ties, SearchEveryWay misses) {
  Outcome outcome;
  for (int i = 0; i <= kValues; ++i) {
    g_sum[i][kInfinity] = g_sum[kInfinity][i] = kInfinity;
    g_sum[i][0] = g_sum[0][i] = i;
  }
  g_rank[kInfinity] = 100;
  for (int sums = 0; sums < 27; ++sums) {
    g_sum[1][1] = sums % 3;
    g_sum[1][2] = g_sum[2][1] = sums / 3 % 3;
    g_sum[2][2] = sums / 9;
    if (!AdditionIsAssociative()) continue;
    for (int ranks = 0; ranks < 27; ++ranks) {
      g_rank[0] = ranks % 3;
      g_rank[1] = ranks / 3 % 3;
      g_rank[2] = ranks / 9;
      if (!MeetsTheConditions(ties)) continue;
      ++outcome.pairs;
      if (misses()) ++outcome.pairs_with_a_miss;
    }
  }
  return outcome;
}

class CostOrderTest : public testing::Test {
 protected:
  CostOrderTest() {
    for (int64_t id = 0; id < 4; ++id) graph_.AddVertex(Place{id});
    for (int e = 0; e < kEdges; ++e) {
      graph_.AddEdge(Place{kFrom[e]}, Place{kTo[e]}, SmallCost(0));
    }
  }

  // Calls miss(costs) for every choice of edge costs until it returns true
  template <typename Miss>
  bool AnyChoiceOfCosts(Miss miss) {
    for (int choice = 0; choice < 243; ++choice) {
      int cost[kEdges];
      for (int e = 0, rest = choice; e < kEdges; ++e, rest /= 3) {
        cost[e] = rest % 3;
        graph_.GetVertex(kFrom[e])
            ->FindEdge(static_cast<int64_t>(kTo[e]))
            ->SetCost(SmallCost(cost[e]));
      }
      if (miss(cost)) return true;
    }
    return false;
  }

  bool DijkstraMisses() {
    return AnyChoiceOfCosts([this](const int(&cost)[kEdges]) {
      const auto result =
          Dijkstra::SearchWithResult(graph_, context_, Place{0}, Place{3});
      return !result.found ||
             g_rank[result.total_cost.value] != BestRank(cost);
    });
  }

  Graph<Place, SmallCost> graph_;
  SearchContext<Place, SmallCost> context_;
};

}  // namespace

TEST_F(CostOrderTest, TheConditionsAreEnoughForDijkstra) {
  const Outcome outcome =
      TryEveryPair(true, [this] { return DijkstraMisses(); });
  EXPECT_GT(outcome.pairs, 10);
  EXPECT_EQ(outcome.pairs_with_a_miss, 0);
}

// The condition has to speak of costs that tie: without that, there are
// cost types that meet it and for which Dijkstra misses the best path.
TEST_F(CostOrderTest, AConditionThatPassesOverTiesIsNotEnough) {
  const Outcome outcome =
      TryEveryPair(false, [this] { return DijkstraMisses(); });
  EXPECT_GT(outcome.pairs_with_a_miss, 0);
}

namespace {

// Two sums, compared in the way Order says
template <int Order>
struct PairCost {
  int first;
  int second;
  explicit PairCost(int f = 0, int s = 0) : first(f), second(s) {}
  PairCost operator+(const PairCost& other) const {
    return PairCost(first + other.first, second + other.second);
  }
  bool operator<(const PairCost& other) const {
    if (Order == 0) return first < other.first;  // costs that tie
    if (Order == 1) return first + second < other.first + other.second;
    return first != other.first ? first < other.first : second < other.second;
  }
};

}  // namespace

namespace xmotion {
template <int Order>
struct CostTraits<PairCost<Order>> {
  static PairCost<Order> infinity() { return PairCost<Order>(1000, 1000); }
};
}  // namespace xmotion

namespace {

// Every choice of four costs for the five edges, with every consistent
// heuristic made of the same four values that is zero at the goal
template <int Order>
void AStarFindsTheBestPath() {
  using Cost = PairCost<Order>;
  const Cost values[4] = {Cost(0, 0), Cost(0, 1), Cost(1, 0), Cost(1, 1)};
  Graph<Place, Cost> graph;
  for (int64_t id = 0; id < 4; ++id) graph.AddVertex(Place{id});
  for (int e = 0; e < kEdges; ++e) {
    graph.AddEdge(Place{kFrom[e]}, Place{kTo[e]}, Cost());
  }
  SearchContext<Place, Cost> context;
  int misses = 0;
  int searches_with_a_worse_path = 0;
  int searches_with_an_estimate = 0;
  for (int choice = 0; choice < 1024; ++choice) {
    Cost cost[kEdges];
    for (int e = 0, rest = choice; e < kEdges; ++e, rest /= 4) {
      cost[e] = values[rest % 4];
      graph.GetVertex(kFrom[e])
          ->FindEdge(static_cast<int64_t>(kTo[e]))
          ->SetCost(cost[e]);
    }
    const auto paths = {cost[0] + cost[3], cost[1] + cost[4],
                        cost[0] + cost[2] + cost[4]};
    const Cost best = std::min(paths);
    const bool one_is_worse = best < std::max(paths);
    for (int estimates = 0; estimates < 64; ++estimates) {
      const Cost h[4] = {values[estimates % 4], values[estimates / 4 % 4],
                         values[estimates / 16], Cost()};
      bool consistent = true;
      for (int e = 0; e < kEdges; ++e) {
        consistent = consistent && !(cost[e] + h[kTo[e]] < h[kFrom[e]]);
      }
      if (!consistent) continue;
      const auto result = AStar::SearchWithResult(
          graph, context, Place{0}, Place{3},
          [&h](const Place& from, const Place&) { return h[from.id]; });
      ASSERT_TRUE(result.found);
      if (best < result.total_cost) ++misses;
      if (one_is_worse) ++searches_with_a_worse_path;
      if (one_is_worse && Cost() < h[0]) ++searches_with_an_estimate;
    }
  }
  EXPECT_EQ(misses, 0);
  // There was a wrong path to find, also with an estimate that is not zero
  EXPECT_GT(searches_with_a_worse_path, 1000);
  EXPECT_GT(searches_with_an_estimate, 1000);
}

}  // namespace

TEST(CostOrderAStarTest, FindsTheBestPathWhereCostsTie) {
  AStarFindsTheBestPath<0>();
  AStarFindsTheBestPath<1>();
}

TEST(CostOrderAStarTest, FindsTheBestPathInALexicographicOrder) {
  AStarFindsTheBestPath<2>();
}

namespace {

// A cost whose operator+ is a member function without const. The searches
// add to a cost that is not const, so it works.
struct AddsWithoutConst {
  double value;
  AddsWithoutConst(double v = 0) : value(v) {}
  AddsWithoutConst operator+(const AddsWithoutConst& other) {
    return AddsWithoutConst(value + other.value);
  }
  bool operator<(const AddsWithoutConst& other) const {
    return value < other.value;
  }
};

}  // namespace

namespace xmotion {
template <>
struct CostTraits<AddsWithoutConst> {
  static AddsWithoutConst infinity() { return AddsWithoutConst(1e300); }
};
}  // namespace xmotion

TEST(CostThatDoesNotCommuteTest, ThePathCostIsAddedFromTheFirstEdgeToTheLast) {
  struct Spot {
    int64_t id;
  };
  Graph<Spot, EdgeNames> graph;
  graph.AddEdge(Spot{1}, Spot{2}, EdgeNames{"a"});
  graph.AddEdge(Spot{2}, Spot{3}, EdgeNames{"b"});
  graph.AddEdge(Spot{3}, Spot{4}, EdgeNames{"c"});
  SearchContext<Spot, EdgeNames> context;
  EXPECT_EQ(
      Dijkstra::SearchWithResult(graph, context, Spot{1}, Spot{4}).total_cost.names,
      "abc");
  EXPECT_EQ(BFS::SearchWithResult(graph, context, Spot{1}, Spot{4}).total_cost.names,
            "abc");
}

TEST(CostThatAddsWithoutConstTest, EverySearchAddsIt) {
  Graph<Place, AddsWithoutConst> graph;
  graph.AddEdge(Place{0}, Place{1}, 1.0);
  graph.AddEdge(Place{1}, Place{2}, 1.0);
  graph.AddEdge(Place{0}, Place{2}, 5.0);
  SearchContext<Place, AddsWithoutConst> context;
  const auto no_estimate = [](const Place&, const Place&) {
    return AddsWithoutConst(0);
  };
  const std::vector<Place> goals = {Place{2}};

  const auto dijkstra =
      Dijkstra::SearchWithResult(graph, context, Place{0}, Place{2});
  EXPECT_EQ(dijkstra.path.size(), 3u);
  EXPECT_EQ(dijkstra.total_cost.value, 2.0);
  EXPECT_EQ(Dijkstra::SearchMultiGoal(graph, context, Place{0}, goals)
                .total_cost.value, 2.0);
  EXPECT_EQ(AStar::SearchWithResult(graph, context, Place{0}, Place{2},
                                    no_estimate).total_cost.value, 2.0);
  EXPECT_EQ(AStar::SearchMultiGoal(graph, context, Place{0}, goals,
                                   no_estimate).total_cost.value, 2.0);
  EXPECT_EQ(BFS::SearchWithResult(graph, context, Place{0}, Place{2})
                .total_cost.value, 5.0);
  EXPECT_TRUE(
      DFS::SearchWithResult(graph, context, Place{0}, Place{2}).found);
}

namespace {

// A comparator that takes its costs by a deduced reference, as the lambda
// [](auto& a, auto& b) does. It takes any object that has a name.
struct LessByDeducedReference {
  template <typename A, typename B>
  bool operator()(A& a, B& b) const {
    return a < b;
  }
};

}  // namespace

TEST(ComparatorByDeducedReferenceTest, EverySearchTakesIt) {
  Graph<Place, double> graph;
  graph.AddEdge(Place{0}, Place{1}, 1.0);
  graph.AddEdge(Place{1}, Place{2}, 1.0);
  graph.AddEdge(Place{0}, Place{2}, 5.0);
  SearchContext<Place, double> context;
  const auto no_estimate = [](const Place&, const Place&) { return 0.0; };
  const LessByDeducedReference less{};

  const auto astar = AStar::Search(graph, context, Place{0}, Place{2},
                                   no_estimate, less);
  EXPECT_EQ(astar.size(), 3u);

  using Indexer = DefaultIndexer<Place>;
  const auto strategy = MakeDijkstraStrategy<Place, double, Indexer>(less);
  const auto& searched = graph;
  const auto dijkstra =
      SearchAlgorithm<typename std::decay<decltype(strategy)>::type, Place,
                      double, Indexer>::Search(&searched, context,
                                               searched.FindVertex(0),
                                               searched.FindVertex(2),
                                               strategy);
  EXPECT_EQ(dijkstra.size(), 3u);
}

namespace {

// A comparator that takes both costs as one deduced type, so both have to
// be const or neither
struct LessByOneDeducedType {
  template <typename T>
  bool operator()(T& a, T& b) const {
    return a < b;
  }
};

}  // namespace

TEST(ComparatorByDeducedReferenceTest, BothCostsAreConstOrNeitherIs) {
  Graph<Place, double> graph;
  graph.AddEdge(Place{0}, Place{1}, 1.0);
  graph.AddEdge(Place{1}, Place{2}, 1.0);
  graph.AddEdge(Place{0}, Place{2}, 5.0);
  graph.AddEdge(Place{0}, Place{3}, 7.0);
  SearchContext<Place, double> context;
  const auto no_estimate = [](const Place&, const Place&) { return 0.0; };
  const LessByOneDeducedType less{};

  EXPECT_EQ(AStar::Search(graph, context, Place{0}, Place{2}, no_estimate,
                          less).size(), 3u);
  const std::vector<Place> goals = {Place{3}, Place{2}};
  const auto nearest = AStar::SearchMultiGoal(graph, context, Place{0}, goals,
                                              no_estimate, less);
  EXPECT_EQ(nearest.goal_index, 1u);
  EXPECT_EQ(nearest.total_cost, 2.0);
}

namespace {

// A cost whose infinity() returns an object that converts to a reference
// into itself. The cost it refers to is spoilt when the object goes away.
struct Fee {
  double value;
  Fee(double v = 0) : value(v) {}
  Fee operator+(const Fee& other) const { return Fee(value + other.value); }
  bool operator<(const Fee& other) const { return value < other.value; }
};

struct LargestFee {
  static Fee held;
  LargestFee() { held = Fee(1e300); }
  LargestFee(const LargestFee&) { held = Fee(1e300); }
  ~LargestFee() { held = Fee(-1.0); }
  operator const Fee&() const { return held; }
};
Fee LargestFee::held;

}  // namespace

namespace xmotion {
template <>
struct CostTraits<Fee> {
  static LargestFee infinity() { return LargestFee(); }
};

// A number with a limit of the program's own, given as another number.
// wchar_t is never another name for a type of another test's costs, and no
// other test may have a cost of it.
template <>
struct CostTraits<wchar_t> {
  static float infinity() { return 1e9f; }
};
}  // namespace xmotion

TEST(InfinityOfAnotherTypeTest, AnObjectThatConvertsIsReadWhileItLives) {
  Graph<Place, Fee> graph;
  graph.AddEdge(Place{0}, Place{1}, 1.0);
  graph.AddEdge(Place{1}, Place{2}, 1.0);
  SearchContext<Place, Fee> context;
  EXPECT_EQ(Dijkstra::Search(graph, context, Place{0}, Place{2}).size(), 3u);
  EXPECT_EQ(AStar::Search(graph, context, Place{0}, Place{2},
                          [](const Place&, const Place&) { return Fee(0); })
                .size(), 3u);
}

// A float does not hold every integer past 2^24, so a cost that went through
// the type of infinity() would come back as another
TEST(InfinityOfAnotherTypeTest, ACostOfANumberKeepsItsValue) {
  if (std::numeric_limits<wchar_t>::digits < 31) {
    GTEST_SKIP() << "wchar_t does not hold the costs of this test";
  }
  const auto cost = [](long value) { return static_cast<wchar_t>(value); };
  const long large = (1L << 24) + 1;
  Graph<Place, wchar_t> graph;
  graph.AddEdge(Place{0}, Place{1}, cost(large));
  graph.AddEdge(Place{1}, Place{2}, cost(2));
  SearchContext<Place, wchar_t> context;
  const auto result =
      Dijkstra::SearchWithResult(graph, context, Place{0}, Place{2});
  EXPECT_TRUE(result.found);
  EXPECT_EQ(static_cast<long>(context.GetGCost(1)), large);
  EXPECT_EQ(static_cast<long>(context.GetGCost(2)), large + 2);

  // The limit still holds
  graph.AddEdge(Place{2}, Place{3}, cost(1000000000));
  EXPECT_THROW(Dijkstra::Search(graph, context, Place{0}, Place{3}),
               InvalidArgumentError);
}

namespace {

// The arrival time after an edge, as a function of the time before it:
// `slow` times that time, and `wait` more. A sum is the first function and
// then the second, so its order matters.
struct TravelTime {
  double slow;
  double wait;
  TravelTime() : slow(1.0), wait(0.0) {}
  TravelTime(double s, double w) : slow(s), wait(w) {}
  TravelTime operator+(const TravelTime& next) const {
    return TravelTime(next.slow * slow, next.slow * wait + next.wait);
  }
  bool operator<(const TravelTime& other) const { return wait < other.wait; }
};

}  // namespace

namespace xmotion {
template <>
struct CostTraits<TravelTime> {
  static TravelTime infinity() { return TravelTime(1.0, 1e9); }
};
}  // namespace xmotion

// Over 1 the time is 1 and then three times that; over 2 it is 0 and then 2.
// With the edge in front of the path, the sums would be 1 and 6.
TEST(CostSumOrderTest, DijkstraAddsAnEdgeAfterThePath) {
  Graph<Place, TravelTime> graph;
  graph.AddEdge(Place{0}, Place{1}, TravelTime(1.0, 1.0));
  graph.AddEdge(Place{1}, Place{3}, TravelTime(3.0, 0.0));
  graph.AddEdge(Place{0}, Place{2}, TravelTime(3.0, 0.0));
  graph.AddEdge(Place{2}, Place{3}, TravelTime(1.0, 2.0));
  SearchContext<Place, TravelTime> context;
  const auto result =
      Dijkstra::SearchWithResult(graph, context, Place{0}, Place{3});
  ASSERT_EQ(result.path.size(), 3u);
  EXPECT_EQ(result.path[1].id, 2);
  EXPECT_EQ(result.total_cost.wait, 2.0);
}

// 1 and 2^100 give 2^100 after the rounding, and less 2^100 that is 0. From
// the last edge to the first the sum is 1. BFS reads no cost, so an edge may
// have a negative one.
TEST(CostSumOrderTest, AFloatingPointCostIsAddedFromTheFirstEdgeToTheLast) {
  const double large = std::ldexp(1.0, 100);
  Graph<Place, float> floats;
  floats.AddEdge(Place{0}, Place{1}, 1.0f);
  floats.AddEdge(Place{1}, Place{2}, static_cast<float>(large));
  floats.AddEdge(Place{2}, Place{3}, static_cast<float>(-large));
  Graph<Place, double> doubles;
  doubles.AddEdge(Place{0}, Place{1}, 1.0);
  doubles.AddEdge(Place{1}, Place{2}, large);
  doubles.AddEdge(Place{2}, Place{3}, -large);
  SearchContext<Place, float> of_floats;
  SearchContext<Place, double> of_doubles;
  const auto one = BFS::SearchWithResult(floats, of_floats, Place{0}, Place{3});
  const auto two =
      BFS::SearchWithResult(doubles, of_doubles, Place{0}, Place{3});
  ASSERT_EQ(one.path.size(), 4u);
  ASSERT_EQ(two.path.size(), 4u);
  EXPECT_EQ(one.total_cost, 0.0f);
  EXPECT_EQ(two.total_cost, 0.0);
}

// The priority in A* is the cost of the path and then the estimate. A path
// of time 1 and an estimate of three times that give 3, and 1 the other way.
TEST(CostSumOrderTest, AStarAddsTheEstimateAfterThePath) {
  Graph<Place, TravelTime> graph;
  graph.AddEdge(Place{0}, Place{1}, TravelTime(1.0, 1.0));
  SearchContext<Place, TravelTime> context;
  AStar::Search(graph, context, Place{0}, Place{1},
                [](const Place& from, const Place&) {
                  return from.id == 1 ? TravelTime(3.0, 0.0) : TravelTime();
                });
  EXPECT_EQ(context.GetSearchInfo(1).GetFCost<TravelTime>().wait, 3.0);
}
