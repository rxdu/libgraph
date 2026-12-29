/*
 * cost_order_test.cpp
 *
 * Are the conditions that docs/guides/advanced_features.md, "Custom
 * Comparators", states for a cost type enough for a shortest path? The test
 * takes every addition on three values that is commutative and associative
 * and leaves 0 unchanged, with every order in which costs can tie, keeps the
 * pairs that meet the conditions, and searches a small graph with every
 * choice of edge costs. The expected cost comes from trying every path.
 */

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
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

}  // namespace

namespace xmotion {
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

// The condition of the guide on the values a heuristic returns
bool HeuristicValuesKeepAnOrder() {
  for (int a = 0; a < kValues; ++a)
    for (int b = 0; b < kValues; ++b)
      for (int h = 0; h < kValues; ++h)
        if (g_rank[a] < g_rank[b] && g_rank[g_sum[a][h]] >= g_rank[g_sum[b][h]])
          return false;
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
Outcome TryEveryPair(bool ties, bool heuristic, SearchEveryWay misses) {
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
      if (heuristic && !HeuristicValuesKeepAnOrder()) continue;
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

  // With every consistent heuristic that is 0 at the goal
  bool AStarMisses() {
    return AnyChoiceOfCosts([this](const int(&cost)[kEdges]) {
      for (int choice = 0; choice < 27; ++choice) {
        const int h[4] = {choice % 3, choice / 3 % 3, choice / 9, 0};
        bool consistent = true;
        for (int e = 0; e < kEdges; ++e) {
          consistent = consistent && g_rank[h[kFrom[e]]] <=
                                         g_rank[g_sum[cost[e]][h[kTo[e]]]];
        }
        if (!consistent) continue;
        const auto result = AStar::SearchWithResult(
            graph_, context_, Place{0}, Place{3},
            [&h](const Place& from, const Place&) {
              return SmallCost(h[from.id]);
            });
        if (!result.found ||
            g_rank[result.total_cost.value] != BestRank(cost)) {
          return true;
        }
      }
      return false;
    });
  }

  Graph<Place, SmallCost> graph_;
  SearchContext<Place, SmallCost> context_;
};

}  // namespace

TEST_F(CostOrderTest, TheConditionsAreEnoughForDijkstra) {
  const Outcome outcome =
      TryEveryPair(true, false, [this] { return DijkstraMisses(); });
  EXPECT_GT(outcome.pairs, 10);
  EXPECT_EQ(outcome.pairs_with_a_miss, 0);
}

TEST_F(CostOrderTest, TheConditionsAreEnoughForAStar) {
  const Outcome outcome =
      TryEveryPair(true, true, [this] { return AStarMisses(); });
  EXPECT_GT(outcome.pairs, 5);
  EXPECT_EQ(outcome.pairs_with_a_miss, 0);
}

// The condition has to speak of costs that tie: without that, there are
// cost types that meet it and for which Dijkstra misses the best path.
TEST_F(CostOrderTest, AConditionThatPassesOverTiesIsNotEnough) {
  const Outcome outcome =
      TryEveryPair(false, false, [this] { return DijkstraMisses(); });
  EXPECT_GT(outcome.pairs_with_a_miss, 0);
}
