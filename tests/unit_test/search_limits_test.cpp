/*
 * search_limits_test.cpp
 *
 * What SearchLimits means to the four searches: a limit that is not set, a
 * limit of zero, and the start vertex, which every search expands before it
 * asks its limits. docs/adr/0017 holds the decision, and docs/adr/0028 the
 * one on a negative limit.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

namespace {

struct Node {
  int64_t id;
};

using Context = SearchContext<Node>;
using Result = PathResult<Node, double>;
using Indexer = DefaultIndexer<Node>;

double ZeroHeuristic(Node, Node) { return 0.0; }

// A heuristic that takes longer than a timeout of one millisecond
double SlowHeuristic(Node, Node) {
  std::this_thread::sleep_for(std::chrono::milliseconds(5));
  return 0.0;
}

// The four searches under one signature
struct LimitedSearch {
  std::string name;
  std::function<Result(const Graph<Node>&, Context&, int64_t, int64_t,
                       const SearchLimits&)>
      run;
};

template <typename Heuristic>
Result RunAStar(const Graph<Node>& graph, Context& context, int64_t start,
                int64_t goal, const SearchLimits& limits, Heuristic heuristic) {
  auto strategy = MakeAStarStrategy<Node, double, Indexer>(heuristic);
  return SearchAlgorithm<decltype(strategy), Node, double, Indexer>::
      SearchWithLimits(&graph, context, graph.FindVertex(start),
                       graph.FindVertex(goal), strategy, limits);
}

std::vector<LimitedSearch> Searches() {
  return {
      {"BFS",
       [](const Graph<Node>& graph, Context& context, int64_t start,
          int64_t goal, const SearchLimits& limits) {
         return BFS::SearchWithLimits(graph, context, start, goal, limits);
       }},
      {"DFS",
       [](const Graph<Node>& graph, Context& context, int64_t start,
          int64_t goal, const SearchLimits& limits) {
         return DFS::SearchWithLimits(graph, context, start, goal, limits);
       }},
      {"Dijkstra",
       [](const Graph<Node>& graph, Context& context, int64_t start,
          int64_t goal, const SearchLimits& limits) {
         auto strategy = MakeDijkstraStrategy<Node, double, Indexer>();
         return SearchAlgorithm<decltype(strategy), Node, double, Indexer>::
             SearchWithLimits(&graph, context, graph.FindVertex(start),
                              graph.FindVertex(goal), strategy, limits);
       }},
      {"AStar",
       [](const Graph<Node>& graph, Context& context, int64_t start,
          int64_t goal, const SearchLimits& limits) {
         return RunAStar(graph, context, start, goal, limits, ZeroHeuristic);
       }},
  };
}

// 0 -> 1 -> ... -> last
Graph<Node> Chain(int64_t last) {
  Graph<Node> graph;
  for (int64_t i = 0; i < last; ++i) {
    graph.AddEdge(Node{i}, Node{i + 1}, 1.0);
  }
  return graph;
}

SearchLimits BothLimits(std::size_t expansions, std::size_t ms) {
  SearchLimits limits;
  limits.max_expansions = expansions;
  limits.timeout_ms = ms;
  return limits;
}

TEST(SearchLimitsTest, ALimitThatIsNotSetHoldsNoLimit) {
  const std::size_t largest = std::numeric_limits<std::size_t>::max();
  EXPECT_EQ(static_cast<std::size_t>(SearchLimits::kNoLimit), largest);

  const SearchLimits none;
  EXPECT_EQ(none.max_expansions, largest);
  EXPECT_EQ(none.timeout_ms, largest);
  EXPECT_FALSE(none.HasLimits());
  EXPECT_FALSE(SearchLimits::Unlimited().HasLimits());

  const SearchLimits expansions = SearchLimits::MaxExpansions(7);
  EXPECT_EQ(expansions.max_expansions, 7u);
  EXPECT_EQ(expansions.timeout_ms, largest);
  EXPECT_TRUE(expansions.HasLimits());

  const SearchLimits timeout = SearchLimits::Timeout(7);
  EXPECT_EQ(timeout.max_expansions, largest);
  EXPECT_EQ(timeout.timeout_ms, 7u);
  EXPECT_TRUE(timeout.HasLimits());

  // Zero is a limit
  EXPECT_TRUE(SearchLimits::MaxExpansions(0).HasLimits());
  EXPECT_TRUE(SearchLimits::Timeout(0).HasLimits());
  SearchLimits assigned;
  assigned.timeout_ms = 0;
  EXPECT_TRUE(assigned.HasLimits());
}

// Each signed integer type, at the values next to zero and at its ends
template <typename Integer>
void ExpectNegativeIsZero() {
  const Integer least = std::numeric_limits<Integer>::min();
  const Integer largest = std::numeric_limits<Integer>::max();
  for (const Integer negative : {least, static_cast<Integer>(-1)}) {
    EXPECT_EQ(SearchLimits::Timeout(negative).timeout_ms, 0u);
    EXPECT_EQ(SearchLimits::MaxExpansions(negative).max_expansions, 0u);
    EXPECT_TRUE(SearchLimits::Timeout(negative).HasLimits());
    EXPECT_TRUE(SearchLimits::MaxExpansions(negative).HasLimits());
  }
  for (const Integer kept : {Integer{0}, Integer{1}, largest}) {
    const std::size_t limit = static_cast<std::size_t>(kept);
    EXPECT_EQ(SearchLimits::Timeout(kept).timeout_ms, limit);
    EXPECT_EQ(SearchLimits::MaxExpansions(kept).max_expansions, limit);
  }
  // A factory sets its own limit only
  const std::size_t unset = SearchLimits::kNoLimit;
  EXPECT_EQ(SearchLimits::Timeout(least).max_expansions, unset);
  EXPECT_EQ(SearchLimits::MaxExpansions(least).timeout_ms, unset);
}

TEST(SearchLimitsTest, ANegativeLimitIsALimitOfZero) {
  ExpectNegativeIsZero<signed char>();
  ExpectNegativeIsZero<short>();
  ExpectNegativeIsZero<int>();
  ExpectNegativeIsZero<long>();
  ExpectNegativeIsZero<long long>();
}

TEST(SearchLimitsTest, ADeadlineThatHasPassedStopsTheSearchAfterItsStart) {
  const Graph<Node> graph = Chain(300);
  const std::chrono::milliseconds deadline(1000);
  const std::chrono::milliseconds now(1005);
  for (const LimitedSearch& search : Searches()) {
    for (const SearchLimits& limits :
         {SearchLimits::Timeout((deadline - now).count()),
          SearchLimits::Timeout(-1), SearchLimits::MaxExpansions(-1)}) {
      Context context;
      const Result result = search.run(graph, context, 0, 300, limits);
      EXPECT_FALSE(result.found) << search.name;
      EXPECT_TRUE(result.limit_reached) << search.name;
      EXPECT_EQ(result.nodes_expanded, 1u) << search.name;
    }
  }
}

// The forms of the call that compiled before the factories had a form for a
// signed integer: each means what it did
enum Budget { kFast = 20 };
struct Parameter {
  int value;
  operator int() const { return value; }
};
struct Packed {
  unsigned ms : 12;
};

TEST(SearchLimitsTest, OtherArgumentsOfAFactoryKeepTheirMeaning) {
  EXPECT_FALSE(SearchLimits::Timeout(SearchLimits::kNoLimit).HasLimits());
  EXPECT_FALSE(SearchLimits::MaxExpansions(SearchLimits::kNoLimit).HasLimits());
  const std::size_t largest = std::numeric_limits<std::size_t>::max();
  EXPECT_EQ(SearchLimits::Timeout(largest).timeout_ms, largest);
  EXPECT_EQ(SearchLimits::Timeout(7u).timeout_ms, 7u);
  EXPECT_EQ(SearchLimits::Timeout(kFast).timeout_ms, 20u);
  EXPECT_EQ(SearchLimits::Timeout(12.0).timeout_ms, 12u);
  EXPECT_EQ(SearchLimits::Timeout({}).timeout_ms, 0u);
  std::atomic<int> atomic(5);
  EXPECT_EQ(SearchLimits::Timeout(atomic).timeout_ms, 5u);
  EXPECT_EQ(SearchLimits::Timeout(Parameter{50}).timeout_ms, 50u);
  Packed packed;
  packed.ms = 50;
  EXPECT_EQ(SearchLimits::Timeout(packed.ms).timeout_ms, 50u);
  EXPECT_EQ(SearchLimits::Timeout(true).timeout_ms, 1u);
  EXPECT_EQ(SearchLimits::Timeout('a').timeout_ms, 97u);
  SearchLimits (*factory)(std::size_t) = &SearchLimits::Timeout;
  EXPECT_EQ(factory(5).timeout_ms, 5u);
}

TEST(SearchLimitsTest, WithNoLimitASearchRunsToItsGoal) {
  const Graph<Node> graph = Chain(250);
  for (const LimitedSearch& search : Searches()) {
    Context context;
    const Result result =
        search.run(graph, context, 0, 250, SearchLimits::Unlimited());
    EXPECT_TRUE(result.found) << search.name;
    EXPECT_FALSE(result.limit_reached) << search.name;
    EXPECT_EQ(result.path.size(), 251u) << search.name;
  }
}

// No expansion, or no time, is left: the search expands its start and stops
TEST(SearchLimitsTest, ALimitOfZeroStopsTheSearchAfterItsStart) {
  const Graph<Node> graph = Chain(100);
  const std::vector<std::pair<std::string, SearchLimits>> zero_limits = {
      {"no expansions", SearchLimits::MaxExpansions(0)},
      {"no time", SearchLimits::Timeout(0)},
      {"neither", BothLimits(0, 0)},
      {"no expansions, some time", BothLimits(0, 60000)},
      {"no time, some expansions", BothLimits(50, 0)},
  };
  for (const LimitedSearch& search : Searches()) {
    for (const auto& limits : zero_limits) {
      Context context;
      const Result result = search.run(graph, context, 0, 100, limits.second);
      const std::string what = search.name + ", " + limits.first;
      EXPECT_FALSE(result.found) << what;
      EXPECT_TRUE(result.limit_reached) << what;
      EXPECT_TRUE(result.path.empty()) << what;
      EXPECT_EQ(result.nodes_expanded, 1u) << what;
    }
  }
}

TEST(SearchLimitsTest, AGoalNextToTheStartIsNotReachedWithALimitOfZero) {
  const Graph<Node> graph = Chain(1);
  for (const LimitedSearch& search : Searches()) {
    Context context;
    const Result result =
        search.run(graph, context, 0, 1, SearchLimits::MaxExpansions(0));
    EXPECT_FALSE(result.found) << search.name;
    EXPECT_TRUE(result.limit_reached) << search.name;
    EXPECT_EQ(result.nodes_expanded, 1u) << search.name;
  }
}

// A search that has no vertex left to expand was not stopped by its limits,
// whatever they are: the goal cannot be reached, and the result says that.
// The start has no edge, so the one expansion a limit of zero leaves is the
// whole search.
TEST(SearchLimitsTest, ASearchWithNothingLeftToExpandDoesNotReportALimitOfZero) {
  Graph<Node> graph;
  graph.AddVertex(Node{0});
  graph.AddVertex(Node{1});
  for (const LimitedSearch& search : Searches()) {
    for (const SearchLimits& limits :
         {SearchLimits::MaxExpansions(0), SearchLimits::Timeout(0),
          BothLimits(0, 0)}) {
      Context context;
      const Result result = search.run(graph, context, 0, 1, limits);
      EXPECT_FALSE(result.found) << search.name;
      EXPECT_FALSE(result.limit_reached) << search.name;
      EXPECT_TRUE(result.path.empty()) << search.name;
      EXPECT_EQ(result.nodes_expanded, 1u) << search.name;
    }
  }
}

// The same at a limit above zero: the search expands every vertex it can
// reach, which is exactly as many as the limit allows, and then has none left
TEST(SearchLimitsTest, ASearchThatEndsAtItsLastAllowedExpansionReportsNoLimit) {
  Graph<Node> graph = Chain(2);
  graph.AddVertex(Node{9});
  for (const LimitedSearch& search : Searches()) {
    Context context;
    const Result result =
        search.run(graph, context, 0, 9, SearchLimits::MaxExpansions(3));
    EXPECT_FALSE(result.found) << search.name;
    EXPECT_FALSE(result.limit_reached) << search.name;
    EXPECT_EQ(result.nodes_expanded, 3u) << search.name;
  }
}

// The start is expanded whatever the limits, so a start that is the goal is
// found with any of them
TEST(SearchLimitsTest, AStartThatIsTheGoalIsFoundWithAnyLimit) {
  const Graph<Node> graph = Chain(3);
  for (const LimitedSearch& search : Searches()) {
    for (const SearchLimits& limits :
         {SearchLimits::MaxExpansions(0), SearchLimits::Timeout(0),
          BothLimits(0, 0), SearchLimits::MaxExpansions(1)}) {
      Context context;
      const Result result = search.run(graph, context, 2, 2, limits);
      EXPECT_TRUE(result.found) << search.name;
      EXPECT_FALSE(result.limit_reached) << search.name;
      ASSERT_EQ(result.path.size(), 1u) << search.name;
      EXPECT_EQ(result.path[0].id, 2) << search.name;
      EXPECT_EQ(result.nodes_expanded, 1u) << search.name;
    }
  }
}

// The timeout has passed before the search first asks: its heuristic takes
// 5 ms for the start, and the timeout is 1 ms. The start is the goal and is
// found, as BFS and DFS find it.
TEST(SearchLimitsTest, AStarExpandsItsStartAfterASlowHeuristic) {
  const Graph<Node> graph = Chain(3);
  Context context;
  const Result result =
      RunAStar(graph, context, 2, 2, SearchLimits::Timeout(1), SlowHeuristic);
  EXPECT_TRUE(result.found);
  EXPECT_FALSE(result.limit_reached);
  EXPECT_EQ(result.path.size(), 1u);
}

// The count of expansions a limit allows is unchanged for a limit above 0
TEST(SearchLimitsTest, ALimitAboveZeroAllowsThatManyExpansions) {
  const Graph<Node> graph = Chain(100);
  for (const LimitedSearch& search : Searches()) {
    for (std::size_t limit : {1u, 2u, 10u}) {
      Context context;
      const Result result = search.run(graph, context, 0, 100,
                                       SearchLimits::MaxExpansions(limit));
      EXPECT_FALSE(result.found) << search.name << " " << limit;
      EXPECT_TRUE(result.limit_reached) << search.name << " " << limit;
      EXPECT_EQ(result.nodes_expanded, limit) << search.name << " " << limit;
    }
  }
}

}  // namespace
