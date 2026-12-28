/*
 * caller_namespace_test.cpp
 *
 * Description: A caller's namespace may hold functions with the names of
 * the library's own helpers, such as get_ptr() or IsInfinite(). A call the
 * library makes without a namespace would find them by the type of its
 * argument and run the caller's function in place of its own. The tests
 * build a graph and run the searches over a state type and a cost type
 * whose namespace has one such function for each helper of the library,
 * and require that none of them is called.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cstdint>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/tree.hpp"

namespace caller_namespace_test {

// Counts the calls the library made to a function of this namespace
int calls_of_the_callers_functions = 0;

struct Handle {
  int64_t id;
};

// The other two members the default indexer reads
struct HandleWithIdUnderscore {
  int64_t id_;
};

struct HandleWithGetId {
  int64_t value;
  int64_t GetId() const { return value; }
};

struct Cost {
  double value = 0.0;

  Cost() = default;
  explicit Cost(double v) : value(v) {}

  bool operator<(const Cost& other) const { return value < other.value; }
  bool operator==(const Cost& other) const { return value == other.value; }
  Cost operator+(const Cost& other) const { return Cost(value + other.value); }
};

// The caller's functions. Each has the name of a helper of the library and
// takes the caller's own type, so it is the better match wherever the
// library calls the name without its namespace. Each answer is the one
// that would change what the library does.

Handle* get_ptr(Handle&) {
  ++calls_of_the_callers_functions;
  static Handle decoy{999};
  return &decoy;
}
const Handle* get_ptr(const Handle&) {
  ++calls_of_the_callers_functions;
  static const Handle decoy{999};
  return &decoy;
}

HandleWithIdUnderscore* get_ptr(HandleWithIdUnderscore&) {
  ++calls_of_the_callers_functions;
  static HandleWithIdUnderscore decoy{999};
  return &decoy;
}
HandleWithGetId* get_ptr(HandleWithGetId&) {
  ++calls_of_the_callers_functions;
  static HandleWithGetId decoy{999};
  return &decoy;
}

bool IsNaN(const Cost&) { return ++calls_of_the_callers_functions > 0; }
bool IsInfinite(const Cost&) { return ++calls_of_the_callers_functions > 0; }
bool IsNegativeOrNaN(const Cost&) {
  return ++calls_of_the_callers_functions > 0;
}
bool IsUsableEdgeCost(const Cost&) {
  return ++calls_of_the_callers_functions < 0;
}
bool IsFinite(const Cost&) { return ++calls_of_the_callers_functions < 0; }
bool IsNonNegative(const Cost&) {
  return ++calls_of_the_callers_functions < 0;
}
bool SumReaches(const Cost&, const Cost&, const Cost&) {
  return ++calls_of_the_callers_functions > 0;
}
bool SumPassesLargest(const Cost&, const Cost&) {
  return ++calls_of_the_callers_functions > 0;
}
bool SumOutOfRange(const Cost&, const Cost&) {
  return ++calls_of_the_callers_functions > 0;
}
Cost SumAsStored(const Cost&, const Cost&) {
  ++calls_of_the_callers_functions;
  return Cost(-1.0);
}
Cost SaturatingSum(const Cost&, const Cost&) {
  ++calls_of_the_callers_functions;
  return Cost(-1.0);
}
void AssertValidEdgeCost(const Cost&, const char* = nullptr) {
  ++calls_of_the_callers_functions;
}
void AssertValidHeuristic(const Cost&, const char* = nullptr) {
  ++calls_of_the_callers_functions;
}
void AssertValidGCost(const Cost&, const char* = nullptr) {
  ++calls_of_the_callers_functions;
}
void AssertCostNotOverflowed(const Cost&, const char* = nullptr) {
  ++calls_of_the_callers_functions;
}
void RequireGraph(const xmotion::Graph<Handle, Cost>*) {
  ++calls_of_the_callers_functions;
}

// The two functions that make a strategy are templates called with their
// arguments named, which a function that is no template cannot match. A
// template of the same form beside the cost type makes such a call
// ambiguous, so this file compiles only if the library names its namespace.
template <typename State, typename Transition, typename StateIndexer,
          typename Comparator>
xmotion::DijkstraStrategy<State, Transition, StateIndexer, Comparator>
MakeDijkstraStrategy(const Comparator& comparator) {
  ++calls_of_the_callers_functions;
  return xmotion::DijkstraStrategy<State, Transition, StateIndexer,
                                   Comparator>(comparator);
}
template <typename State, typename Transition, typename StateIndexer,
          typename Heuristic, typename Comparator>
xmotion::AStarStrategy<State, Transition, StateIndexer, Heuristic, Comparator>
MakeAStarStrategy(const Heuristic& heuristic, const Comparator& comparator) {
  ++calls_of_the_callers_functions;
  return xmotion::AStarStrategy<State, Transition, StateIndexer, Heuristic,
                                Comparator>(heuristic, comparator);
}

}  // namespace caller_namespace_test

namespace xmotion {
template <>
struct CostTraits<caller_namespace_test::Cost> {
  static caller_namespace_test::Cost infinity() {
    return caller_namespace_test::Cost(
        std::numeric_limits<double>::infinity());
  }
};
}  // namespace xmotion

namespace caller_namespace_test {

using xmotion::AStar;
using xmotion::BFS;
using xmotion::DFS;
using xmotion::Dijkstra;
using xmotion::Graph;
using xmotion::SearchContext;
using xmotion::Tree;

// 1 -> 2 -> 4 costs 2, 1 -> 3 -> 4 costs 7
Graph<Handle, Cost> DiamondGraph() {
  Graph<Handle, Cost> graph;
  graph.AddEdge(Handle{1}, Handle{2}, Cost(1.0));
  graph.AddEdge(Handle{2}, Handle{4}, Cost(1.0));
  graph.AddEdge(Handle{1}, Handle{3}, Cost(2.0));
  graph.AddEdge(Handle{3}, Handle{4}, Cost(5.0));
  return graph;
}

std::vector<int64_t> Ids(const std::vector<Handle>& path) {
  std::vector<int64_t> ids;
  for (const Handle& handle : path) ids.push_back(handle.id);
  return ids;
}

TEST(CallerNamespaceTest, TheIndexerReadsTheIdWithTheLibrarysOwnFunction) {
  calls_of_the_callers_functions = 0;

  Graph<Handle, Cost> graph;
  graph.AddVertex(Handle{7});
  graph.AddVertex(Handle{8});
  graph.AddVertex(Handle{9});

  EXPECT_EQ(graph.GetVertexCount(), 3u);
  EXPECT_TRUE(graph.HasVertex(7));
  EXPECT_FALSE(graph.HasVertex(999));
  EXPECT_EQ(xmotion::DefaultIndexer<Handle>()(Handle{7}), 7);
  EXPECT_EQ(calls_of_the_callers_functions, 0);
}

TEST(CallerNamespaceTest, TheIndexerReadsIdUnderscoreAndGetIdTheSameWay) {
  calls_of_the_callers_functions = 0;

  EXPECT_EQ(xmotion::DefaultIndexer<HandleWithIdUnderscore>()(
                HandleWithIdUnderscore{7}),
            7);
  EXPECT_EQ(xmotion::DefaultIndexer<HandleWithGetId>()(HandleWithGetId{8}), 8);
  EXPECT_EQ(calls_of_the_callers_functions, 0);
}

TEST(CallerNamespaceTest, ATreeIsBuiltWithTheLibrarysOwnFunctions) {
  calls_of_the_callers_functions = 0;

  Tree<Handle, Cost> tree;
  tree.AddRoot(Handle{1});
  tree.AddEdge(Handle{1}, Handle{2}, Cost(1.0));
  tree.AddEdge(Handle{2}, Handle{3}, Cost(1.0));

  EXPECT_EQ(tree.GetVertexCount(), 3u);
  EXPECT_EQ(tree.GetTreeHeight(), 2);
  EXPECT_EQ(calls_of_the_callers_functions, 0);
}

TEST(CallerNamespaceTest, DijkstraChecksACostWithTheLibrarysOwnFunctions) {
  calls_of_the_callers_functions = 0;
  const Graph<Handle, Cost> graph = DiamondGraph();
  SearchContext<Handle, Cost> context;

  EXPECT_EQ(Ids(Dijkstra::Search(graph, context, int64_t{1}, int64_t{4})),
            (std::vector<int64_t>{1, 2, 4}));
  const auto result =
      Dijkstra::SearchWithResult(graph, context, int64_t{1}, int64_t{4});
  EXPECT_TRUE(result.found);
  EXPECT_EQ(result.total_cost, Cost(2.0));
  const auto limited = Dijkstra::SearchWithLimits(
      graph, context, int64_t{1}, int64_t{4}, xmotion::SearchLimits());
  EXPECT_TRUE(limited.found);
  EXPECT_TRUE(Dijkstra::SearchAll(graph, context, int64_t{1}));
  const auto multi = Dijkstra::SearchMultiGoal(
      graph, context, int64_t{1}, std::vector<int64_t>{4, 3});
  EXPECT_TRUE(multi.found);
  EXPECT_EQ(calls_of_the_callers_functions, 0);
}

TEST(CallerNamespaceTest, AStarChecksACostWithTheLibrarysOwnFunctions) {
  calls_of_the_callers_functions = 0;
  const Graph<Handle, Cost> graph = DiamondGraph();
  SearchContext<Handle, Cost> context;
  const auto zero = [](const Handle&, const Handle&) { return Cost(); };

  EXPECT_EQ(Ids(AStar::Search(graph, context, int64_t{1}, int64_t{4}, zero)),
            (std::vector<int64_t>{1, 2, 4}));
  const auto result =
      AStar::SearchWithResult(graph, context, int64_t{1}, int64_t{4}, zero);
  EXPECT_TRUE(result.found);
  EXPECT_EQ(result.total_cost, Cost(2.0));
  const auto limited = AStar::SearchWithLimits(
      graph, context, int64_t{1}, int64_t{4}, zero, xmotion::SearchLimits());
  EXPECT_TRUE(limited.found);
  const auto multi = AStar::SearchMultiGoal(
      graph, context, int64_t{1}, std::vector<int64_t>{4, 3}, zero);
  EXPECT_TRUE(multi.found);
  EXPECT_EQ(calls_of_the_callers_functions, 0);
}

TEST(CallerNamespaceTest, BfsAndDfsRunWithTheLibrarysOwnFunctions) {
  calls_of_the_callers_functions = 0;
  const Graph<Handle, Cost> graph = DiamondGraph();
  SearchContext<Handle, Cost> context;

  EXPECT_EQ(BFS::Search(graph, context, int64_t{1}, int64_t{4}).size(), 3u);
  EXPECT_TRUE(BFS::IsReachable(graph, int64_t{1}, int64_t{4}));
  EXPECT_TRUE(BFS::TraverseAll(graph, context, int64_t{1}));
  EXPECT_TRUE(
      BFS::SearchWithResult(graph, context, int64_t{1}, int64_t{4}).found);
  EXPECT_EQ(DFS::Search(graph, context, int64_t{1}, int64_t{4}).size(), 3u);
  EXPECT_TRUE(DFS::IsReachable(graph, int64_t{1}, int64_t{4}));
  EXPECT_TRUE(DFS::TraverseAll(graph, context, int64_t{1}));
  EXPECT_TRUE(
      DFS::SearchWithResult(graph, context, int64_t{1}, int64_t{4}).found);
  EXPECT_EQ(calls_of_the_callers_functions, 0);
}

}  // namespace caller_namespace_test
