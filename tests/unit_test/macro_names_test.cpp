/*
 * macro_names_test.cpp
 *
 * Description: Some platform headers define min and max as macros that take
 * two arguments. A header that writes std::numeric_limits<T>::max() or
 * std::max(a, b) does not compile after one of them. This file includes
 * the standard headers first, defines the two macros as such a platform
 * header does, and then includes every header of the library, so it
 * compiles only if no header names min or max where a macro would be
 * expanded.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

// Every standard header a header of the library includes, and gtest, come
// before the macros: the standard library does not guard against them
#include <algorithm>
#include <cassert>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <list>
#include <memory>
#include <queue>
#include <stack>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <typeindex>
#include <typeinfo>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#define min(a, b) (((a) < (b)) ? (a) : (b))
#define max(a, b) (((a) > (b)) ? (a) : (b))

#include "graph/attributes.hpp"
#include "graph/edge.hpp"
#include "graph/exceptions.hpp"
#include "graph/graph.hpp"
#include "graph/impl/cost_checks.hpp"
#include "graph/impl/debug_checks.hpp"
#include "graph/impl/default_indexer.hpp"
#include "graph/impl/dynamic_priority_queue.hpp"
#include "graph/impl/storage_checks.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/search/search_algorithm.hpp"
#include "graph/search/search_context.hpp"
#include "graph/search/search_strategy.hpp"
#include "graph/search/traversal_support.hpp"
#include "graph/tree.hpp"
#include "graph/vertex.hpp"

namespace {

struct Node {
  int64_t id;
};

// The templates are instantiated with the macros still defined
TEST(MacroNamesTest, TheHeadersCompileAndSearchWithMinAndMaxDefinedAsMacros) {
  xmotion::Graph<Node, int> graph;
  graph.AddEdge(Node{1}, Node{2}, 3);
  graph.AddEdge(Node{2}, Node{3}, 4);
  xmotion::SearchContext<Node, int> context;

  const auto shortest =
      xmotion::Dijkstra::SearchWithResult(graph, context, Node{1}, Node{3});
  EXPECT_EQ(shortest.total_cost, 7);
  const auto estimated = xmotion::AStar::SearchWithResult(
      graph, context, Node{1}, Node{3},
      [](const Node&, const Node&) { return 0; });
  EXPECT_EQ(estimated.total_cost, 7);
  EXPECT_EQ(xmotion::BFS::SearchWithResult(graph, context, Node{1}, Node{3})
                .total_cost,
            7);
  EXPECT_EQ(xmotion::DFS::SearchWithResult(graph, context, Node{1}, Node{3})
                .total_cost,
            7);

  xmotion::Tree<Node, int> tree;
  tree.AddRoot(Node{1});
  tree.AddEdge(Node{1}, Node{2}, 1);
  EXPECT_EQ(tree.GetTreeHeight(), 1);
  EXPECT_EQ(max(context.Size(), min(1u, 2u)), context.Size());
}

}  // namespace
