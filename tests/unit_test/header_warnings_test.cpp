/*
 * header_warnings_test.cpp
 *
 * Calls each public entry point of the library once. tests/CMakeLists.txt
 * compiles this file with -Wall -Wextra -Werror, so a warning in a header
 * fails the build. A template gives its warnings only when it is
 * instantiated: an entry point that is not called here is not checked.
 *
 * Keep this file free of deprecated calls and of anything else that warns
 * by itself.
 */

#include <cmath>
#include <cstdint>
#include <memory>
#include <type_traits>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/tree.hpp"
#include "graph/impl/dynamic_priority_queue.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

namespace {

struct Node {
  int64_t id;
};

using Indexer = DefaultIndexer<Node>;
using GraphType = Graph<Node, double>;
using ContextType = SearchContext<Node, double, Indexer>;

// SearchContext has the default template arguments of Graph
static_assert(std::is_same<SearchContext<Node>, ContextType>::value,
              "SearchContext<State> must be the context of Graph<State>");

double ZeroHeuristic(Node, Node) { return 0.0; }

// 0 -> 1 -> 2 -> 3, and a direct edge 0 -> 3 that costs more than the chain
GraphType MakeGraph() {
  GraphType graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  graph.AddEdge(Node{2}, Node{3}, 1.0);
  graph.AddEdge(Node{0}, Node{3}, 5.0);
  return graph;
}

struct Item {
  int64_t id;
  double value;
};

struct ItemLess {
  bool operator()(const Item& x, const Item& y) const {
    return x.value < y.value;
  }
};

}  // namespace

TEST(HeaderWarningsTest, GraphEntryPoints) {
  GraphType graph = MakeGraph();
  graph.reserve(8);
  graph.AddVertex(Node{4});
  graph.AddUndirectedEdge(Node{3}, Node{4}, 2.0);
  EXPECT_TRUE(graph.HasEdge(Node{4}, Node{3}));
  EXPECT_EQ(graph.GetEdgeWeight(Node{0}, Node{3}), 5.0);
  EXPECT_EQ(graph.GetNeighbors(Node{0}).size(), 2u);

  graph.RemoveEdge(Node{0}, Node{3});
  graph.RemoveVertex(Node{4});
  EXPECT_EQ(graph.GetVertexCount(), 4u);
  EXPECT_EQ(graph.GetEdgeCount(), 3u);

  std::size_t visited = 0;
  for (const auto& vertex : graph.vertices()) {
    visited += vertex.edges_to.size();
  }
  EXPECT_EQ(visited, 3u);

  GraphType copy(graph);
  GraphType moved(std::move(copy));
  copy = moved;
  EXPECT_EQ(copy.GetEdgeCount(), 3u);
}

TEST(HeaderWarningsTest, TreeEntryPoints) {
  Tree<Node, double> tree;
  tree.AddRoot(Node{0});
  tree.AddEdge(Node{0}, Node{1}, 1.0);
  tree.AddEdge(Node{1}, Node{2}, 1.0);
  EXPECT_TRUE(tree.IsValidTree());
  EXPECT_EQ(tree.GetVertexDepth(Node{2}), 2);
  EXPECT_EQ(tree.GetTreeHeight(), 2);
  EXPECT_EQ(tree.GetParentVertex(Node{2})->vertex_id, 1);
  EXPECT_THROW(tree.AddEdge(Node{2}, Node{0}, 1.0), StructureViolationError);

  Tree<Node, double> copy(tree);
  copy.RemoveSubtree(Node{1});
  EXPECT_EQ(copy.GetVertexCount(), 1u);
}

TEST(HeaderWarningsTest, PriorityQueueEntryPoints) {
  DynamicPriorityQueue<Item, ItemLess> queue;
  queue.Push(Item{1, 3.0});
  queue.Push(Item{2, 1.0});
  queue.Update(Item{1, 0.5});
  EXPECT_TRUE(queue.Contains(Item{2, 0.0}));
  EXPECT_EQ(queue.Peek().id, 1);
  EXPECT_EQ(queue.Pop().id, 1);
  EXPECT_EQ(queue.GetQueueElementNumber(), 1u);
  DynamicPriorityQueue<Item, ItemLess> copy(queue);
  DynamicPriorityQueue<Item, ItemLess> moved(std::move(copy));
  copy = moved;
  moved = std::move(copy);
  EXPECT_EQ(moved.size(), 1u);

  queue.Clear();
  EXPECT_TRUE(queue.Empty());
}

TEST(HeaderWarningsTest, SearchEntryPoints) {
  const GraphType graph = MakeGraph();
  const std::vector<Node> goals{Node{3}, Node{2}};
  ContextType first_context;
  first_context.Reserve(8);
  ContextType context(std::move(first_context));
  first_context = ContextType();

  EXPECT_EQ(Dijkstra::Search(&graph, context, Node{0}, Node{3}).size(), 4u);
  EXPECT_EQ(Dijkstra::Search(&graph, Node{0}, Node{3}).size(), 4u);
  EXPECT_TRUE(Dijkstra::SearchAll(&graph, context, Node{0}));
  EXPECT_EQ(Dijkstra::SearchMultiGoal(&graph, context, Node{0}, goals)
                .goal_vertex_id,
            2);

  EXPECT_EQ(AStar::Search(&graph, context, Node{0}, Node{3}, ZeroHeuristic)
                .size(),
            4u);
  EXPECT_EQ(AStar::Search(&graph, Node{0}, Node{3}, ZeroHeuristic).size(), 4u);
  EXPECT_EQ(AStar::SearchMultiGoal(&graph, context, Node{0}, goals,
                                   ZeroHeuristic)
                .goal_vertex_id,
            2);

  EXPECT_EQ(BFS::Search(&graph, context, Node{0}, Node{3}).size(), 2u);
  EXPECT_EQ(BFS::Search(&graph, Node{0}, Node{3}).size(), 2u);
  EXPECT_TRUE(BFS::TraverseAll(&graph, context, Node{0}));
  EXPECT_TRUE(BFS::IsReachable(&graph, Node{0}, Node{3}));

  EXPECT_EQ(DFS::Search(&graph, context, Node{0}, Node{3}).size(), 4u);
  EXPECT_EQ(DFS::Search(&graph, Node{0}, Node{3}).size(), 4u);
  EXPECT_TRUE(DFS::TraverseAll(&graph, context, Node{0}));
  EXPECT_TRUE(DFS::IsReachable(&graph, Node{0}, Node{3}));
}

TEST(HeaderWarningsTest, SharedPointerEntryPoints) {
  auto graph = std::make_shared<GraphType>(MakeGraph());
  ContextType context;

  EXPECT_EQ(Dijkstra::Search(graph, context, Node{0}, Node{3}).size(), 4u);
  EXPECT_EQ(Dijkstra::Search(graph, Node{0}, Node{3}).size(), 4u);
  EXPECT_EQ(AStar::Search(graph, context, Node{0}, Node{3}, ZeroHeuristic)
                .size(),
            4u);
  EXPECT_EQ(AStar::Search(graph, Node{0}, Node{3}, ZeroHeuristic).size(), 4u);
  EXPECT_EQ(BFS::Search(graph, context, Node{0}, Node{3}).size(), 2u);
  EXPECT_EQ(BFS::Search(graph, Node{0}, Node{3}).size(), 2u);
  EXPECT_EQ(DFS::Search(graph, context, Node{0}, Node{3}).size(), 4u);
  EXPECT_EQ(DFS::Search(graph, Node{0}, Node{3}).size(), 4u);
}

TEST(HeaderWarningsTest, StrategyEntryPoints) {
  const GraphType graph = MakeGraph();
  const auto start = graph.FindVertex(Node{0});
  const auto goal = graph.FindVertex(Node{3});
  ContextType context;

  using DijkstraStrategyType = DijkstraStrategy<Node, double, Indexer>;
  using DijkstraAlgorithm =
      SearchAlgorithm<DijkstraStrategyType, Node, double, Indexer>;
  const auto dijkstra = MakeDijkstraStrategy<Node, double, Indexer>();
  EXPECT_EQ(DijkstraAlgorithm::Search(&graph, context, start, goal, dijkstra)
                .size(),
            4u);
  EXPECT_EQ(DijkstraAlgorithm::SearchWithResult(&graph, context, start, goal,
                                                dijkstra)
                .total_cost,
            3.0);
  EXPECT_TRUE(DijkstraAlgorithm::SearchWithLimits(
                  &graph, context, start, goal, dijkstra,
                  SearchLimits::MaxExpansions(100))
                  .found);

  using BfsStrategyType = BfsStrategy<Node, double, Indexer>;
  using BfsAlgorithm = SearchAlgorithm<BfsStrategyType, Node, double, Indexer>;
  EXPECT_EQ(BfsAlgorithm::Search(&graph, context, start, goal,
                                 MakeBfsStrategy<Node, double, Indexer>())
                .size(),
            2u);

  using DfsStrategyType = DfsStrategy<Node, double, Indexer>;
  using DfsAlgorithm = SearchAlgorithm<DfsStrategyType, Node, double, Indexer>;
  EXPECT_FALSE(DfsAlgorithm::Search(&graph, context, start, goal,
                                    MakeDfsStrategy<Node, double, Indexer>())
                   .empty());
}
