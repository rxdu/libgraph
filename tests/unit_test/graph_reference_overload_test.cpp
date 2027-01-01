/*
 * graph_reference_overload_test.cpp
 *
 * Every search entry point takes the graph by pointer or by reference. The reference form forwards to the pointer form; these tests
 * call each reference form on a directed graph whose answers differ when
 * the start and the goal are exchanged or an argument is dropped.
 */

#include <cstdint>
#include <functional>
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

using GraphType = Graph<Node, double>;
using ContextType = SearchContext<Node>;

double ZeroHeuristic(Node, Node) { return 0.0; }

// Counts its calls, to show that a search used the comparator it was given
struct CountingLess {
  static int calls;
  bool operator()(double x, double y) const {
    ++calls;
    return x < y;
  }
};
int CountingLess::calls = 0;

std::vector<int64_t> Ids(const Path<Node>& path) {
  std::vector<int64_t> ids;
  for (const Node& node : path) ids.push_back(node.id);
  return ids;
}

// Directed: 0 -> 1 -> 2 -> 3 costs 3, the direct edge 0 -> 3 costs 5, and
// 4 -> 0 makes vertex 4 a vertex that 0 cannot reach.
GraphType MakeGraph() {
  GraphType graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  graph.AddEdge(Node{2}, Node{3}, 1.0);
  graph.AddEdge(Node{0}, Node{3}, 5.0);
  graph.AddEdge(Node{4}, Node{0}, 1.0);
  return graph;
}

const std::vector<int64_t> kCheapest = {0, 1, 2, 3};
const std::vector<int64_t> kFewestEdges = {0, 3};

}  // namespace

TEST(GraphReferenceOverloadTest, DijkstraSearch) {
  const GraphType graph = MakeGraph();
  ContextType context;

  EXPECT_EQ(Ids(Dijkstra::Search(graph, Node{0}, Node{3})), kCheapest);
  EXPECT_EQ(Ids(Dijkstra::Search(graph, context, Node{0}, Node{3})), kCheapest);
  EXPECT_TRUE(Dijkstra::Search(graph, Node{3}, Node{0}).empty());
  EXPECT_TRUE(Dijkstra::Search(graph, context, Node{3}, Node{0}).empty());

  // The pointer form gives the same answer
  EXPECT_EQ(Ids(Dijkstra::Search(&graph, Node{0}, Node{3})), kCheapest);
}

TEST(GraphReferenceOverloadTest, DijkstraSearchAllAndMultiGoal) {
  const GraphType graph = MakeGraph();
  ContextType context;

  EXPECT_TRUE(Dijkstra::SearchAll(graph, context, Node{0}));
  EXPECT_DOUBLE_EQ(context.GetSearchInfo(3).GetGCost<double>(), 3.0);
  EXPECT_FALSE(context.HasSearchInfo(4) && context.GetSearchInfo(4).GetChecked());
  EXPECT_FALSE(Dijkstra::SearchAll(graph, context, Node{9}));

  const std::vector<Node> goals = {Node{3}, Node{2}};
  auto result = Dijkstra::SearchMultiGoal(graph, context, Node{0}, goals);
  ASSERT_TRUE(result.found);
  EXPECT_EQ(result.goal_index, 1u);
  EXPECT_EQ(result.goal_vertex_id, 2);
  EXPECT_DOUBLE_EQ(result.total_cost, 2.0);
}

TEST(GraphReferenceOverloadTest, AStarSearch) {
  const GraphType graph = MakeGraph();
  ContextType context;

  EXPECT_EQ(Ids(AStar::Search(graph, Node{0}, Node{3}, ZeroHeuristic)), kCheapest);
  EXPECT_EQ(Ids(AStar::Search(graph, context, Node{0}, Node{3}, ZeroHeuristic)),
            kCheapest);
  EXPECT_TRUE(AStar::Search(graph, Node{3}, Node{0}, ZeroHeuristic).empty());
  EXPECT_TRUE(
      AStar::Search(graph, context, Node{3}, Node{0}, ZeroHeuristic).empty());
}

TEST(GraphReferenceOverloadTest, AStarPassesTheComparatorOn) {
  const GraphType graph = MakeGraph();
  ContextType context;

  CountingLess::calls = 0;
  EXPECT_EQ(Ids(AStar::Search(graph, Node{0}, Node{3}, ZeroHeuristic,
                              CountingLess())),
            kCheapest);
  EXPECT_GT(CountingLess::calls, 0);

  CountingLess::calls = 0;
  EXPECT_EQ(Ids(AStar::Search(graph, context, Node{0}, Node{3}, ZeroHeuristic,
                              CountingLess())),
            kCheapest);
  EXPECT_GT(CountingLess::calls, 0);

  CountingLess::calls = 0;
  const std::vector<Node> goals = {Node{3}, Node{2}};
  auto result = AStar::SearchMultiGoal(graph, context, Node{0}, goals,
                                       ZeroHeuristic, CountingLess());
  ASSERT_TRUE(result.found);
  EXPECT_EQ(result.goal_index, 1u);
  EXPECT_GT(CountingLess::calls, 0);
}

TEST(GraphReferenceOverloadTest, AStarMultiGoal) {
  const GraphType graph = MakeGraph();
  ContextType context;

  const std::vector<Node> goals = {Node{3}, Node{2}};
  auto result =
      AStar::SearchMultiGoal(graph, context, Node{0}, goals, ZeroHeuristic);
  ASSERT_TRUE(result.found);
  EXPECT_EQ(result.goal_index, 1u);
  EXPECT_DOUBLE_EQ(result.total_cost, 2.0);
}

TEST(GraphReferenceOverloadTest, BfsEntryPoints) {
  const GraphType graph = MakeGraph();
  ContextType context;

  EXPECT_EQ(Ids(BFS::Search(graph, Node{0}, Node{3})), kFewestEdges);
  EXPECT_EQ(Ids(BFS::Search(graph, context, Node{0}, Node{3})), kFewestEdges);
  EXPECT_TRUE(BFS::Search(graph, Node{3}, Node{0}).empty());
  EXPECT_TRUE(BFS::Search(graph, context, Node{3}, Node{0}).empty());

  EXPECT_TRUE(BFS::TraverseAll(graph, context, Node{0}));
  EXPECT_TRUE(context.GetSearchInfo(2).GetChecked());
  EXPECT_FALSE(BFS::TraverseAll(graph, context, Node{9}));

  EXPECT_TRUE(BFS::IsReachable(graph, Node{0}, Node{3}));
  EXPECT_FALSE(BFS::IsReachable(graph, Node{3}, Node{0}));
}

TEST(GraphReferenceOverloadTest, DfsEntryPoints) {
  const GraphType graph = MakeGraph();
  ContextType context;

  Path<Node> path = DFS::Search(graph, Node{0}, Node{3});
  ASSERT_FALSE(path.empty());
  EXPECT_EQ(path.front().id, 0);
  EXPECT_EQ(path.back().id, 3);
  path = DFS::Search(graph, context, Node{0}, Node{3});
  ASSERT_FALSE(path.empty());
  EXPECT_EQ(path.front().id, 0);
  EXPECT_EQ(path.back().id, 3);
  EXPECT_TRUE(DFS::Search(graph, Node{3}, Node{0}).empty());
  EXPECT_TRUE(DFS::Search(graph, context, Node{3}, Node{0}).empty());

  EXPECT_TRUE(DFS::TraverseAll(graph, context, Node{0}));
  EXPECT_TRUE(context.GetSearchInfo(2).GetChecked());
  EXPECT_FALSE(DFS::TraverseAll(graph, context, Node{9}));

  EXPECT_TRUE(DFS::IsReachable(graph, Node{0}, Node{3}));
  EXPECT_FALSE(DFS::IsReachable(graph, Node{3}, Node{0}));
}

// A search takes the read-only graph of a Tree
TEST(GraphReferenceOverloadTest, ATreeIsSearchedAsItsGraph) {
  Tree<Node, double> tree;
  tree.AddEdge(Node{0}, Node{1}, 1.0);
  tree.AddEdge(Node{1}, Node{2}, 1.0);

  const std::vector<int64_t> expected = {0, 1, 2};
  EXPECT_EQ(Ids(Dijkstra::Search(tree.AsGraph(), Node{0}, Node{2})), expected);
  EXPECT_EQ(Ids(BFS::Search(tree.AsGraph(), Node{0}, Node{2})), expected);
  EXPECT_TRUE(DFS::IsReachable(tree.AsGraph(), Node{0}, Node{2}));
}

// The start and the goal may be given by id, as with the pointer form
TEST(GraphReferenceOverloadTest, VerticesAreNamedByIdToo) {
  const GraphType graph = MakeGraph();

  EXPECT_EQ(Ids(Dijkstra::Search(graph, int64_t{0}, int64_t{3})), kCheapest);
  EXPECT_EQ(Ids(BFS::Search(graph, int64_t{0}, int64_t{3})), kFewestEdges);
}

// The caller reads the search from the context it gave
TEST(GraphReferenceOverloadTest, TheSearchIsLeftInTheContextOfTheCaller) {
  const GraphType graph = MakeGraph();
  const Node from{0};
  const Node to{3};
  const std::vector<Node> goals{to};
  const SearchLimits limits = SearchLimits::MaxExpansions(100);
  const auto expect_it_in = [](const ContextType& context,
                               const std::string& search) {
    EXPECT_TRUE(context.HasStartVertex()) << search;
    EXPECT_GT(context.GetNodesExpanded(), 0u) << search;
    EXPECT_TRUE(context.HasSearchInfo(3)) << search;
  };
#define EXPECT_IN_CONTEXT(call) \
  do {                          \
    ContextType context;        \
    call;                       \
    expect_it_in(context, #call); \
  } while (false)
  EXPECT_IN_CONTEXT(Dijkstra::Search(graph, context, from, to));
  EXPECT_IN_CONTEXT(Dijkstra::SearchWithResult(graph, context, from, to));
  EXPECT_IN_CONTEXT(
      Dijkstra::SearchWithLimits(graph, context, from, to, limits));
  EXPECT_IN_CONTEXT(Dijkstra::SearchMultiGoal(graph, context, from, goals));
  EXPECT_IN_CONTEXT(Dijkstra::SearchAll(graph, context, from));
  EXPECT_IN_CONTEXT(AStar::Search(graph, context, from, to, ZeroHeuristic));
  EXPECT_IN_CONTEXT(
      AStar::SearchWithResult(graph, context, from, to, ZeroHeuristic));
  EXPECT_IN_CONTEXT(AStar::SearchWithLimits(graph, context, from, to,
                                            ZeroHeuristic, limits));
  EXPECT_IN_CONTEXT(
      AStar::SearchMultiGoal(graph, context, from, goals, ZeroHeuristic));
  EXPECT_IN_CONTEXT(BFS::Search(graph, context, from, to));
  EXPECT_IN_CONTEXT(BFS::SearchWithResult(graph, context, from, to));
  EXPECT_IN_CONTEXT(BFS::SearchWithLimits(graph, context, from, to, limits));
  EXPECT_IN_CONTEXT(BFS::SearchMultiGoal(graph, context, from, goals));
  EXPECT_IN_CONTEXT(DFS::Search(graph, context, from, to));
  EXPECT_IN_CONTEXT(DFS::SearchWithResult(graph, context, from, to));
  EXPECT_IN_CONTEXT(DFS::SearchWithLimits(graph, context, from, to, limits));
  EXPECT_IN_CONTEXT(DFS::SearchMultiGoal(graph, context, from, goals));
#undef EXPECT_IN_CONTEXT
}

// The entry points with a result and with limits, which the tests above do
// not call by reference. header_warnings_test.cpp calls them by pointer.
TEST(GraphReferenceOverloadTest, TheEntryPointsWithAResultAndWithLimits) {
  const GraphType graph = MakeGraph();
  const std::vector<Node> goals{Node{3}, Node{2}};
  const SearchLimits limits = SearchLimits::MaxExpansions(100);
  ContextType context;

  EXPECT_EQ(Ids(Dijkstra::SearchWithResult(graph, context, Node{0}, Node{3})
                    .path),
            kCheapest);
  EXPECT_EQ(Ids(Dijkstra::SearchWithLimits(graph, context, Node{0}, Node{3},
                                           limits)
                    .path),
            kCheapest);
  EXPECT_EQ(Ids(AStar::SearchWithResult(graph, context, Node{0}, Node{3},
                                        ZeroHeuristic)
                    .path),
            kCheapest);
  EXPECT_EQ(Ids(AStar::SearchWithLimits(graph, context, Node{0}, Node{3},
                                        ZeroHeuristic, limits)
                    .path),
            kCheapest);

  EXPECT_EQ(Ids(BFS::SearchWithResult(graph, context, Node{0}, Node{3}).path),
            kFewestEdges);
  EXPECT_EQ(Ids(BFS::SearchWithLimits(graph, context, Node{0}, Node{3}, limits)
                    .path),
            kFewestEdges);
  EXPECT_TRUE(BFS::SearchMultiGoal(graph, context, Node{0}, goals).found);
  EXPECT_TRUE(
      DFS::SearchWithResult(graph, context, Node{0}, Node{3}).found);
  EXPECT_TRUE(
      DFS::SearchWithLimits(graph, context, Node{0}, Node{3}, limits).found);
  EXPECT_TRUE(DFS::SearchMultiGoal(graph, context, Node{0}, goals).found);
}
