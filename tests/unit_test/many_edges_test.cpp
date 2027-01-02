/*
 * many_edges_test.cpp
 *
 * Functions of a graph, a tree and a search on a vertex with more edges than
 * a random graph of the other tests gives one; a path, a list of goals and a
 * set of attributes past the sizes a shorter count would hold; and vertex ids
 * at the two ends of int64_t. Each result follows from how the graph was
 * built.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <tuple>
#include <vector>

#include "gtest/gtest.h"

#include "graph/exceptions.hpp"
#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/tree.hpp"

using namespace xmotion;

namespace {

struct Node {
  int64_t id;
};

// More than 16 bits count
const int64_t kDegree = 70000;
const int64_t kSmallest = (std::numeric_limits<int64_t>::min)();
const int64_t kLargest = (std::numeric_limits<int64_t>::max)();

double NoEstimate(Node, Node) { return 0.0; }

// Vertex 0 with an edge to each of 1 to kDegree, at a cost that is the id.
// Each edge brings its vertex: an edge to a vertex that is there would be
// looked for among all the edges before it.
Graph<Node> Star() {
  Graph<Node> graph;
  for (int64_t id = 1; id <= kDegree; ++id) {
    graph.AddEdge(Node{0}, Node{id}, static_cast<double>(id));
  }
  return graph;
}

TEST(ManyEdgesTest, ALongListOfVerticesIsAddedAndRemovedInFull) {
  std::vector<Node> nodes;
  for (int64_t id = 0; id < kDegree; ++id) nodes.push_back(Node{id});
  Graph<Node> graph;
  graph.AddVertices(nodes);
  EXPECT_EQ(graph.GetVertexCount(), nodes.size());
  graph.RemoveVertices(nodes);
  EXPECT_TRUE(graph.empty());
}

// The last vertex as the graph lists them is checked as the first is
TEST(ManyEdgesTest, TheLastVertexIsValidatedAsTheFirstIs) {
  std::vector<Node> nodes;
  for (int64_t id = 0; id < kDegree; ++id) nodes.push_back(Node{id});
  Graph<Node> graph;
  graph.AddVertices(nodes);
  int64_t last = 0;
  for (const auto& vertex : graph.vertices()) last = vertex.vertex_id;

  graph.AddEdge(Node{last}, Node{last}, -1.0);
  EXPECT_NO_THROW(graph.ValidateStructure());
  EXPECT_THROW(graph.ValidateAllEdgeWeights(), InvalidArgumentError);

  graph.GetVertex(last)->vertices_from.clear();
  EXPECT_THROW(graph.ValidateStructure(), DataCorruptionError);
}

TEST(ManyEdgesTest, TheLastEdgeIsReadAsTheFirstIs) {
  const std::size_t degree = static_cast<std::size_t>(kDegree);
  Graph<Node> graph = Star();
  const Graph<Node>& read = graph;
  const Node last{kDegree};

  EXPECT_TRUE(read.HasEdge(Node{0}, last));
  EXPECT_EQ(read.GetEdgeWeight(Node{0}, last), static_cast<double>(kDegree));
  EXPECT_EQ(read.GetNeighbors(0).size(), degree);
  EXPECT_EQ(graph.GetVertex(0)->GetNeighbours().size(), degree);
  EXPECT_EQ(read.GetVertex(0)->GetNeighbours().size(), degree);
  EXPECT_NE(graph.GetVertex(0)->FindEdge(kDegree),
            graph.GetVertex(0)->edge_end());
  EXPECT_NE(read.GetVertex(0)->FindEdge(kDegree),
            read.GetVertex(0)->edge_end());
}

TEST(ManyEdgesTest, TheLastEdgeIsChangedAndRemoved) {
  const std::size_t degree = static_cast<std::size_t>(kDegree);
  Graph<Node> graph = Star();
  const Node last{kDegree};

  graph.AddEdge(Node{0}, last, 0.5);
  EXPECT_EQ(graph.GetEdgeCount(), degree);
  EXPECT_EQ(graph.GetEdgeWeight(Node{0}, last), 0.5);

  EXPECT_TRUE(graph.RemoveEdge(Node{0}, last));
  EXPECT_EQ(graph.GetEdgeCount(), degree - 1);
  EXPECT_FALSE(graph.HasEdge(Node{0}, last));
}

// In the order the original lists them, which is the order of the ids
TEST(ManyEdgesTest, ACopyHoldsEveryEdgeOfOneVertex) {
  const Graph<Node> graph = Star();
  const Graph<Node> copy(graph);
  const auto* hub = copy.GetVertex(0);
  ASSERT_NE(hub, nullptr);
  int64_t expected = 0;
  int64_t wrong = 0;
  for (const auto& edge : hub->edges_to) {
    ++expected;
    if (edge.dst->vertex_id != expected ||
        edge.cost != static_cast<double>(expected)) {
      ++wrong;
    }
  }
  EXPECT_EQ(expected, kDegree);
  EXPECT_EQ(wrong, 0);
}

TEST(ManyEdgesTest, AVertexIsRemovedWithEveryEdgeIntoIt) {
  Graph<Node> graph;
  for (int64_t id = 1; id <= kDegree; ++id) {
    graph.AddEdge(Node{id}, Node{0}, 1.0);
  }
  graph.RemoveVertex(0);
  EXPECT_EQ(graph.GetEdgeCount(), 0u);
  EXPECT_EQ(graph.GetVertexCount(), static_cast<std::size_t>(kDegree));
}

TEST(ManyEdgesTest, AVertexIsRemovedWithEveryEdgeOutOfIt) {
  Graph<Node> graph = Star();
  graph.RemoveVertex(0);
  EXPECT_EQ(graph.GetVertexCount(), static_cast<std::size_t>(kDegree));
  std::size_t left = 0;
  for (const auto& vertex : graph.vertices()) {
    left += vertex.vertices_from.size();
  }
  EXPECT_EQ(left, 0u);
}

TEST(ManyEdgesTest, EveryEdgeIsListedAndFoundByItsState) {
  const std::size_t degree = static_cast<std::size_t>(kDegree);
  Graph<Node> graph = Star();
  const Graph<Node>& read = graph;
  EXPECT_EQ(graph.GetAllEdges().size(), degree);
  EXPECT_EQ(read.GetAllEdges().size(), degree);
  EXPECT_NE(graph.GetVertex(0)->FindEdge(Node{kDegree}),
            graph.GetVertex(0)->edge_end());
  EXPECT_NE(read.GetVertex(0)->FindEdge(Node{kDegree}),
            read.GetVertex(0)->edge_end());
}

TEST(ManyEdgesTest, TheLastEdgeIsValidatedAsTheFirstIs) {
  Graph<Node> graph = Star();
  EXPECT_NO_THROW(graph.ValidateAllEdgeWeights());
  EXPECT_NO_THROW(graph.ValidateStructure());

  graph.GetVertex(0)->FindEdge(kDegree)->cost = -1.0;
  EXPECT_THROW(graph.ValidateAllEdgeWeights(), InvalidArgumentError);

  graph.GetVertex(kDegree)->vertices_from.clear();
  EXPECT_THROW(graph.ValidateStructure(), DataCorruptionError);
}

TEST(ManyEdgesTest, ALongListOfEdgesIsAddedInFull) {
  const std::size_t degree = static_cast<std::size_t>(kDegree);
  std::vector<std::tuple<Node, Node, double>> edges;
  for (int64_t id = 1; id <= kDegree; ++id) {
    edges.emplace_back(Node{0}, Node{id}, 1.0);
  }
  Graph<Node> graph;
  graph.AddEdges(edges);
  EXPECT_EQ(graph.GetEdgeCount(), degree);

  Tree<Node> tree;
  tree.AddEdges(edges);
  EXPECT_EQ(tree.GetEdgeCount(), degree);
}

TEST(ManyEdgesTest, ATreeCountsEveryChild) {
  const std::size_t degree = static_cast<std::size_t>(kDegree);
  Tree<Node> tree;
  for (int64_t id = 1; id <= kDegree; ++id) {
    tree.AddEdge(Node{0}, Node{id}, 1.0);
  }
  // One level more, under the last child
  tree.AddEdge(Node{kDegree}, Node{kDegree + 1}, 1.0);
  EXPECT_EQ(tree.GetSubtreeSize(0), degree + 2);
  EXPECT_EQ(tree.GetTreeHeight(), 2);
  EXPECT_EQ(tree.GetLeafNodes().size(), degree);
  EXPECT_EQ(tree.GetChildren(0).size(), degree);
  EXPECT_TRUE(tree.IsValidTree());
}

TEST(ManyEdgesTest, EverySearchReachesTheLastNeighbour) {
  const Graph<Node> graph = Star();
  const Node start{0};
  const Node last{kDegree};
  SearchContext<Node> context;
  EXPECT_EQ(Dijkstra::Search(graph, context, start, last).size(), 2u);
  EXPECT_EQ(AStar::Search(graph, context, start, last, NoEstimate).size(), 2u);
  EXPECT_EQ(BFS::Search(graph, context, start, last).size(), 2u);
  EXPECT_EQ(DFS::Search(graph, context, start, last).size(), 2u);
  EXPECT_TRUE(BFS::IsReachable(graph, start, last));
  EXPECT_TRUE(DFS::IsReachable(graph, start, last));
}

// The vertex with many edges is not the start here
TEST(ManyEdgesTest, EverySearchReachesTheLastNeighbourOfALaterVertex) {
  Graph<Node> graph = Star();
  const Node start{-1};
  const Node last{kDegree};
  graph.AddEdge(start, Node{0}, 1.0);
  SearchContext<Node> context;
  EXPECT_EQ(Dijkstra::Search(graph, context, start, last).size(), 3u);
  EXPECT_EQ(AStar::Search(graph, context, start, last, NoEstimate).size(), 3u);
  EXPECT_EQ(BFS::Search(graph, context, start, last).size(), 3u);
  EXPECT_EQ(DFS::Search(graph, context, start, last).size(), 3u);
  // The first of the many is reached too
  EXPECT_EQ(Dijkstra::Search(graph, context, start, Node{1}).size(), 3u);
  EXPECT_EQ(BFS::Search(graph, context, start, Node{1}).size(), 3u);
  EXPECT_EQ(DFS::Search(graph, context, start, Node{1}).size(), 3u);

  const SearchLimits limits = SearchLimits::MaxExpansions(1000000);
  EXPECT_TRUE(
      Dijkstra::SearchWithLimits(graph, context, start, last, limits).found);
  EXPECT_TRUE(AStar::SearchWithLimits(graph, context, start, last, NoEstimate,
                                      limits).found);
  EXPECT_TRUE(BFS::SearchWithLimits(graph, context, start, last, limits).found);
  EXPECT_TRUE(DFS::SearchWithLimits(graph, context, start, last, limits).found);

  const std::vector<Node> goals{last};
  EXPECT_TRUE(Dijkstra::SearchMultiGoal(graph, context, start, goals).found);
  EXPECT_TRUE(
      AStar::SearchMultiGoal(graph, context, start, goals, NoEstimate).found);
  EXPECT_TRUE(BFS::SearchMultiGoal(graph, context, start, goals).found);
  EXPECT_TRUE(DFS::SearchMultiGoal(graph, context, start, goals).found);
}

TEST(ManyEdgesTest, TheIndexOfAGoalLateInTheListIsGiven) {
  Graph<Node> graph;
  std::vector<int64_t> goals;
  for (int64_t id = 1; id <= kDegree; ++id) {
    graph.AddVertex(Node{id});
    goals.push_back(id);
  }
  graph.AddEdge(Node{0}, Node{kDegree}, 1.0);
  SearchContext<Node> context;
  const auto result =
      Dijkstra::SearchMultiGoal(graph, context, int64_t{0}, goals);
  EXPECT_TRUE(result.found);
  EXPECT_EQ(result.goal_index, goals.size() - 1);

  // Two more after it, so that it is not the last of the list
  goals.push_back(1);
  goals.push_back(2);
  const std::size_t index = goals.size() - 3;
  EXPECT_EQ(Dijkstra::SearchMultiGoal(graph, context, int64_t{0}, goals)
                .goal_index, index);
  EXPECT_EQ(AStar::SearchMultiGoal(graph, context, int64_t{0}, goals,
                                   NoEstimate).goal_index, index);
  EXPECT_EQ(BFS::SearchMultiGoal(graph, context, int64_t{0}, goals).goal_index,
            index);
  EXPECT_EQ(DFS::SearchMultiGoal(graph, context, int64_t{0}, goals).goal_index,
            index);
}

// A* estimates a vertex by the nearest of the goals. The nearest here is the
// last of a long list: one that is left out makes the way to it look long.
TEST(ManyEdgesTest, AStarEstimatesByTheLastGoalOfALongList) {
  const int64_t nearest = kDegree + 1;
  Graph<Node> graph;
  std::vector<Node> goals;
  for (int64_t id = 2; id <= 3000; ++id) {
    graph.AddVertex(Node{id});
    goals.push_back(Node{id});
  }
  goals.push_back(Node{nearest});
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{1}, Node{nearest}, 1.0);
  graph.AddEdge(Node{0}, Node{2}, 2.5);
  const auto estimate = [](Node from, Node to) {
    if (from.id == to.id) return 0.0;
    if (from.id == 0) return to.id > kDegree ? 2.0 : (to.id == 2 ? 2.5 : 50.0);
    return from.id == 1 && to.id > kDegree ? 1.0 : 50.0;
  };
  SearchContext<Node> context;
  const auto result =
      AStar::SearchMultiGoal(graph, context, Node{0}, goals, estimate);
  EXPECT_TRUE(result.found);
  EXPECT_EQ(result.total_cost, 2.0);
  EXPECT_EQ(result.goal_index, goals.size() - 1);
}

TEST(ManyEdgesTest, AContextTakesAParentAndAnAttributeForEveryVertex) {
  SearchContext<Node> parents;
  SearchContext<Node> attributes;
  for (int64_t id = 0; id < kDegree; ++id) {
    parents.SetParent(id, id + 1);
    attributes.SetVertexAttribute(id, "place", id);
  }
  int64_t right = 0;
  for (int64_t id = 0; id < kDegree; ++id) {
    if (parents.HasParent(id) && parents.GetParent(id) == id + 1 &&
        attributes.GetVertexAttributeOr<int64_t>(id, "place", -1) == id) {
      ++right;
    }
  }
  EXPECT_EQ(right, kDegree);
}

TEST(ManyEdgesTest, RemoveSubtreeOfOneLeafOfManyTakesItsEdge) {
  Tree<Node> tree;
  for (int64_t id = 1; id <= kDegree; ++id) {
    tree.AddEdge(Node{0}, Node{id}, 1.0);
  }
  tree.RemoveSubtree(kDegree / 2);
  EXPECT_EQ(tree.GetVertexCount(), static_cast<std::size_t>(kDegree));
  EXPECT_EQ(tree.GetEdgeCount(), static_cast<std::size_t>(kDegree - 1));
  EXPECT_NO_THROW(tree.ValidateStructure());
}

// The check for a cycle walks up from the source to the top of its branch
TEST(ManyEdgesTest, ABranchIsAttachedBelowALongChain) {
  const int64_t count = 70000;
  Tree<Node> tree;
  for (int64_t id = 0; id + 1 < count; ++id) {
    tree.AddEdge(Node{id}, Node{id + 1}, 1.0);
  }
  tree.AddEdge(Node{count}, Node{count + 1}, 1.0);
  tree.AddEdge(Node{count - 1}, Node{count}, 1.0);
  EXPECT_EQ(tree.GetRootVertex()->vertex_id, 0);
  EXPECT_THROW(tree.AddEdge(Node{count + 1}, Node{0}, 1.0),
               StructureViolationError);
}

TEST(ManyEdgesTest, ACheaperRouteIsTakenInAGraphOfManyVertices) {
  std::vector<Node> nodes;
  for (int64_t id = 0; id < 70000; ++id) nodes.push_back(Node{id});
  Graph<Node> graph;
  graph.AddVertices(nodes);
  graph.AddEdge(Node{0}, Node{1}, 10.0);
  graph.AddEdge(Node{0}, Node{2}, 1.0);
  graph.AddEdge(Node{2}, Node{1}, 1.0);
  SearchContext<Node> context;
  EXPECT_EQ(Dijkstra::SearchWithResult(graph, context, Node{0}, Node{1})
                .total_cost, 2.0);
  EXPECT_EQ(AStar::SearchWithResult(graph, context, Node{0}, Node{1},
                                    NoEstimate).total_cost, 2.0);
}

// Every vertex but the start and the goal waits in the open list at one
// time, more of them than 16 bits count. The cheapest way leads over the
// last one.
TEST(ManyEdgesTest, TheCheapestPathIsFoundWhileManyVerticesWait) {
  const int64_t count = 70000;
  const Node start{0};
  const Node goal{count + 1};
  Graph<Node> graph;
  for (int64_t id = 1; id <= count; ++id) {
    graph.AddEdge(start, Node{id}, 5.0);
    graph.AddEdge(Node{id}, goal, id == count ? 1.0 : 20.0);
  }
  SearchContext<Node> context;
  EXPECT_EQ(Dijkstra::SearchWithResult(graph, context, start, goal).total_cost,
            6.0);
  EXPECT_EQ(AStar::SearchWithResult(graph, context, start, goal, NoEstimate)
                .total_cost, 6.0);
  const SearchLimits limits = SearchLimits::MaxExpansions(1000000);
  EXPECT_EQ(Dijkstra::SearchWithLimits(graph, context, start, goal, limits)
                .total_cost, 6.0);
  const std::vector<Node> goals{goal};
  EXPECT_EQ(Dijkstra::SearchMultiGoal(graph, context, start, goals).total_cost,
            6.0);
  EXPECT_EQ(AStar::SearchMultiGoal(graph, context, start, goals, NoEstimate)
                .total_cost, 6.0);
}

// The same in the queue of BFS and on the stack of DFS. The one way to the
// goal leads over the vertex that waits last.
TEST(ManyEdgesTest, BfsAndDfsReachEveryVertexWhileManyWait) {
  const int64_t count = 70000;
  const Node start{0};
  const Node goal{count + 1};
  Graph<Node> graph;
  for (int64_t id = 1; id <= count; ++id) graph.AddEdge(start, Node{id}, 1.0);
  graph.AddEdge(Node{count}, goal, 1.0);
  SearchContext<Node> context;
  EXPECT_EQ(BFS::Search(graph, context, start, goal).size(), 3u);
  EXPECT_EQ(DFS::Search(graph, context, start, goal).size(), 3u);
  EXPECT_TRUE(BFS::TraverseAll(graph, context, start));
  EXPECT_EQ(context.GetNodesExpanded(), static_cast<size_t>(count + 2));
  EXPECT_TRUE(DFS::TraverseAll(graph, context, start));
  EXPECT_EQ(context.GetNodesExpanded(), static_cast<size_t>(count + 2));
}

TEST(ManyEdgesTest, ClearOfALargeContextLeavesNoEntry) {
  SearchContext<Node> context;
  for (int64_t id = 0; id < 70000; ++id) context.SetGCost(id, 1.0);
  ASSERT_EQ(context.Size(), 70000u);
  context.Clear();
  EXPECT_EQ(context.Size(), 0u);
  EXPECT_TRUE(context.Empty());
  EXPECT_FALSE(context.HasSearchInfo(0));
}

// More vertices and edges than 16 bits count
TEST(ManyEdgesTest, ACopyAndTheListOfEdgesHoldEveryOne) {
  const int64_t count = 70000;
  const std::size_t all = static_cast<std::size_t>(count);
  Graph<Node> graph;
  for (int64_t id = 0; id < count; ++id) {
    graph.AddEdge(Node{id}, Node{(id + 1) % count}, 1.0);
  }
  const Graph<Node> copy(graph);
  Graph<Node> assigned;
  assigned = graph;
  EXPECT_EQ(copy.GetVertexCount(), all);
  EXPECT_EQ(copy.GetEdgeCount(), all);
  EXPECT_EQ(assigned.GetVertexCount(), all);
  EXPECT_EQ(assigned.GetEdgeCount(), all);
  // The form of a const graph, and the other
  EXPECT_EQ(copy.GetAllEdges().size(), all);
  EXPECT_EQ(assigned.GetAllEdges().size(), all);
}

// No vertex the search has expanded waits in its open list
TEST(ManyEdgesTest, NoExpandedVertexOfALongPathIsMarkedAsWaiting) {
  Graph<Node> graph;
  for (int64_t id = 0; id < kDegree; ++id) {
    graph.AddEdge(Node{id}, Node{id + 1}, 1.0);
  }
  const Node start{0};
  const Node goal{kDegree};
  SearchContext<Node> context;
  const auto marked = [&context] {
    int count = 0;
    for (int64_t id = 0; id <= kDegree; ++id) {
      const auto& info = context.GetSearchInfo(id);
      EXPECT_TRUE(info.GetChecked());
      if (info.GetInOpenList()) ++count;
    }
    return count;
  };
  Dijkstra::Search(graph, context, start, goal);
  EXPECT_EQ(marked(), 0);
  Dijkstra::SearchWithLimits(graph, context, start, goal,
                             SearchLimits::MaxExpansions(1000000));
  EXPECT_EQ(marked(), 0);
  Dijkstra::SearchMultiGoal(graph, context, start, std::vector<Node>{goal});
  EXPECT_EQ(marked(), 0);
}

TEST(ManyEdgesTest, ResetOfALargeContextForgetsTheStart) {
  SearchContext<Node> context(70000);
  context.SetStartVertexId(3);
  context.Reset();
  EXPECT_FALSE(context.HasStartVertex());
}

// More vertices than 16 bits count, on one path
TEST(ManyEdgesTest, ALongPathIsCountedAndResetInFull) {
  const int64_t count = 70000;
  Graph<Node> graph;
  for (int64_t id = 0; id + 1 < count; ++id) {
    graph.AddEdge(Node{id}, Node{id + 1}, 1.0);
  }
  SearchContext<Node> context;
  const auto whole = Dijkstra::SearchWithResult(graph, context, Node{0},
                                                Node{count - 1});
  EXPECT_EQ(whole.path.size(), static_cast<std::size_t>(count));
  EXPECT_EQ(whole.total_cost, static_cast<double>(count - 1));
  EXPECT_EQ(whole.nodes_expanded, static_cast<std::size_t>(count));
  EXPECT_EQ(context.GetNodesExpanded(), static_cast<std::size_t>(count));

  EXPECT_TRUE(BFS::IsReachable(graph, Node{0}, Node{count - 1}));
  EXPECT_TRUE(DFS::IsReachable(graph, Node{0}, Node{count - 1}));
  EXPECT_FALSE(BFS::IsReachable(graph, Node{count - 1}, Node{0}));
  EXPECT_FALSE(DFS::IsReachable(graph, Node{count - 1}, Node{0}));

  // The vertices the search met last are free for the next one
  const auto end = Dijkstra::Search(graph, context, Node{count - 10},
                                    Node{count - 1});
  EXPECT_EQ(end.size(), 10u);
}

TEST(EndsOfTheIdRangeTest, AVertexIsFoundAndRemoved) {
  for (int64_t id : {kSmallest, kLargest}) {
    Graph<Node> graph;
    graph.AddEdge(Node{id}, Node{0}, 1.0);
    EXPECT_TRUE(graph.HasVertex(id)) << id;
    EXPECT_TRUE(graph.HasEdge(Node{id}, Node{0})) << id;
    graph.RemoveVertex(id);
    EXPECT_FALSE(graph.HasVertex(id)) << id;
    EXPECT_EQ(graph.GetVertexCount(), 1u) << id;
    EXPECT_EQ(graph.GetEdgeCount(), 0u) << id;
  }
}

TEST(EndsOfTheIdRangeTest, ASearchStartsPassesAndEndsThere) {
  Graph<Node> graph;
  const std::vector<int64_t> ids{kSmallest, 0, kLargest, -1, 1};
  for (std::size_t i = 0; i < ids.size(); ++i) {
    graph.AddEdge(Node{ids[i]}, Node{ids[(i + 1) % ids.size()]}, 1.0);
  }
  SearchContext<Node> context;
  for (int64_t from : ids) {
    for (int64_t to : ids) {
      const std::size_t start = static_cast<std::size_t>(
          std::find(ids.begin(), ids.end(), from) - ids.begin());
      std::vector<int64_t> expected;
      for (std::size_t i = start;; ++i) {
        expected.push_back(ids[i % ids.size()]);
        if (expected.back() == to) break;
      }
      const auto ids_of = [](const Path<Node>& path) {
        std::vector<int64_t> result;
        for (const Node& node : path) result.push_back(node.id);
        return result;
      };
      EXPECT_EQ(ids_of(Dijkstra::Search(graph, context, from, to)), expected);
      EXPECT_EQ(ids_of(AStar::Search(graph, context, from, to, NoEstimate)),
                expected);
      EXPECT_EQ(ids_of(BFS::Search(graph, context, from, to)), expected);
      EXPECT_EQ(ids_of(DFS::Search(graph, context, from, to)), expected);
    }
  }
}

TEST(EndsOfTheIdRangeTest, AnUnsignedStateKeepsEveryBitOfItsId) {
  const std::uint64_t state = (std::uint64_t{1} << 40) + 7;
  EXPECT_EQ(DefaultIndexer<std::uint64_t>()(state),
            static_cast<int64_t>(state));
}

TEST(EndsOfTheIdRangeTest, AVertexOfANegativeIdHasAttributes) {
  SearchContext<Node> context;
  context.SetVertexAttribute(-5, "name", 1);
  EXPECT_TRUE(context.HasVertexAttribute(-5, "name"));
  EXPECT_EQ(context.GetVertexAttributeKeys(-5),
            std::vector<std::string>{"name"});
}

TEST(EndsOfTheIdRangeTest, AParentOfIdMinusOneIsListed) {
  SearchContext<Node> context;
  context.SetParent(3, -1);
  EXPECT_EQ(context.GetVertexAttributeKeys(3).size(), 1u);
}

TEST(EndsOfTheIdRangeTest, TheErrorForAnAbsentEntryHoldsItsWholeId) {
  const int64_t id = (int64_t{1} << 40) + 7;
  const SearchContext<Node> context;
  try {
    context.GetSearchInfo(id);
    FAIL() << "an entry that is not there was found";
  } catch (const ElementNotFoundError& error) {
    EXPECT_EQ(error.GetElementId(), id);
  }
}

TEST(ManyAttributesTest, EveryAttributeIsCountedAndTheEmptyNameIsOne) {
  AttributeMap attributes;
  attributes.SetAttribute("", 1);
  EXPECT_EQ(attributes.GetAttributeKeys(), std::vector<std::string>{""});
  const AttributeMap copy(attributes);
  EXPECT_TRUE(copy.HasAttribute(""));
  for (int i = 0; i < 299; ++i) attributes.SetAttribute(std::to_string(i), i);
  EXPECT_EQ(attributes.AttributeCount(), 300u);

  // Each is listed once, and a copy and an assigned map have them all
  std::vector<std::string> names = attributes.GetAttributeKeys();
  std::sort(names.begin(), names.end());
  EXPECT_EQ(std::unique(names.begin(), names.end()), names.end());
  EXPECT_EQ(names.size(), 300u);
  const AttributeMap copied(attributes);
  AttributeMap assigned;
  assigned = attributes;
  EXPECT_EQ(copied.AttributeCount(), 300u);
  EXPECT_EQ(assigned.AttributeCount(), 300u);
  for (int i = 0; i < 299; ++i) {
    ASSERT_EQ(copied.GetAttribute<int>(std::to_string(i)), i);
    ASSERT_EQ(assigned.GetAttribute<int>(std::to_string(i)), i);
    ASSERT_EQ(assigned.GetAttributeOr<int>(std::to_string(i), -1), i);
  }
}

// A name of a few characters may be stored in another way than a long one
TEST(ManyAttributesTest, ALongNameIsServedByEveryFunction) {
  for (const std::size_t length : {std::size_t{1}, std::size_t{40},
                                   std::size_t{5000}}) {
    SCOPED_TRACE(length);
    const std::string name(length, 'n');
    AttributeMap attributes;
    attributes.SetAttribute(name, 7);
    EXPECT_TRUE(attributes.HasAttribute(name));
    EXPECT_FALSE(attributes.HasAttribute(name + "n"));
    EXPECT_EQ(attributes.GetAttribute<int>(name), 7);
    EXPECT_EQ(attributes.GetAttributeOr<int>(name, 0), 7);
    EXPECT_EQ(attributes.GetAttributeOr<int>(name + "n", 3), 3);
    EXPECT_EQ(attributes.GetAttributeKeys(), std::vector<std::string>{name});
    EXPECT_TRUE(attributes.RemoveAttribute(name));
    EXPECT_FALSE(attributes.HasAttribute(name));
  }
}

TEST(ManyAttributesTest, ACounterCountsOnFromANegativeValue) {
  SearchContext<Node> context;
  context.SetContextAttribute("count", int64_t{-5});
  EXPECT_EQ(context.IncrementContextCounter("count"), -4);
}

// Text given as an array of characters is kept as a std::string
TEST(ManyAttributesTest, ALongTextIsKeptInFull) {
  char text[5001];
  std::fill(text, text + 5000, 't');
  text[5000] = '\0';
  AttributeMap attributes;
  attributes.SetAttribute("array", text);
  attributes.SetAttribute("string", std::string(text));
  EXPECT_EQ(attributes.GetAttribute<std::string>("array"),
            std::string(5000, 't'));
  EXPECT_EQ(attributes.GetAttribute<std::string>("string"),
            std::string(5000, 't'));
}

TEST(ManyAttributesTest, ClearAttributesRemovesEveryName) {
  AttributeMap attributes;
  for (int i = 0; i < 1500; ++i) attributes.SetAttribute(std::to_string(i), i);
  attributes.ClearAttributes();
  EXPECT_EQ(attributes.AttributeCount(), 0u);
  EXPECT_FALSE(attributes.HasAttribute("7"));
  EXPECT_TRUE(attributes.GetAttributeKeys().empty());
}

}  // namespace
