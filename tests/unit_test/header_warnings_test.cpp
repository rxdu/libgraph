/*
 * header_warnings_test.cpp
 *
 * Calls each public entry point of the library once, together with
 * graph_reference_overload_test.cpp, which calls the overloads that take
 * the graph by reference. tests/CMakeLists.txt compiles both files with
 * -Wall -Wextra -Wshadow -Wmismatched-tags -Werror, so a warning in a
 * header fails the build. A template gives its warnings only when it is
 * instantiated: an entry point that is called in neither file is not
 * checked.
 *
 * Keep this file free of deprecated calls and of anything else that warns
 * by itself.
 */

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_set>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/tree.hpp"
#include "graph/attributes.hpp"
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

// The two other members DefaultIndexer reads an id from
struct NodeWithIdUnderscore {
  int64_t id_;
};

struct NodeWithGetId {
  int64_t value;
  int64_t GetId() const { return value; }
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
  EXPECT_EQ(queue.size(), 1u);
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
}

// The functions the tests above do not reach. Each is called once, in the
// const form too where there is one.

TEST(HeaderWarningsTest, GraphFunctionsForManyVerticesAndForResults) {
  typedef std::tuple<Node, Node, double> EdgeSpec;
  GraphType graph;
  graph.AddVertices({Node{0}, Node{1}, Node{2}, Node{3}});
  graph.AddEdges({EdgeSpec(Node{0}, Node{1}, 1.0),
                  EdgeSpec(Node{1}, Node{2}, 1.0)});
  EXPECT_TRUE(graph.AddVertexWithResult(Node{4}).second);
  EXPECT_FALSE(graph.AddVertexWithResult(Node{4}).second);
  EXPECT_TRUE(graph.AddEdgeWithResult(Node{2}, Node{3}, 1.0));
  EXPECT_TRUE(graph.AddUndirectedEdgeWithResult(Node{3}, Node{4}, 2.0));
  const GraphType& const_graph = graph;

  EXPECT_TRUE(const_graph.HasVertex(Node{4}));
  EXPECT_TRUE(const_graph.HasVertex(4));
  EXPECT_EQ(const_graph.GetInDegree(3), 2u);
  EXPECT_EQ(const_graph.GetOutDegree(3), 1u);
  EXPECT_EQ(const_graph.GetVertexDegree(3), 3u);
  EXPECT_EQ(const_graph.GetNeighbors(3).size(), 1u);
  EXPECT_EQ(graph.GetAllEdges().size(), 5u);
  EXPECT_EQ(const_graph.GetAllEdges().size(), 5u);
  EXPECT_FALSE(const_graph.empty());
  EXPECT_EQ(const_graph.size(), 5u);

  EXPECT_EQ(graph.GetVertex(3)->vertex_id, 3);
  EXPECT_EQ(graph.GetVertex(Node{3})->vertex_id, 3);
  EXPECT_EQ(const_graph.GetVertex(3)->vertex_id, 3);
  EXPECT_EQ(const_graph.GetVertex(Node{3})->vertex_id, 3);
  EXPECT_EQ(const_graph.GetVertex(99), nullptr);
  EXPECT_EQ(graph.GetVertexSafe(3).vertex_id, 3);
  EXPECT_EQ(const_graph.GetVertexSafe(3).vertex_id, 3);
  EXPECT_THROW(const_graph.GetVertexSafe(99), ElementNotFoundError);
  EXPECT_EQ(graph.FindVertex(3)->vertex_id, 3);
  EXPECT_EQ(const_graph.FindVertex(3)->vertex_id, 3);
  EXPECT_EQ(const_graph.FindVertex(Node{3})->vertex_id, 3);

  const_graph.ValidateEdgeWeight(1.0);
  EXPECT_THROW(const_graph.ValidateEdgeWeight(-1.0), InvalidArgumentError);
  const_graph.ValidateAllEdgeWeights();
  const_graph.ValidateStructure();

  EXPECT_EQ(graph.RemoveUndirectedEdge(Node{3}, Node{4}), 2u);
  EXPECT_TRUE(graph.RemoveVertexWithResult(Node{4}));
  EXPECT_FALSE(graph.RemoveVertexWithResult(4));
  graph.RemoveVertex(3);
  graph.RemoveVertices({Node{2}});
  EXPECT_EQ(graph.GetVertexCount(), 2u);

  GraphType other;
  graph.swap(other);
  EXPECT_TRUE(graph.empty());
  other.ClearAll();
  EXPECT_TRUE(other.empty());
}

TEST(HeaderWarningsTest, GraphIterators) {
  GraphType graph = MakeGraph();
  const GraphType& const_graph = graph;

  std::size_t counted = 0;
  for (auto it = graph.vertex_begin(); it != graph.vertex_end(); it++) {
    ++counted;
  }
  for (auto it = const_graph.vertex_begin(); it != const_graph.vertex_end();
       it++) {
    ++counted;
  }
  for (auto it = const_graph.vertex_cbegin(); it != const_graph.vertex_cend();
       ++it) {
    ++counted;
  }
  for (const auto& vertex : const_graph.vertices()) {
    counted += vertex.vertex_id >= 0 ? 1u : 0u;
  }
  EXPECT_EQ(counted, 16u);

  GraphType::vertex_iterator first = graph.FindVertex(0);
  GraphType::vertex_iterator second = graph.FindVertex(1);
  first.swap(second);
  EXPECT_EQ(first->vertex_id, 1);
  EXPECT_EQ(first.base()->first, 1);
  GraphType::const_vertex_iterator const_first = first;
  GraphType::const_vertex_iterator const_second = const_graph.FindVertex(0);
  const_first.swap(const_second);
  EXPECT_EQ(const_first->vertex_id, 0);
  EXPECT_EQ(const_first.base()->first, 0);
  EXPECT_EQ(GraphType::vertex_iterator(), GraphType::vertex_iterator());
  EXPECT_EQ(GraphType::const_vertex_iterator(),
            GraphType::const_vertex_iterator());
}

TEST(HeaderWarningsTest, VertexAndEdgeFunctions) {
  GraphType graph = MakeGraph();
  auto* vertex = graph.GetVertex(0);
  const auto* const_vertex = vertex;

  EXPECT_EQ(const_vertex->GetVertexID(), 0);
  EXPECT_EQ(vertex->GetState().id, 0);
  EXPECT_EQ(const_vertex->GetState().id, 0);
  EXPECT_NE(vertex->edge_begin(), vertex->edge_end());
  EXPECT_NE(const_vertex->edge_begin(), const_vertex->edge_end());
  EXPECT_TRUE(const_vertex->CheckNeighbour(1));
  EXPECT_TRUE(const_vertex->CheckNeighbour(Node{3}));
  EXPECT_FALSE(const_vertex->CheckNeighbour(2));
  EXPECT_EQ(vertex->FindEdge(3)->cost, 5.0);
  EXPECT_EQ(vertex->FindEdge(Node{3})->cost, 5.0);
  EXPECT_EQ(const_vertex->FindEdge(3)->cost, 5.0);
  EXPECT_EQ(const_vertex->FindEdge(Node{3})->cost, 5.0);
  EXPECT_EQ(vertex->GetNeighbours().size(), 2u);
  EXPECT_EQ(const_vertex->GetNeighbours().size(), 2u);

  auto edge = vertex->FindEdge(3);
  const auto& const_edge = *edge;
  EXPECT_EQ(edge->GetSource(), vertex);
  EXPECT_EQ(const_edge.GetSource(), vertex);
  EXPECT_EQ(edge->GetDestination()->vertex_id, 3);
  EXPECT_EQ(const_edge.GetDestination()->vertex_id, 3);
  edge->SetCost(4.0);
  EXPECT_EQ(const_edge.GetCost(), 4.0);
}

TEST(HeaderWarningsTest, TreeFunctionsOfTheRootTheChildrenAndTheLeaves) {
  typedef std::tuple<Node, Node, double> EdgeSpec;
  Tree<Node, double> tree;
  tree.AddRoot(Node{0});
  tree.AddEdges({EdgeSpec(Node{0}, Node{1}, 1.0),
                 EdgeSpec(Node{0}, Node{2}, 1.0),
                 EdgeSpec(Node{1}, Node{3}, 1.0)});
  tree.AddUndirectedEdge(Node{1}, Node{4}, 1.0);
  // Both take two vertices of the tree, and vertex 9 is not one
  EXPECT_FALSE(tree.AddEdgeWithResult(Node{0}, Node{9}, 1.0));
  EXPECT_FALSE(tree.AddUndirectedEdgeWithResult(Node{0}, Node{9}, 1.0));
  const Tree<Node, double>& const_tree = tree;

  EXPECT_EQ(tree.GetRootVertex()->vertex_id, 0);
  EXPECT_EQ(const_tree.GetRootVertex()->vertex_id, 0);
  EXPECT_EQ(tree.GetParentVertex(3)->vertex_id, 1);
  EXPECT_EQ(const_tree.GetParentVertex(3)->vertex_id, 1);
  EXPECT_EQ(const_tree.GetParentVertex(Node{3})->vertex_id, 1);
  EXPECT_EQ(const_tree.GetVertexDepth(3), 2);
  EXPECT_EQ(const_tree.GetLeafNodes().size(), 3u);
  EXPECT_EQ(const_tree.GetChildren(1).size(), 2u);
  EXPECT_EQ(const_tree.GetChildren(Node{0}).size(), 2u);
  EXPECT_EQ(const_tree.GetSubtreeSize(1), 3u);
  EXPECT_EQ(const_tree.GetSubtreeSize(Node{0}), 5u);
  EXPECT_TRUE(const_tree.IsConnected());
  EXPECT_EQ(const_tree.AsGraph().GetEdgeCount(), 4u);

  EXPECT_EQ(tree.RemoveUndirectedEdge(Node{1}, Node{4}), 1u);
  tree.RemoveSubtree(1);
  EXPECT_FALSE(const_tree.AsGraph().HasVertex(3));

  Tree<Node, double> other;
  tree.swap(other);
  Tree<Node, double> moved(std::move(other));
  EXPECT_EQ(moved.GetRootVertex()->vertex_id, 0);
}

TEST(HeaderWarningsTest, AttributeMapFunctions) {
  AttributeMap attributes;
  const std::string name = "name";
  attributes.SetAttribute("count", 3);
  attributes.SetAttribute(name, std::string("value"));
  attributes.SetAttribute("text", "characters");
  const AttributeMap& const_attributes = attributes;

  EXPECT_EQ(const_attributes.GetAttribute<int>("count"), 3);
  EXPECT_EQ(const_attributes.GetAttribute<std::string>("text"), "characters");
  EXPECT_EQ(const_attributes.GetAttributeOr<int>("absent", 7), 7);
  EXPECT_TRUE(const_attributes.HasAttribute("count"));
  EXPECT_EQ(const_attributes.AttributeCount(), 3u);
  EXPECT_FALSE(const_attributes.IsEmpty());
  EXPECT_EQ(const_attributes.GetAttributeKeys().size(), 3u);

  AttributeMap copy(const_attributes);
  AttributeMap moved(std::move(copy));
  copy = moved;
  moved = std::move(copy);
  EXPECT_TRUE(moved.RemoveAttribute("count"));
  moved.ClearAttributes();
  EXPECT_TRUE(moved.IsEmpty());
}

TEST(HeaderWarningsTest, PriorityQueueConstructors) {
  DynamicPriorityQueue<Item, ItemLess> with_capacity(4);
  DynamicPriorityQueue<Item, ItemLess> with_comparator(4, ItemLess());
  DynamicPriorityQueue<Item, ItemLess> with_indexer(4, ItemLess(),
                                                    DefaultIndexer<Item>());
  DynamicPriorityQueue<Item, ItemLess> from_elements(
      std::vector<Item>{Item{1, 3.0}, Item{2, 1.0}});
  EXPECT_TRUE(with_capacity.Empty());
  EXPECT_TRUE(with_comparator.Empty());
  EXPECT_TRUE(with_indexer.Empty());
  EXPECT_EQ(from_elements.Peek().id, 2);
}

TEST(HeaderWarningsTest, SearchContextFunctions) {
  const GraphType graph = MakeGraph();
  ContextType context(8);
  EXPECT_GE(context.Capacity(), 8u);
  EXPECT_TRUE(context.Empty());

  ASSERT_EQ(Dijkstra::Search(&graph, context, Node{0}, Node{3}).size(), 4u);
  const ContextType& const_context = context;
  EXPECT_EQ(const_context.Size(), 4u);
  EXPECT_GT(const_context.GetNodesExpanded(), 0u);
  EXPECT_FALSE(const_context.IsMultiGoalSearch());
  EXPECT_TRUE(const_context.HasStartVertex());
  EXPECT_EQ(const_context.GetStartVertexId(), 0);
  EXPECT_TRUE(const_context.HasSearchInfo(3));
  EXPECT_EQ(const_context.GetGCost(3), 3.0);
  EXPECT_EQ(const_context.GetGCost<double>(3), 3.0);
  EXPECT_TRUE(const_context.HasParent(3));
  EXPECT_EQ(const_context.GetParent(3), 2);
  EXPECT_EQ(const_context.GetSearchInfo(3).GetParent(), 2);
  EXPECT_EQ(context.GetSearchInfo(3).GetParent(), 2);
  EXPECT_EQ(context.GetSearchInfo(graph.FindVertex(3)).GetParent(), 2);
  EXPECT_EQ(const_context.GetSearchInfo(graph.FindVertex(3)).GetParent(), 2);
  GraphType changeable = MakeGraph();
  EXPECT_FALSE(
      context.GetSearchInfo(changeable.FindVertex(0)).HasParent());
  EXPECT_FALSE(
      const_context.GetSearchInfo(changeable.FindVertex(0)).HasParent());

  double path_cost = 0.0;
  EXPECT_EQ(const_context.ReconstructPath(&graph, 3).size(), 4u);
  EXPECT_EQ(const_context.ReconstructPath(&graph, 3, path_cost).size(), 4u);
  EXPECT_EQ(path_cost, 3.0);

  context.SetContextAttribute("label", 5);
  EXPECT_TRUE(const_context.HasContextAttribute("label"));
  EXPECT_EQ(const_context.GetContextAttribute<int>("label"), 5);
  EXPECT_EQ(const_context.GetContextAttributeOr<int>("absent", 9), 9);
  EXPECT_EQ(context.IncrementContextCounter("counter"), 1);
  context.SetVertexAttribute(3, "mark", 2);
  EXPECT_TRUE(const_context.HasVertexAttribute(3, "mark"));
  EXPECT_EQ(const_context.GetVertexAttribute<int>(3, "mark"), 2);
  EXPECT_EQ(const_context.GetVertexAttributeOr<int>(3, "absent", 4), 4);
  EXPECT_FALSE(const_context.GetVertexAttributeKeys(3).empty());

  context.SetGCost(3, 6.0);
  context.SetParent(3, 0);
  context.SetStartVertexId(1);
  context.SetMultiGoalSearch(true);
  context.IncrementNodesExpanded();
  context.ResetNodesExpanded();
  EXPECT_EQ(const_context.GetGCost(3), 6.0);
  EXPECT_EQ(const_context.GetParent(3), 0);
  EXPECT_EQ(const_context.GetStartVertexId(), 1);
  EXPECT_TRUE(const_context.IsMultiGoalSearch());
  EXPECT_EQ(const_context.GetNodesExpanded(), 0u);

  // Reset() keeps the entries and Clear() frees them
  context.Reset();
  EXPECT_FALSE(const_context.HasStartVertex());
  EXPECT_EQ(const_context.Size(), 4u);
  context.Clear();
  EXPECT_TRUE(const_context.Empty());
}

TEST(HeaderWarningsTest, SearchVertexInfoFunctions) {
  ContextType context;
  auto& info = context.GetSearchInfo(1);
  const auto& const_info = info;

  info.SetChecked(true);
  info.SetInOpenList(true);
  info.SetGCost(1.0);
  info.SetHCost(2.0);
  info.SetFCost(3.0);
  info.SetParent(7);
  EXPECT_TRUE(const_info.GetChecked());
  EXPECT_TRUE(const_info.GetInOpenList());
  EXPECT_EQ(const_info.GetGCost(), 1.0);
  EXPECT_EQ(const_info.GetHCost(), 2.0);
  EXPECT_EQ(const_info.GetFCost(), 3.0);
  EXPECT_EQ(const_info.GetGCost<double>(), 1.0);
  EXPECT_EQ(const_info.GetHCost<double>(), 2.0);
  EXPECT_EQ(const_info.GetFCost<double>(), 3.0);
  EXPECT_TRUE(const_info.HasParent());
  EXPECT_EQ(const_info.GetParent(), 7);
  EXPECT_EQ(*info.OpenListSlot(), 0u);
  EXPECT_EQ(*const_info.OpenListSlot(), 0u);

  info.SetAttribute("mark", 2);
  EXPECT_TRUE(const_info.HasAttribute("mark"));
  EXPECT_EQ(const_info.GetAttribute<int>("mark"), 2);
  EXPECT_EQ(const_info.GetAttributeOr<int>("absent", 4), 4);
  EXPECT_FALSE(const_info.GetAttributeKeys().empty());
  EXPECT_TRUE(info.RemoveAttribute("mark"));

  auto copy(const_info);
  auto moved(std::move(copy));
  EXPECT_EQ(moved.GetParent(), 7);

  info.ClearParent();
  EXPECT_FALSE(const_info.HasParent());
  info.Reset();
  EXPECT_FALSE(const_info.GetChecked());
}

TEST(HeaderWarningsTest, SearchLimitsAndResults) {
  EXPECT_FALSE(SearchLimits().HasLimits());
  EXPECT_FALSE(SearchLimits::Unlimited().HasLimits());
  EXPECT_TRUE(SearchLimits::MaxExpansions(1).HasLimits());
  EXPECT_TRUE(SearchLimits::Timeout(1).HasLimits());
  EXPECT_FALSE(static_cast<bool>(PathResult<Node, double>()));
  EXPECT_FALSE(static_cast<bool>(MultiGoalResult<Node, double>()));
  EXPECT_GT(CostTraits<double>::infinity(), 0.0);
}

// The entry points with a result and with limits, by pointer here and by
// reference in graph_reference_overload_test.cpp
TEST(HeaderWarningsTest, SearchEntryPointsWithAResultAndWithLimits) {
  const GraphType graph = MakeGraph();
  const std::vector<Node> goals{Node{3}, Node{2}};
  const SearchLimits limits = SearchLimits::MaxExpansions(100);
  ContextType context;

  EXPECT_EQ(
      Dijkstra::SearchWithResult(&graph, context, Node{0}, Node{3}).total_cost,
      3.0);
  EXPECT_TRUE(
      Dijkstra::SearchWithLimits(&graph, context, Node{0}, Node{3}, limits)
          .found);
  EXPECT_EQ(AStar::SearchWithResult(&graph, context, Node{0}, Node{3},
                                    ZeroHeuristic)
                .total_cost,
            3.0);
  EXPECT_TRUE(AStar::SearchWithLimits(&graph, context, Node{0}, Node{3},
                                      ZeroHeuristic, limits)
                  .found);

  EXPECT_EQ(BFS::SearchWithResult(&graph, context, Node{0}, Node{3}).path.size(),
            2u);
  EXPECT_TRUE(
      BFS::SearchWithLimits(&graph, context, Node{0}, Node{3}, limits).found);
  EXPECT_EQ(BFS::SearchMultiGoal(&graph, context, Node{0}, goals).goal_vertex_id,
            3);
  EXPECT_EQ(DFS::SearchWithResult(&graph, context, Node{0}, Node{3}).path.size(),
            4u);
  EXPECT_TRUE(
      DFS::SearchWithLimits(&graph, context, Node{0}, Node{3}, limits).found);
  EXPECT_TRUE(DFS::SearchMultiGoal(&graph, context, Node{0}, goals).found);
}

TEST(HeaderWarningsTest, AssignmentsAndComparisons) {
  GraphType graph = MakeGraph();
  GraphType moved_graph;
  moved_graph = std::move(graph);
  EXPECT_EQ(moved_graph.GetVertexCount(), 4u);

  std::unordered_set<GraphType::vertex_iterator,
                     GraphType::vertex_iterator::Hash,
                     GraphType::vertex_iterator::Equal>
      iterators;
  iterators.insert(moved_graph.FindVertex(0));
  iterators.insert(moved_graph.FindVertex(0));
  EXPECT_EQ(iterators.size(), 1u);

  const auto* vertex = moved_graph.GetVertex(0);
  EXPECT_TRUE(*vertex == *vertex);
  EXPECT_TRUE(*vertex->edge_begin() == *vertex->edge_begin());

  Tree<Node, double> tree;
  tree.AddRoot(Node{0});
  tree.AddEdge(Node{0}, Node{1}, 1.0);
  Tree<Node, double> copied_tree;
  copied_tree = tree;
  Tree<Node, double> moved_tree;
  moved_tree = std::move(tree);
  EXPECT_EQ(copied_tree.GetVertexCount(), 2u);
  EXPECT_EQ(moved_tree.GetVertexCount(), 2u);

  ContextType::SearchVertexInfo info;
  info.SetGCost(2.0);
  ContextType::SearchVertexInfo copied_info;
  copied_info = info;
  ContextType::SearchVertexInfo moved_info;
  moved_info = std::move(info);
  EXPECT_EQ(copied_info.GetGCost(), 2.0);
  EXPECT_EQ(moved_info.GetGCost(), 2.0);
}

TEST(HeaderWarningsTest, ExceptionFunctions) {
  EXPECT_STREQ(GraphException("what").what(), "Graph Error: what");
  const ElementNotFoundError not_found("Vertex", 3);
  EXPECT_EQ(not_found.GetElementId(), 3);
  EXPECT_EQ(not_found.GetElementType(), "Vertex");
  const StructureViolationError violation("single parent", "two parents");
  EXPECT_EQ(violation.GetConstraint(), "single parent");
  const DataCorruptionError corruption("a dangling edge");
  EXPECT_EQ(corruption.GetCorruptionType(), "a dangling edge");
}

TEST(HeaderWarningsTest, DefaultIndexerForEachKindOfState) {
  Node by_id{1};
  NodeWithIdUnderscore by_id_underscore{2};
  NodeWithGetId by_get_id{3};

  EXPECT_EQ(DefaultIndexer<int>()(4), 4);
  EXPECT_EQ(DefaultIndexer<unsigned char>()(5), 5);
  EXPECT_EQ(DefaultIndexer<NodeWithIdUnderscore>()(by_id_underscore), 2);
  EXPECT_EQ(DefaultIndexer<NodeWithGetId>()(by_get_id), 3);
  EXPECT_EQ(DefaultIndexer<Node*>()(&by_id), 1);
  EXPECT_EQ(DefaultIndexer<const Node*>()(&by_id), 1);
  EXPECT_EQ(DefaultIndexer<NodeWithIdUnderscore*>()(&by_id_underscore), 2);
  EXPECT_EQ(DefaultIndexer<NodeWithGetId*>()(&by_get_id), 3);
  EXPECT_EQ(DefaultIndexer<std::shared_ptr<Node>>()(
                std::make_shared<Node>(by_id)),
            1);
  EXPECT_EQ(DefaultIndexer<std::shared_ptr<NodeWithIdUnderscore>>()(
                std::make_shared<NodeWithIdUnderscore>(by_id_underscore)),
            2);
  EXPECT_EQ(DefaultIndexer<std::shared_ptr<NodeWithGetId>>()(
                std::make_shared<NodeWithGetId>(by_get_id)),
            3);

  // A graph of each kind of state instantiates the functions that take one
  Graph<int> of_integers;
  of_integers.AddEdge(1, 2, 1.0);
  Graph<Node*> of_pointers;
  of_pointers.AddVertex(&by_id);
  Graph<std::shared_ptr<NodeWithGetId>> of_shared_pointers;
  of_shared_pointers.AddVertex(std::make_shared<NodeWithGetId>(by_get_id));
  EXPECT_EQ(of_integers.GetVertexCount(), 2u);
  EXPECT_EQ(of_pointers.GetVertexCount(), 1u);
  EXPECT_EQ(of_shared_pointers.GetVertexCount(), 1u);
}

TEST(HeaderWarningsTest, ResultFunctionsAndStrategyConstructors) {
  const GraphType graph = MakeGraph();
  const std::vector<Node> goals{Node{3}};
  ContextType context;

  const auto result = Dijkstra::SearchWithResult(&graph, context, Node{0},
                                                 Node{3});
  EXPECT_FALSE(result.empty());
  EXPECT_EQ(result.size(), 4u);
  const auto multi = Dijkstra::SearchMultiGoal(&graph, context, Node{0}, goals);
  EXPECT_FALSE(multi.empty());
  EXPECT_EQ(multi.size(), 4u);

  // The constructors that no search class uses: a caller may build a
  // strategy and run it through SearchAlgorithm
  typedef double (*Heuristic)(Node, Node);
  const DijkstraStrategy<Node, double, Indexer> dijkstra;
  const AStarStrategy<Node, double, Indexer, Heuristic> astar(ZeroHeuristic);
  const auto start = graph.FindVertex(Node{0});
  const auto goal = graph.FindVertex(Node{3});
  EXPECT_EQ((SearchAlgorithm<DijkstraStrategy<Node, double, Indexer>, Node,
                             double, Indexer>::Search(&graph, context, start,
                                                      goal, dijkstra))
                .size(),
            4u);
  EXPECT_EQ((SearchAlgorithm<AStarStrategy<Node, double, Indexer, Heuristic>,
                             Node, double, Indexer>::Search(
                 &graph, context, start, goal, astar))
                .size(),
            4u);
}

// Integer and narrow cost types reach the overloads of the cost checks that
// a double cost does not
TEST(HeaderWarningsTest, SearchesWithIntegerAndFloatCosts) {
  Graph<Node, int> with_int;
  with_int.AddEdge(Node{1}, Node{2}, 1);
  SearchContext<Node, int> int_context;
  EXPECT_TRUE(Dijkstra::SearchWithResult(with_int, int_context, Node{1},
                                         Node{2})
                  .found);
  EXPECT_TRUE(AStar::SearchWithResult(with_int, int_context, Node{1}, Node{2},
                                      [](Node, Node) { return 0; })
                  .found);
  with_int.ValidateAllEdgeWeights();

  Graph<Node, unsigned> with_unsigned;
  with_unsigned.AddEdge(Node{1}, Node{2}, 1u);
  SearchContext<Node, unsigned> unsigned_context;
  EXPECT_TRUE(Dijkstra::SearchWithResult(with_unsigned, unsigned_context,
                                         Node{1}, Node{2})
                  .found);
  EXPECT_TRUE(AStar::SearchWithResult(with_unsigned, unsigned_context, Node{1},
                                      Node{2}, [](Node, Node) { return 0u; })
                  .found);
  with_unsigned.ValidateAllEdgeWeights();

  Graph<Node, float> with_float;
  with_float.AddEdge(Node{1}, Node{2}, 1.0f);
  SearchContext<Node, float> float_context;
  EXPECT_TRUE(AStar::SearchWithResult(with_float, float_context, Node{1},
                                      Node{2}, [](Node, Node) { return 0.0f; })
                  .found);
}

