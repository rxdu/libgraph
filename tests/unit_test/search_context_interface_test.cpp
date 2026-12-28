/*
 * search_context_interface_test.cpp
 *
 * What a SearchContext keeps and returns where release 4.0.0 changed it:
 * a vertex of any id, the path to a vertex the search did not reach, the
 * cost accessors. docs/adr/0017 holds the decision behind each test.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cstdint>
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

double ZeroHeuristic(Node, Node) { return 0.0; }

std::vector<int64_t> Ids(const std::vector<Node>& path) {
  std::vector<int64_t> ids;
  for (const Node& node : path) ids.push_back(node.id);
  return ids;
}

using IdList = std::vector<int64_t>;

// ---------------------------------------------------------------------
// A vertex whose id is -1 is a vertex like any other
// ---------------------------------------------------------------------

// The cheapest path from 0 to 1 leads through the vertex -1
Graph<Node> GraphThroughMinusOne() {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{-1}, 1.0);
  graph.AddEdge(Node{-1}, Node{1}, 1.0);
  graph.AddEdge(Node{0}, Node{1}, 5.0);
  return graph;
}

TEST(VertexMinusOneTest, DijkstraAndAStarFindAPathThroughIt) {
  const Graph<Node> graph = GraphThroughMinusOne();
  SearchContext<Node> context;

  EXPECT_EQ(Ids(Dijkstra::Search(graph, context, Node{0}, Node{1})),
            (IdList{0, -1, 1}));
  EXPECT_TRUE(context.HasParent(1));
  EXPECT_EQ(context.GetParent(1), -1);
  EXPECT_TRUE(context.HasParent(-1));
  EXPECT_EQ(context.GetParent(-1), 0);
  EXPECT_FALSE(context.HasParent(0)) << "the start has no parent";
  EXPECT_EQ(context.GetParent(0), -1);

  EXPECT_EQ(Ids(AStar::Search(graph, context, Node{0}, Node{1}, ZeroHeuristic)),
            (IdList{0, -1, 1}));

  const auto result = Dijkstra::SearchMultiGoal(
      graph, context, Node{0}, std::vector<Node>{Node{1}});
  EXPECT_EQ(Ids(result.path), (IdList{0, -1, 1}));
  EXPECT_EQ(result.total_cost, 2.0);
}

TEST(VertexMinusOneTest, ItCanBeTheGoal) {
  const Graph<Node> graph = GraphThroughMinusOne();
  SearchContext<Node> context;

  EXPECT_EQ(Ids(Dijkstra::Search(graph, context, Node{0}, Node{-1})),
            (IdList{0, -1}));
  EXPECT_EQ(Ids(AStar::Search(graph, context, Node{0}, Node{-1},
                              ZeroHeuristic)),
            (IdList{0, -1}));
  EXPECT_EQ(Ids(BFS::Search(graph, context, Node{0}, Node{-1})),
            (IdList{0, -1}));
  EXPECT_EQ(Ids(DFS::Search(graph, context, Node{0}, Node{-1})),
            (IdList{0, -1}));

  const auto result = Dijkstra::SearchMultiGoal(
      graph, context, Node{0}, std::vector<Node>{Node{-1}});
  EXPECT_TRUE(result.found);
  EXPECT_EQ(result.goal_vertex_id, -1);
  EXPECT_EQ(Ids(result.path), (IdList{0, -1}));
}

TEST(VertexMinusOneTest, ItCanBeTheStart) {
  const Graph<Node> graph = GraphThroughMinusOne();
  SearchContext<Node> context;

  EXPECT_EQ(Ids(Dijkstra::Search(graph, context, Node{-1}, Node{1})),
            (IdList{-1, 1}));
  EXPECT_TRUE(context.HasStartVertex());
  EXPECT_EQ(context.GetStartVertexId(), -1);
  EXPECT_FALSE(context.HasParent(-1));

  EXPECT_EQ(Ids(AStar::Search(graph, context, Node{-1}, Node{1},
                              ZeroHeuristic)),
            (IdList{-1, 1}));
  EXPECT_EQ(Ids(BFS::Search(graph, context, Node{-1}, Node{1})),
            (IdList{-1, 1}));
  EXPECT_EQ(Ids(DFS::Search(graph, context, Node{-1}, Node{1})),
            (IdList{-1, 1}));

  // A start that is its own goal
  EXPECT_EQ(Ids(Dijkstra::Search(graph, context, Node{-1}, Node{-1})),
            (IdList{-1}));
  EXPECT_EQ(Ids(BFS::Search(graph, context, Node{-1}, Node{-1})),
            (IdList{-1}));
  EXPECT_EQ(Ids(DFS::Search(graph, context, Node{-1}, Node{-1})),
            (IdList{-1}));
}

TEST(VertexMinusOneTest, BfsAndDfsWalkThroughIt) {
  // The only way from 0 to 1 leads through -1
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{-1}, 1.0);
  graph.AddEdge(Node{-1}, Node{1}, 1.0);
  SearchContext<Node> context;

  EXPECT_EQ(Ids(BFS::Search(graph, context, Node{0}, Node{1})),
            (IdList{0, -1, 1}));
  EXPECT_EQ(Ids(DFS::Search(graph, context, Node{0}, Node{1})),
            (IdList{0, -1, 1}));
  EXPECT_EQ(DFS::SearchWithResult(graph, context, Node{0}, Node{1}).total_cost,
            2.0);
}

TEST(VertexMinusOneTest, AnIntegerStateOfMinusOne) {
  Graph<int> graph;
  graph.AddEdge(0, -1, 1.0);
  graph.AddEdge(-1, 1, 1.0);
  EXPECT_EQ(Dijkstra::Search(graph, 0, 1), (std::vector<int>{0, -1, 1}));
  EXPECT_EQ(BFS::Search(graph, -1, 1), (std::vector<int>{-1, 1}));
}

TEST(VertexMinusOneTest, AContextThatHoldsNoStartSaysSo) {
  SearchContext<Node> context;
  EXPECT_FALSE(context.HasStartVertex());
  EXPECT_EQ(context.GetStartVertexId(), -1);

  context.SetStartVertexId(-1);
  EXPECT_TRUE(context.HasStartVertex());
  EXPECT_EQ(context.GetStartVertexId(), -1);

  SearchContext<Node> moved(std::move(context));
  EXPECT_TRUE(moved.HasStartVertex());
  EXPECT_FALSE(context.HasStartVertex());  // NOLINT: a moved-from context is empty

  SearchContext<Node> assigned;
  assigned = std::move(moved);
  EXPECT_TRUE(assigned.HasStartVertex());
  EXPECT_FALSE(moved.HasStartVertex());  // NOLINT

  assigned.Reset();
  EXPECT_FALSE(assigned.HasStartVertex());
}

TEST(VertexMinusOneTest, AParentIsSetAndCleared) {
  SearchContext<Node> context;
  EXPECT_FALSE(context.HasParent(3)) << "the context holds nothing for it";

  auto& info = context.GetSearchInfo(3);
  EXPECT_FALSE(info.HasParent());
  EXPECT_EQ(info.GetParent(), -1);

  info.SetParent(-1);
  EXPECT_TRUE(info.HasParent()) << "-1 is the id of a vertex";
  EXPECT_EQ(info.GetParent(), -1);
  EXPECT_TRUE(context.HasParent(3));
  EXPECT_TRUE(info.HasAttribute("parent_id"));

  info.ClearParent();
  EXPECT_FALSE(info.HasParent());
  EXPECT_EQ(info.GetParent(), -1);
  EXPECT_FALSE(info.HasAttribute("parent_id"));

  info.SetParent(8);
  SearchContext<Node>::SearchVertexInfo copy(info);
  EXPECT_TRUE(copy.HasParent());
  info.Reset();
  EXPECT_FALSE(info.HasParent());
}

// ---------------------------------------------------------------------
// The path to a vertex the last search did not reach is empty
// ---------------------------------------------------------------------

TEST(UnreachedVertexTest, ThePathIsEmptyWhateverTheContextHeldBefore) {
  // 3 cannot be reached from 0
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{3}, Node{1}, 1.0);

  SearchContext<Node> fresh;
  Dijkstra::Search(graph, fresh, Node{0}, Node{1});
  ASSERT_FALSE(fresh.HasSearchInfo(3));
  EXPECT_TRUE(fresh.ReconstructPath(&graph, 3).empty());
  double cost = 7.0;
  EXPECT_TRUE(fresh.ReconstructPath(&graph, 3, cost).empty());
  EXPECT_EQ(cost, 0.0);

  // A context whose earlier search met the vertex
  SearchContext<Node> reused;
  Dijkstra::Search(graph, reused, Node{3}, Node{1});
  Dijkstra::Search(graph, reused, Node{0}, Node{1});
  ASSERT_TRUE(reused.HasSearchInfo(3));
  EXPECT_TRUE(reused.ReconstructPath(&graph, 3).empty());
  cost = 7.0;
  EXPECT_TRUE(reused.ReconstructPath(&graph, 3, cost).empty());
  EXPECT_EQ(cost, 0.0);

  // A context that no search has used
  SearchContext<Node> unused;
  EXPECT_TRUE(unused.ReconstructPath(&graph, 0).empty());
  EXPECT_TRUE(unused.ReconstructPath(&graph, 99).empty());
}

TEST(UnreachedVertexTest, TheStartIsReachedAndItsPathIsItself) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  SearchContext<Node> context;
  Dijkstra::Search(graph, context, Node{0}, Node{1});
  EXPECT_EQ(Ids(context.ReconstructPath(&graph, 0)), (IdList{0}));

  // A start set by hand, for which the context holds nothing
  SearchContext<Node> by_hand;
  by_hand.SetStartVertexId(1);
  EXPECT_EQ(Ids(by_hand.ReconstructPath(&graph, 1)), (IdList{1}));
  EXPECT_TRUE(by_hand.ReconstructPath(&graph, 0).empty());
}

// A context filled by hand, with no start: a vertex without a parent is
// not reached, also when it is the only vertex the context holds. Release
// 3.x looked for another vertex without a parent to decide.
TEST(UnreachedVertexTest, WithoutAStartAVertexWithoutAParentIsNotReached) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{1}, Node{2}, 1.0);

  SearchContext<Node> context;
  context.GetSearchInfo(0);
  EXPECT_TRUE(context.ReconstructPath(&graph, 0).empty());

  // The parent links still give the path to a vertex that has a parent
  context.SetParent(1, 0);
  context.SetParent(2, 1);
  EXPECT_EQ(Ids(context.ReconstructPath(&graph, 2)), (IdList{0, 1, 2}));
  EXPECT_TRUE(context.ReconstructPath(&graph, 0).empty());
}

// A strategy written for 3.x says "no parent" for its start with
// SetParent(-1). The start of a search has no parent whatever its strategy
// wrote.
template <typename State, typename Cost, typename Indexer>
class OldStyleStrategy
    : public SearchStrategy<OldStyleStrategy<State, Cost, Indexer>, State,
                            Cost, Indexer> {
 public:
  using Base =
      SearchStrategy<OldStyleStrategy<State, Cost, Indexer>, State, Cost, Indexer>;
  using vertex_iterator = typename Base::vertex_iterator;
  using SearchInfo = typename Base::SearchInfo;

  Cost GetPriorityImpl(const SearchInfo& info) const {
    return info.template GetGCost<Cost>();
  }
  void InitializeVertexImpl(SearchInfo& info, vertex_iterator, vertex_iterator,
                            typename Base::SearchContextType&) const {
    info.SetGCost(Cost{});
    info.SetParent(-1);
  }
  bool RelaxVertexImpl(SearchInfo& current, SearchInfo& successor,
                       vertex_iterator, vertex_iterator, const Cost& edge_cost,
                       typename Base::SearchContextType&) const {
    const Cost cost = current.template GetGCost<Cost>() + edge_cost;
    if (cost < successor.template GetGCost<Cost>()) {
      successor.SetGCost(cost);
      return true;
    }
    return false;
  }
  using Base::IsGoalReachedImpl;
  using Base::ProcessVertexImpl;
};

TEST(VertexMinusOneTest, TheStartOfASearchHasNoParentWhateverItsStrategyWrote) {
  const Graph<Node> graph = GraphThroughMinusOne();
  using Strategy = OldStyleStrategy<Node, double, DefaultIndexer<Node>>;
  using Algorithm =
      SearchAlgorithm<Strategy, Node, double, DefaultIndexer<Node>>;
  const Strategy strategy;
  SearchContext<Node> context;

  EXPECT_EQ(Ids(Algorithm::Search(&graph, context, graph.FindVertex(0),
                                  graph.FindVertex(1), strategy)),
            (IdList{0, -1, 1}));
  EXPECT_FALSE(context.HasParent(0));

  const auto limited = Algorithm::SearchWithLimits(
      &graph, context, graph.FindVertex(0), graph.FindVertex(1), strategy,
      SearchLimits::MaxExpansions(100));
  EXPECT_EQ(Ids(limited.path), (IdList{0, -1, 1}));
  EXPECT_FALSE(context.HasParent(0));

  const auto multi = Algorithm::SearchMultiGoal(
      &graph, context, graph.FindVertex(0), {graph.FindVertex(1)}, strategy);
  EXPECT_EQ(Ids(multi.path), (IdList{0, -1, 1}));
  EXPECT_FALSE(context.HasParent(0));
}

}  // namespace
