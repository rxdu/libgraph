/*
 * search_context_interface_test.cpp
 *
 * What a SearchContext keeps and returns where release 4.0.0 changed it:
 * a vertex of any id, the path to a vertex the search did not reach, the
 * cost accessors. docs/adr/0017 holds the decision behind each test.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <set>
#include <string>
#include <thread>
#include <type_traits>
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

  const auto by_bfs = BFS::SearchMultiGoal(graph, context, Node{0},
                                           std::vector<Node>{Node{-1}});
  EXPECT_TRUE(by_bfs.found);
  EXPECT_EQ(by_bfs.goal_vertex_id, -1);
  EXPECT_EQ(Ids(by_bfs.path), (IdList{0, -1}));
  const auto by_dfs = DFS::SearchMultiGoal(graph, context, Node{0},
                                           std::vector<Node>{Node{-1}});
  EXPECT_TRUE(by_dfs.found);
  EXPECT_EQ(by_dfs.goal_vertex_id, -1);
  EXPECT_EQ(Ids(by_dfs.path), (IdList{0, -1}));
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

// The path is found to have no vertex 3 after the edge to 2 was added up
TEST(UnreachedVertexTest, AnEmptyPathCostsNothing) {
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{2}, 3.0);
  graph.AddEdge(Node{2}, Node{3}, 4.0);
  SearchContext<Node> context;
  ASSERT_EQ(Dijkstra::Search(graph, context, Node{1}, Node{3}).size(), 3u);
  graph.RemoveVertex(3);
  double cost = 7.0;
  EXPECT_TRUE(context.ReconstructPath(&graph, 3, cost).empty());
  EXPECT_EQ(cost, 0.0);
}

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

// A context filled by hand: the parent links may end at a vertex the
// context holds nothing for. That vertex begins the path. The path then has
// one vertex more than the context has entries, which is no cycle; release
// 3.x reported one.
TEST(UnreachedVertexTest, ThePathBeginsAtAVertexTheContextHoldsNothingFor) {
  Graph<Node> graph;
  graph.AddEdge(Node{7}, Node{2}, 1.0);
  graph.AddEdge(Node{2}, Node{3}, 1.0);

  SearchContext<Node> context;
  context.SetParent(2, 7);
  ASSERT_FALSE(context.HasSearchInfo(7));
  EXPECT_EQ(Ids(context.ReconstructPath(&graph, 2)), (IdList{7, 2}));

  context.SetParent(3, 2);
  ASSERT_FALSE(context.HasSearchInfo(7));
  EXPECT_EQ(Ids(context.ReconstructPath(&graph, 3)), (IdList{7, 2, 3}));
  double cost = 0.0;
  EXPECT_EQ(Ids(context.ReconstructPath(&graph, 3, cost)), (IdList{7, 2, 3}));
  EXPECT_EQ(cost, 2.0);

  // A start ends the path, also where it has a parent
  context.SetStartVertexId(2);
  EXPECT_EQ(Ids(context.ReconstructPath(&graph, 3)), (IdList{2, 3}));

  // Links that do go round are still a cycle
  context.SetStartVertexId(99);
  context.SetParent(2, 3);
  EXPECT_THROW(context.ReconstructPath(&graph, 2), DataCorruptionError);
}

// 1 <-> 2 -> 3
Graph<Node> GraphWithAnEdgeBackToTheStart() {
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  graph.AddEdge(Node{2}, Node{1}, 1.0);
  graph.AddEdge(Node{2}, Node{3}, 1.0);
  return graph;
}

TEST(UnreachedVertexTest, AGoalTheLimitLeavesOutHasNoParent) {
  const Graph<Node> graph = GraphWithAnEdgeBackToTheStart();
  SearchContext<Node> context;
  const SearchLimits limits = SearchLimits::MaxExpansions(2);
  EXPECT_TRUE(
      BFS::SearchWithLimits(graph, context, Node{1}, Node{3}, limits).limit_reached);
  EXPECT_FALSE(context.HasParent(3));
  EXPECT_TRUE(context.ReconstructPath(&graph, 3).empty());
  EXPECT_TRUE(
      DFS::SearchWithLimits(graph, context, Node{1}, Node{3}, limits).limit_reached);
  EXPECT_FALSE(context.HasParent(3));
  EXPECT_TRUE(context.ReconstructPath(&graph, 3).empty());
}

TEST(UnreachedVertexTest, AnEdgeBackToTheStartGivesItNoParent) {
  const Graph<Node> graph = GraphWithAnEdgeBackToTheStart();
  SearchContext<Node> context;
  BFS::TraverseAll(graph, context, Node{1});
  EXPECT_FALSE(context.HasParent(1));
  DFS::TraverseAll(graph, context, Node{1});
  EXPECT_FALSE(context.HasParent(1));
}

TEST(MultiGoalHeuristicTest, AGoalListedTwiceIsEstimatedTwice) {
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  SearchContext<Node> context;
  const auto calls_for = [&](const std::vector<Node>& goals) {
    int calls = 0;
    AStar::SearchMultiGoal(graph, context, Node{1}, goals,
                           [&calls](const Node&, const Node&) {
                             ++calls;
                             return 0.0;
                           });
    return calls;
  };
  const int once = calls_for({Node{2}});
  EXPECT_GT(once, 0);
  EXPECT_EQ(calls_for({Node{2}, Node{2}}), 2 * once);
}

TEST(MultiGoalHeuristicTest, EveryGoalOfALongListIsEstimated) {
  Graph<Node> graph;
  std::vector<Node> goals;
  for (int64_t id = 1; id <= 300; ++id) {
    graph.AddEdge(Node{0}, Node{id}, 1.0);
    goals.push_back(Node{id});
  }
  SearchContext<Node> context;
  std::set<int64_t> estimated;
  AStar::SearchMultiGoal(graph, context, Node{0}, goals,
                         [&estimated](const Node&, const Node& goal) {
                           estimated.insert(goal.id);
                           return 0.0;
                         });
  EXPECT_EQ(estimated.size(), goals.size());
}

TEST(ReachabilityTest, AVertexThatIsNotThereReachesNothing) {
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  EXPECT_FALSE(BFS::IsReachable(graph, Node{7}, Node{7}));
  EXPECT_FALSE(BFS::IsReachable(graph, Node{7}, Node{1}));
  EXPECT_FALSE(BFS::IsReachable(graph, Node{1}, Node{7}));
}

TEST(MultiGoalResultTest, TheIndexTellsIdsApartThatShareTheirLowerBits) {
  const int64_t near_id = 2;
  const int64_t far_id = near_id + (int64_t{1} << 32);
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{near_id}, 1.0);
  graph.AddVertex(Node{far_id});
  SearchContext<Node> context;
  const auto result = Dijkstra::SearchMultiGoal(
      graph, context, Node{1}, std::vector<Node>{Node{far_id}, Node{near_id}});
  ASSERT_TRUE(result.found);
  EXPECT_EQ(result.goal_vertex_id, near_id);
  EXPECT_EQ(result.goal_index, 1u);
}

TEST(MultiGoalResultTest, TheLastOfManyGoalsIsFound) {
  const int64_t last = 40;
  Graph<Node> graph;
  std::vector<Node> goals;
  for (int64_t id = 1; id <= last; ++id) {
    graph.AddVertex(Node{id});
    goals.push_back(Node{id});
  }
  graph.AddEdge(Node{0}, Node{last}, 1.0);
  SearchContext<Node> context;
  const auto result =
      Dijkstra::SearchMultiGoal(graph, context, Node{0}, goals);
  ASSERT_TRUE(result.found);
  EXPECT_EQ(result.goal_index, goals.size() - 1);
}

// The flag says which kind of search ran last, whatever the algorithm. A
// search that cannot start leaves the context as Reset() does.
TEST(MultiGoalFlagTest, EachAlgorithmSetsItWhenItsSearchStarts) {
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  graph.AddVertex(Node{3});
  SearchContext<Node> context;
  const auto expect_flag = [&](const std::string& name,
                               std::function<void(Node, Node)> search,
                               std::function<void()> single) {
    search(Node{1}, Node{2});
    EXPECT_TRUE(context.IsMultiGoalSearch()) << name << ", goal reached";
    single();
    EXPECT_FALSE(context.IsMultiGoalSearch()) << name << ", one goal";
    search(Node{1}, Node{3});
    EXPECT_TRUE(context.IsMultiGoalSearch()) << name << ", no way to the goal";
    search(Node{1}, Node{9});
    EXPECT_FALSE(context.IsMultiGoalSearch()) << name << ", goal absent";
    search(Node{9}, Node{2});
    EXPECT_FALSE(context.IsMultiGoalSearch()) << name << ", start absent";
  };
  expect_flag(
      "Dijkstra",
      [&](Node start, Node goal) {
        Dijkstra::SearchMultiGoal(graph, context, start, std::vector<Node>{goal});
      },
      [&] { Dijkstra::Search(graph, context, Node{1}, Node{2}); });
  expect_flag(
      "AStar",
      [&](Node start, Node goal) {
        AStar::SearchMultiGoal(graph, context, start, std::vector<Node>{goal},
                               ZeroHeuristic);
      },
      [&] { AStar::Search(graph, context, Node{1}, Node{2}, ZeroHeuristic); });
  expect_flag(
      "BFS",
      [&](Node start, Node goal) {
        BFS::SearchMultiGoal(graph, context, start, std::vector<Node>{goal});
      },
      [&] { BFS::Search(graph, context, Node{1}, Node{2}); });
  expect_flag(
      "DFS",
      [&](Node start, Node goal) {
        DFS::SearchMultiGoal(graph, context, start, std::vector<Node>{goal});
      },
      [&] { DFS::Search(graph, context, Node{1}, Node{2}); });
}

// What the context says of a search that started, whether or not it reached a
// goal: the start, and whether the search has several goals. The start is 5,
// with an edge to 2. No edge leads to 3.
TEST(ContextAfterSearchTest, ItNamesTheStartAndTheKindOfTheSearch) {
  Graph<Node> graph;
  graph.AddEdge(Node{5}, Node{2}, 1.0);
  graph.AddVertex(Node{3});
  SearchContext<Node> context;
  const auto expect = [&](const std::string& name, bool several_goals,
                          std::function<void()> search) {
    context.Reset();
    context.SetMultiGoalSearch(!several_goals);
    search();
    EXPECT_TRUE(context.HasStartVertex()) << name;
    EXPECT_EQ(context.GetStartVertexId(), 5) << name;
    EXPECT_EQ(context.IsMultiGoalSearch(), several_goals) << name;
  };
  const Node start{5};
  const auto no_limits = SearchLimits::Unlimited();
  const auto one_expansion = SearchLimits::MaxExpansions(1);
  for (const int64_t id : {5, 2, 3}) {
    const Node goal{id};
    const std::vector<Node> goals{goal};
    const std::string to = " to " + std::to_string(id);
    expect("Dijkstra::Search" + to, false,
           [&] { Dijkstra::Search(graph, context, start, goal); });
    expect("AStar::Search" + to, false,
           [&] { AStar::Search(graph, context, start, goal, ZeroHeuristic); });
    expect("BFS::Search" + to, false,
           [&] { BFS::Search(graph, context, start, goal); });
    expect("DFS::Search" + to, false,
           [&] { DFS::Search(graph, context, start, goal); });
    for (const auto& limits : {no_limits, one_expansion}) {
      expect("Dijkstra::SearchWithLimits" + to, false, [&] {
        Dijkstra::SearchWithLimits(graph, context, start, goal, limits);
      });
      expect("AStar::SearchWithLimits" + to, false, [&] {
        AStar::SearchWithLimits(graph, context, start, goal, ZeroHeuristic,
                                limits);
      });
      expect("BFS::SearchWithLimits" + to, false, [&] {
        BFS::SearchWithLimits(graph, context, start, goal, limits);
      });
      expect("DFS::SearchWithLimits" + to, false, [&] {
        DFS::SearchWithLimits(graph, context, start, goal, limits);
      });
    }
    expect("Dijkstra::SearchMultiGoal" + to, true,
           [&] { Dijkstra::SearchMultiGoal(graph, context, start, goals); });
    expect("AStar::SearchMultiGoal" + to, true, [&] {
      AStar::SearchMultiGoal(graph, context, start, goals, ZeroHeuristic);
    });
    expect("BFS::SearchMultiGoal" + to, true,
           [&] { BFS::SearchMultiGoal(graph, context, start, goals); });
    expect("DFS::SearchMultiGoal" + to, true,
           [&] { DFS::SearchMultiGoal(graph, context, start, goals); });
  }
  expect("Dijkstra::SearchAll", false,
         [&] { Dijkstra::SearchAll(graph, context, start); });
  expect("BFS::TraverseAll", false,
         [&] { BFS::TraverseAll(graph, context, start); });
  expect("DFS::TraverseAll", false,
         [&] { DFS::TraverseAll(graph, context, start); });
}

// One goal in the graph is enough for the search to start
TEST(ContextAfterSearchTest, AGoalThatIsAbsentDoesNotChangeTheKind) {
  Graph<Node> graph;
  graph.AddEdge(Node{5}, Node{2}, 1.0);
  SearchContext<Node> context;
  const std::vector<Node> goals{Node{9}, Node{2}};
  Dijkstra::SearchMultiGoal(graph, context, Node{5}, goals);
  EXPECT_TRUE(context.IsMultiGoalSearch()) << "Dijkstra";
  AStar::SearchMultiGoal(graph, context, Node{5}, goals, ZeroHeuristic);
  EXPECT_TRUE(context.IsMultiGoalSearch()) << "AStar";
  BFS::SearchMultiGoal(graph, context, Node{5}, goals);
  EXPECT_TRUE(context.IsMultiGoalSearch()) << "BFS";
  DFS::SearchMultiGoal(graph, context, Node{5}, goals);
  EXPECT_TRUE(context.IsMultiGoalSearch()) << "DFS";
}

// The empty string is a name as any other
TEST(AttributeNameTest, AnAttributeCanHaveAnEmptyName) {
  AttributeMap attributes;
  attributes.SetAttribute("", 7);
  attributes.SetAttribute("k", 8);
  EXPECT_EQ(attributes.GetAttributeOr<int>("", 0), 7);
  attributes.ClearAttributes();
  EXPECT_FALSE(attributes.HasAttribute(""));
  EXPECT_FALSE(attributes.HasAttribute("k"));
}

// The flag and the start go with a context that is moved
TEST(ContextAfterSearchTest, AMoveTakesTheStartAndTheKindAlong) {
  Graph<Node> graph;
  graph.AddEdge(Node{5}, Node{2}, 1.0);
  SearchContext<Node> context;
  BFS::SearchMultiGoal(graph, context, Node{5}, std::vector<Node>{Node{2}});
  SearchContext<Node> target;
  target = std::move(context);
  EXPECT_TRUE(target.IsMultiGoalSearch());
  EXPECT_EQ(target.GetStartVertexId(), 5);
  EXPECT_FALSE(context.IsMultiGoalSearch());
  EXPECT_FALSE(context.HasStartVertex());
}

TEST(MultiGoalResultTest, WithoutAWayItNamesNoGoal) {
  Graph<Node> graph;
  graph.AddEdge(Node{5}, Node{2}, 1.0);
  graph.AddVertex(Node{3});
  SearchContext<Node> context;
  const std::vector<Node> goals{Node{3}};
  const auto by_dijkstra =
      Dijkstra::SearchMultiGoal(graph, context, Node{5}, goals);
  const auto by_astar =
      AStar::SearchMultiGoal(graph, context, Node{5}, goals, ZeroHeuristic);
  const auto by_bfs = BFS::SearchMultiGoal(graph, context, Node{5}, goals);
  const auto by_dfs = DFS::SearchMultiGoal(graph, context, Node{5}, goals);
  for (const auto* result : {&by_dijkstra, &by_astar, &by_bfs, &by_dfs}) {
    EXPECT_FALSE(result->found);
    EXPECT_EQ(result->goal_vertex_id, -1);
    EXPECT_TRUE(result->path.empty());
  }
}

TEST(MultiGoalFlagTest, ASearchForOneGoalClearsIt) {
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  SearchContext<Node> context;
  Dijkstra::SearchMultiGoal(graph, context, Node{1}, std::vector<Node>{Node{2}});
  ASSERT_TRUE(context.IsMultiGoalSearch());
  Dijkstra::SearchWithResult(graph, context, Node{1}, Node{2});
  EXPECT_FALSE(context.IsMultiGoalSearch());
}

// The estimate of the start alone takes longer than the timeout, so the
// result does not depend on the speed of the machine
TEST(TimeoutTest, TheEstimateOfTheStartCounts) {
  Graph<Node> graph;
  for (int64_t id = 1; id <= 3; ++id) {
    graph.AddEdge(Node{id}, Node{id + 1}, 1.0);
  }
  SearchContext<Node> context;
  bool first = true;
  const auto result = AStar::SearchWithLimits(
      graph, context, Node{1}, Node{4},
      [&first](const Node&, const Node&) {
        if (first) std::this_thread::sleep_for(std::chrono::milliseconds(30));
        first = false;
        return 0.0;
      },
      SearchLimits::Timeout(10));
  EXPECT_TRUE(result.limit_reached);
  EXPECT_EQ(result.nodes_expanded, 1u);
}

TEST(LimitTest, AMaximumWiderThanHalfASizeIsKept) {
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  graph.AddEdge(Node{2}, Node{3}, 1.0);
  SearchContext<Node> context;
  // Its lower half is 0
  const std::size_t maximum = (std::numeric_limits<std::size_t>::max)() / 2 + 1;
  const auto result = BFS::SearchWithLimits(graph, context, Node{1}, Node{3},
                                            SearchLimits::MaxExpansions(maximum));
  EXPECT_TRUE(result.found);
  EXPECT_FALSE(result.limit_reached);
}

TEST(LimitTest, ATimeoutCountsBetweenExpansionsBesideAMaximum) {
  SearchLimits limits = SearchLimits::MaxExpansions(1000);
  limits.timeout_ms = 0;
  const traversal::SearchBudget<> budget(limits);
  EXPECT_TRUE(budget.TimedOutBetweenExpansions(
      traversal::SearchBudget<>::kClockPeriod));
}

TEST(PathCostTest, TheErrorForASumThatIsTooLargeNamesTheCause) {
  const int largest = (std::numeric_limits<int>::max)();
  Graph<Node, int> graph;
  graph.AddEdge(Node{1}, Node{2}, largest - 1);
  graph.AddEdge(Node{2}, Node{3}, largest - 1);
  SearchContext<Node, int> context;
  try {
    Dijkstra::Search(graph, context, Node{1}, Node{3});
    FAIL() << "the path was accepted";
  } catch (const InvalidArgumentError& error) {
    const std::string text = error.what();
    EXPECT_NE(text.find("path to vertex 3 does not fit the cost type"),
              std::string::npos)
        << text;
  }
}

namespace {
struct CopyCountedCost {
  static int copies;
  CopyCountedCost() = default;
  CopyCountedCost(const CopyCountedCost&) { ++copies; }
  CopyCountedCost& operator=(const CopyCountedCost&) = default;
  bool operator<(const CopyCountedCost&) const { return false; }
};
int CopyCountedCost::copies = 0;

struct StrategyWithTheDefaults
    : SearchStrategy<StrategyWithTheDefaults, Node, CopyCountedCost,
                     DefaultIndexer<Node>> {};
}  // namespace

// A search asks this for every edge it looks at
TEST(StrategyTest, ACostIsAcceptedWithoutACopy) {
  const StrategyWithTheDefaults strategy;
  const CopyCountedCost cost;
  CopyCountedCost::copies = 0;
  EXPECT_TRUE(strategy.AcceptsEdgeCost(cost));
  EXPECT_EQ(CopyCountedCost::copies, 0);
}

// BFS and DFS take a negative cost. A sum may be the smallest value of the
// type, and to add 0 to it is no overflow.
TEST(PathCostTest, ZeroIsAddedToTheSmallestValue) {
  const signed char smallest = (std::numeric_limits<signed char>::min)();
  Graph<Node, signed char> graph;
  graph.AddEdge(Node{1}, Node{2}, smallest);
  graph.AddEdge(Node{2}, Node{3}, 0);
  SearchContext<Node, signed char> context;
  EXPECT_EQ(BFS::SearchWithResult(graph, context, Node{1}, Node{3}).total_cost,
            smallest);
  EXPECT_EQ(DFS::SearchWithResult(graph, context, Node{1}, Node{3}).total_cost,
            smallest);
}

// 0 is the smallest value of an unsigned type; to add 0 to it is no overflow
TEST(PathCostTest, APathOfUnsignedZerosCostsZero) {
  Graph<Node, unsigned> graph;
  graph.AddEdge(Node{1}, Node{2}, 0u);
  graph.AddEdge(Node{2}, Node{3}, 0u);
  SearchContext<Node, unsigned> context;
  for (const auto& result :
       {BFS::SearchWithResult(graph, context, Node{1}, Node{3}),
        DFS::SearchWithResult(graph, context, Node{1}, Node{3}),
        Dijkstra::SearchWithResult(graph, context, Node{1}, Node{3})}) {
    EXPECT_TRUE(result.found);
    EXPECT_EQ(result.path.size(), 3u);
    EXPECT_EQ(result.total_cost, 0u);
  }
}

TEST(ComparatorTest, OneThatRanksAllCostsEqualFindsNoPath) {
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  SearchContext<Node> context;
  const auto all_equal = [](double, double) { return false; };
  EXPECT_TRUE(
      Dijkstra::Search(graph, context, Node{1}, Node{2}, all_equal).empty());
}

// ---------------------------------------------------------------------
// A cost is read and written in the cost type of the context
// ---------------------------------------------------------------------

// Read as another type than the cost type, a cost is the attribute of its name
TEST(CostAccessorTest, EachCostOfAnotherTypeHasItsOwnName) {
  SearchContext<Node> context;
  auto& info = context.GetSearchInfo(1);
  info.SetAttribute("g_cost", 2);
  info.SetAttribute("h_cost", 3);
  info.SetAttribute("f_cost", 4);
  EXPECT_EQ(info.GetGCost<int>(), 2);
  EXPECT_EQ(info.GetHCost<int>(), 3);
  EXPECT_EQ(info.GetFCost<int>(), 4);
}

// A name has one value: a cost that is set takes the place of an attribute of
// another type
TEST(CostAccessorTest, ACostThatIsSetReplacesTheAttributeOfItsName) {
  SearchContext<Node> context;
  auto& info = context.GetSearchInfo(1);
  for (const char* name : {"g_cost", "h_cost", "f_cost"}) {
    info.SetAttribute(name, 2);
  }
  info.SetGCost(5.0);
  info.SetHCost(6.0);
  info.SetFCost(7.0);
  double expected = 5.0;
  for (const char* name : {"g_cost", "h_cost", "f_cost"}) {
    EXPECT_EQ(info.GetAttributeOr<int>(name, -1), -1) << name;
    EXPECT_EQ(info.GetAttribute<double>(name), expected) << name;
    EXPECT_TRUE(info.RemoveAttribute(name)) << name;
    EXPECT_FALSE(info.HasAttribute(name)) << name;
    expected += 1.0;
  }
}

// The same for every field, and the other way round: a value of another type
// takes the place of the field
template <typename T>
void ExpectOneValueUnder(const char* name, const T& field_value) {
  SCOPED_TRACE(name);
  using Info = SearchContext<Node>::SearchVertexInfo;
  const std::string text("text");

  Info text_last;
  text_last.SetAttribute(name, field_value);
  text_last.SetAttribute(name, text);
  EXPECT_EQ(text_last.GetAttributeOr<std::string>(name, "none"), text);
  EXPECT_EQ(text_last.GetAttributeKeys().size(), 1u);

  Info field_last;
  field_last.SetAttribute(name, text);
  field_last.SetAttribute(name, field_value);
  EXPECT_EQ(field_last.GetAttribute<T>(name), field_value);
  EXPECT_EQ(field_last.GetAttributeKeys().size(), 1u);
  EXPECT_TRUE(field_last.RemoveAttribute(name));
  EXPECT_FALSE(field_last.HasAttribute(name));
}

TEST(VertexAttributeTest, TheNameOfEachFieldHasOneValue) {
  ExpectOneValueUnder("is_checked", true);
  ExpectOneValueUnder("is_in_openlist", true);
  ExpectOneValueUnder("parent_id", int64_t{3});
  ExpectOneValueUnder("g_cost", 1.0);
  ExpectOneValueUnder("h_cost", 1.0);
  ExpectOneValueUnder("f_cost", 1.0);
}

TEST(VertexAttributeTest, AStoredValueIsPreferredToTheDefault) {
  SearchContext<Node> context;
  context.SetParent(1, 2);
  context.SetVertexAttribute(1, "k", 5);
  EXPECT_EQ(context.GetVertexAttributeOr<int>(1, "k", 0), 5);
}

TEST(CostAccessorTest, ACostIsReadInTheCostTypeOfTheContext) {
  Graph<Node, int> graph;
  graph.AddEdge(Node{0}, Node{1}, 3);
  SearchContext<Node, int> context;
  Dijkstra::Search(graph, context, Node{0}, Node{1});

  const auto& info = context.GetSearchInfo(1);
  static_assert(std::is_same<decltype(info.GetGCost()), int>::value,
                "GetGCost() returns the cost type of the context");
  static_assert(std::is_same<decltype(info.GetHCost()), int>::value, "");
  static_assert(std::is_same<decltype(info.GetFCost()), int>::value, "");
  static_assert(std::is_same<decltype(context.GetGCost(1)), int>::value, "");
  EXPECT_EQ(info.GetGCost(), 3);
  EXPECT_EQ(info.GetGCost<int>(), 3);
  EXPECT_EQ(info.GetHCost(), 0);
  EXPECT_EQ(info.GetFCost(), 3);
  EXPECT_EQ(context.GetGCost(1), 3);
  EXPECT_EQ(context.GetGCost<int>(1), 3);

  // A cost that was never set, and a vertex the context holds nothing for
  SearchContext<Node, int>::SearchVertexInfo unset;
  EXPECT_EQ(unset.GetGCost(), CostTraits<int>::infinity());
  EXPECT_EQ(unset.GetHCost(), CostTraits<int>::infinity());
  EXPECT_EQ(unset.GetFCost(), CostTraits<int>::infinity());
  EXPECT_EQ(context.GetGCost(99), CostTraits<int>::infinity());
}

TEST(CostAccessorTest, ASetterConvertsItsArgumentToTheCostType) {
  SearchContext<Node> context;  // costs are double
  auto& info = context.GetSearchInfo(4);

  info.SetGCost(0);
  info.SetHCost(2);
  info.SetFCost(2.5f);
  EXPECT_EQ(info.GetGCost(), 0.0);
  EXPECT_EQ(info.GetGCost<double>(), 0.0);
  EXPECT_EQ(info.GetHCost(), 2.0);
  EXPECT_EQ(info.GetFCost(), 2.5);
  EXPECT_EQ(info.GetAttribute<double>("g_cost"), 0.0)
      << "the cost is the field, of the cost type";
  EXPECT_EQ(info.GetGCost<int>(), CostTraits<int>::infinity())
      << "no attribute of type int was stored";

  context.SetGCost(5, 7);
  EXPECT_EQ(context.GetGCost(5), 7.0);
  EXPECT_EQ(context.GetSearchInfo(5).GetGCost(), 7.0);
}

// A cost of another type is an attribute, written by name
TEST(CostAccessorTest, ACostOfAnotherTypeIsAnAttribute) {
  SearchContext<Node> context;
  auto& info = context.GetSearchInfo(4);
  info.SetAttribute("g_cost", 3);
  EXPECT_EQ(info.GetGCost<int>(), 3);
  EXPECT_EQ(info.GetGCost(), CostTraits<double>::infinity())
      << "the field of the cost type is not set";
  EXPECT_EQ(context.GetGCost<int>(4), 3);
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

// What a strategy is given in its hooks
struct SeenByHooks {
  int64_t goal_of_start;
  int initialized;
  int processed;
  int processed_unchecked;
  int goals_in_multi_goal_search;
};

template <typename State, typename Cost, typename Indexer>
class WatchingStrategy
    : public SearchStrategy<WatchingStrategy<State, Cost, Indexer>, State,
                            Cost, Indexer> {
 public:
  using Base =
      SearchStrategy<WatchingStrategy<State, Cost, Indexer>, State, Cost, Indexer>;
  using vertex_iterator = typename Base::vertex_iterator;
  using SearchInfo = typename Base::SearchInfo;

  WatchingStrategy(SeenByHooks* seen, vertex_iterator no_vertex)
      : seen_(seen), no_vertex_(no_vertex) {}

  Cost GetPriorityImpl(const SearchInfo& info) const { return info.GetGCost(); }
  void InitializeVertexImpl(SearchInfo& info, vertex_iterator,
                            vertex_iterator goal,
                            typename Base::SearchContextType& context) const {
    info.SetGCost(Cost{});
    ++seen_->initialized;
    if (!context.IsMultiGoalSearch()) seen_->goal_of_start = goal->vertex_id;
    LookAtGoal(goal, context);
  }
  bool RelaxVertexImpl(SearchInfo& current, SearchInfo& successor,
                       vertex_iterator, vertex_iterator goal,
                       const Cost& edge_cost,
                       typename Base::SearchContextType& context) const {
    LookAtGoal(goal, context);
    const Cost cost = current.GetGCost() + edge_cost;
    if (!(cost < successor.GetGCost())) return false;
    successor.SetGCost(cost);
    return true;
  }
  void ProcessVertexImpl(SearchInfo& info, vertex_iterator) const {
    ++seen_->processed;
    if (!info.GetChecked()) ++seen_->processed_unchecked;
  }
  using Base::IsGoalReachedImpl;

 private:
  void LookAtGoal(vertex_iterator goal,
                  const typename Base::SearchContextType& context) const {
    if (context.IsMultiGoalSearch() && goal != no_vertex_) {
      ++seen_->goals_in_multi_goal_search;
    }
  }

  SeenByHooks* seen_;
  vertex_iterator no_vertex_;
};

TEST(StrategyHookTest, EachEntryPointGivesTheGoalAndACheckedVertex) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  graph.AddEdge(Node{2}, Node{3}, 1.0);
  const Graph<Node>& view = graph;
  using Strategy = WatchingStrategy<Node, double, DefaultIndexer<Node>>;
  using Algorithm =
      SearchAlgorithm<Strategy, Node, double, DefaultIndexer<Node>>;
  const auto start = view.FindVertex(0);
  const auto goal = view.FindVertex(3);
  SearchContext<Node> context;

  SeenByHooks plain = {-1, 0, 0, 0, 0};
  Algorithm::Search(&view, context, start, goal, Strategy(&plain, view.vertex_end()));
  EXPECT_EQ(plain.goal_of_start, 3);

  SeenByHooks limited = {-1, 0, 0, 0, 0};
  Algorithm::SearchWithLimits(&view, context, start, goal,
                              Strategy(&limited, view.vertex_end()),
                              SearchLimits::MaxExpansions(100));
  EXPECT_EQ(limited.goal_of_start, 3);

  SeenByHooks multi = {-1, 0, 0, 0, 0};
  Algorithm::SearchMultiGoal(&view, context, start, {goal},
                             Strategy(&multi, view.vertex_end()));
  EXPECT_EQ(multi.goals_in_multi_goal_search, 0);

  for (const SeenByHooks& seen : {plain, limited, multi}) {
    EXPECT_EQ(seen.initialized, 1);  // The start, once
    EXPECT_EQ(seen.processed, 4);  // Once for each expansion
    EXPECT_EQ(seen.processed_unchecked, 0);
  }
}

TEST(SearchContextInterfaceTest, AContextAttributeStaysWhenAnotherIsSet) {
  SearchContext<Node> context;
  context.SetContextAttribute("first", 1);
  context.SetContextAttribute("second", 2);
  EXPECT_EQ(context.GetContextAttribute<int>("first"), 1);
  EXPECT_EQ(context.GetContextAttribute<int>("second"), 2);
}

TEST(SearchContextInterfaceTest, AMovedFromContextGivesNoStart) {
  SearchContext<Node> context;
  context.SetStartVertexId(5);
  const SearchContext<Node> taken(std::move(context));
  EXPECT_EQ(taken.GetStartVertexId(), 5);
  EXPECT_FALSE(context.HasStartVertex());
  EXPECT_EQ(context.GetStartVertexId(), -1);
}

// -1 is a vertex id like any other, and also what a context without a start
// returns from GetStartVertexId()
TEST(SearchContextInterfaceTest, WithoutAStartVertexMinusOneIsNotReached) {
  Graph<Node> graph;
  graph.AddEdge(Node{-1}, Node{1}, 1.0);
  SearchContext<Node> context;
  EXPECT_TRUE(Dijkstra::Search(graph, context, Node{7}, Node{1}).empty());
  EXPECT_FALSE(context.HasStartVertex());
  EXPECT_TRUE(context.ReconstructPath(&graph, -1).empty());
}

TEST(SearchContextInterfaceTest, AnAttributeOfAnotherTypeGivesTheDefault) {
  SearchContext<Node> context;
  context.IncrementContextCounter("count");
  EXPECT_EQ(context.GetContextAttributeOr<int64_t>("count", 7), 1);
  EXPECT_EQ(context.GetContextAttributeOr<double>("count", 7.5), 7.5);
  context.SetVertexAttribute(1, "count", int64_t{1});
  EXPECT_EQ(context.GetVertexAttributeOr<int64_t>(1, "count", 7), 1);
  EXPECT_EQ(context.GetVertexAttributeOr<double>(1, "count", 7.5), 7.5);
}

// Capacity() is the number of vertices the table holds before it rehashes
TEST(SearchContextInterfaceTest, TheTableGrowsAfterItsCapacityIsUsed) {
  SearchContext<Node> context(50);
  const size_t capacity = context.Capacity();
  for (size_t id = 0; id < capacity; ++id) {
    context.GetSearchInfo(static_cast<int64_t>(id));
  }
  EXPECT_EQ(context.Capacity(), capacity);
  context.GetSearchInfo(static_cast<int64_t>(capacity));
  EXPECT_GT(context.Capacity(), capacity);
}

// Clear() removes the entries and does not make the hash table smaller
TEST(SearchContextInterfaceTest, ClearKeepsTheHashTable) {
  SearchContext<Node> context(5000);
  const size_t capacity = context.Capacity();
  ASSERT_GE(capacity, 5000u);
  context.GetSearchInfo(1);
  context.Clear();
  EXPECT_EQ(context.Capacity(), capacity);
}

// Vertex 1 enters the open list at cost 10 and gets cost 2 while it waits.
// The search stops before it takes the vertex out.
TEST(SearchContextInterfaceTest, AVertexWhoseCostIsLoweredStaysInTheOpenList) {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 10.0);
  graph.AddEdge(Node{0}, Node{2}, 1.0);
  graph.AddEdge(Node{2}, Node{1}, 1.0);
  graph.AddEdge(Node{1}, Node{3}, 1.0);
  SearchContext<Node> context;
  const auto result =
      Dijkstra::SearchWithLimits(graph, context, Node{0}, Node{3},
                                 SearchLimits::MaxExpansions(2));
  ASSERT_TRUE(result.limit_reached);
  EXPECT_EQ(context.GetSearchInfo(1).GetGCost(), 2.0);
  EXPECT_TRUE(context.GetSearchInfo(1).GetInOpenList());
}

// How a program gives back the memory of a context. The context is used
// again, so what it keeps of the entries that are gone would show.
TEST(ContextAssignmentTest, ANewContextAssignedLeavesNothingOfTheOldOne) {
  Graph<Node> graph;
  for (int64_t id = 0; id < 50; ++id) {
    graph.AddEdge(Node{id}, Node{id + 1}, 1.0);
  }
  SearchContext<Node> context;
  context.SetContextAttribute("tag", 1);
  ASSERT_EQ(Dijkstra::Search(graph, context, Node{0}, Node{50}).size(), 51u);
  context = SearchContext<Node>();
  EXPECT_TRUE(context.Empty());
  EXPECT_FALSE(context.HasStartVertex());
  EXPECT_FALSE(context.HasContextAttribute("tag"));
  EXPECT_EQ(context.GetNodesExpanded(), 0u);

  // The entries of another context can take the memory of those that are
  // gone. A reset of the first context must not reach them.
  SearchContext<Node> other;
  ASSERT_EQ(Dijkstra::Search(graph, other, Node{0}, Node{50}).size(), 51u);
  context.Reset();
  EXPECT_EQ(other.ReconstructPath(&graph, 50).size(), 51u);

  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(Dijkstra::Search(graph, context, Node{0}, Node{50}).size(), 51u);
  }
}

TEST(ContextAssignmentTest, ReserveNeverDropsAnEntry) {
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  SearchContext<Node> context;
  ASSERT_EQ(Dijkstra::Search(graph, context, Node{1}, Node{2}).size(), 2u);
  for (const std::size_t count : {std::size_t{0}, std::size_t{1}}) {
    context.Reserve(count);
    EXPECT_EQ(context.Size(), 2u);
    EXPECT_EQ(context.ReconstructPath(&graph, 2).size(), 2u);
  }
  EXPECT_EQ(Dijkstra::Search(graph, context, Node{1}, Node{2}).size(), 2u);
}

}  // namespace
