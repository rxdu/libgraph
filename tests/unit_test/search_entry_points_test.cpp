/*
 * search_entry_points_test.cpp
 *
 * The entry points the four search classes share: Dijkstra and AStar have
 * SearchWithResult and SearchWithLimits as BFS and DFS do, and every entry
 * point of Dijkstra takes a comparator of costs as AStar's do.
 * search_reference_test.cpp compares their results with a reference;
 * this file holds what that comparison does not reach.
 * docs/adr/0017 holds the decision.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <algorithm>
#include <cstdint>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

namespace {

struct Node {
  int64_t id;
};

std::vector<int64_t> Ids(const std::vector<Node>& path) {
  std::vector<int64_t> ids;
  for (const Node& node : path) ids.push_back(node.id);
  return ids;
}

using IdList = std::vector<int64_t>;

double ZeroHeuristic(Node, Node) { return 0.0; }

// 0 -> 1 -> 2 -> 3 costs 3; 0 -> 3 costs 10
Graph<Node> TwoWays() {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  graph.AddEdge(Node{2}, Node{3}, 1.0);
  graph.AddEdge(Node{0}, Node{3}, 10.0);
  return graph;
}

TEST(SearchEntryPointsTest, DijkstraAndAStarReturnAResult) {
  const Graph<Node> graph = TwoWays();
  SearchContext<Node> context;

  const auto dijkstra =
      Dijkstra::SearchWithResult(graph, context, Node{0}, Node{3});
  EXPECT_TRUE(dijkstra.found);
  EXPECT_FALSE(dijkstra.limit_reached);
  EXPECT_EQ(Ids(dijkstra.path), (IdList{0, 1, 2, 3}));
  EXPECT_EQ(dijkstra.total_cost, 3.0);
  EXPECT_EQ(dijkstra.nodes_expanded, 4u);
  EXPECT_EQ(context.GetNodesExpanded(), 4u);

  const auto astar = AStar::SearchWithResult(graph, context, Node{0}, Node{3},
                                             ZeroHeuristic);
  EXPECT_TRUE(astar.found);
  EXPECT_EQ(Ids(astar.path), (IdList{0, 1, 2, 3}));
  EXPECT_EQ(astar.total_cost, 3.0);
  EXPECT_EQ(astar.nodes_expanded, 4u);
}

TEST(SearchEntryPointsTest, ALimitStopsDijkstraAndAStar) {
  const Graph<Node> graph = TwoWays();
  SearchContext<Node> context;
  const SearchLimits two = SearchLimits::MaxExpansions(2);
  const SearchLimits four = SearchLimits::MaxExpansions(4);

  const auto stopped =
      Dijkstra::SearchWithLimits(graph, context, Node{0}, Node{3}, two);
  EXPECT_FALSE(stopped.found);
  EXPECT_TRUE(stopped.limit_reached);
  EXPECT_TRUE(stopped.path.empty());
  EXPECT_EQ(stopped.nodes_expanded, 2u);

  const auto enough =
      Dijkstra::SearchWithLimits(graph, context, Node{0}, Node{3}, four);
  EXPECT_TRUE(enough.found);
  EXPECT_FALSE(enough.limit_reached);
  EXPECT_EQ(enough.total_cost, 3.0);

  const auto astar_stopped = AStar::SearchWithLimits(
      graph, context, Node{0}, Node{3}, ZeroHeuristic, two);
  EXPECT_FALSE(astar_stopped.found);
  EXPECT_TRUE(astar_stopped.limit_reached);
  EXPECT_EQ(astar_stopped.nodes_expanded, 2u);

  const auto astar_enough = AStar::SearchWithLimits(
      graph, context, Node{0}, Node{3}, ZeroHeuristic, four);
  EXPECT_TRUE(astar_enough.found);
  EXPECT_EQ(astar_enough.total_cost, 3.0);
}

TEST(SearchEntryPointsTest, AVertexOutsideTheGraphGivesAnEmptyResult) {
  const Graph<Node> graph = TwoWays();
  SearchContext<Node> context;

  // SearchEntryPointTest.ASearchThatCannotStartResetsTheContext checks what
  // each of these calls leaves in a context an earlier search has used
  for (const auto& result :
       {Dijkstra::SearchWithResult(graph, context, Node{9}, Node{3}),
        Dijkstra::SearchWithResult(graph, context, Node{0}, Node{9}),
        Dijkstra::SearchWithLimits(graph, context, Node{9}, Node{3},
                                   SearchLimits::MaxExpansions(1)),
        AStar::SearchWithResult(graph, context, Node{0}, Node{9}, ZeroHeuristic),
        AStar::SearchWithLimits(graph, context, Node{9}, Node{3}, ZeroHeuristic,
                                SearchLimits::MaxExpansions(1))}) {
    EXPECT_FALSE(result.found);
    EXPECT_FALSE(result.limit_reached);
    EXPECT_TRUE(result.path.empty());
    EXPECT_EQ(result.nodes_expanded, 0u);
  }
}

TEST(SearchEntryPointsTest, ANullGraphThrows) {
  const Graph<Node>* none = nullptr;
  SearchContext<Node> context;
  EXPECT_THROW(Dijkstra::SearchWithResult(none, context, Node{0}, Node{3}),
               InvalidArgumentError);
  EXPECT_THROW(Dijkstra::SearchWithLimits(none, context, Node{0}, Node{3},
                                          SearchLimits::MaxExpansions(1)),
               InvalidArgumentError);
  EXPECT_THROW(
      AStar::SearchWithResult(none, context, Node{0}, Node{3}, ZeroHeuristic),
      InvalidArgumentError);
  EXPECT_THROW(AStar::SearchWithLimits(none, context, Node{0}, Node{3},
                                       ZeroHeuristic,
                                       SearchLimits::MaxExpansions(1)),
               InvalidArgumentError);
}

// A cost type that has no operator<: only the comparator orders it, so the
// calls below compile only if every entry point passes its comparator on.
struct Effort {
  int value = 0;
  Effort() = default;
  explicit Effort(int v) : value(v) {}
  Effort operator+(const Effort& other) const {
    return Effort(value + other.value);
  }
};

struct LessEffort {
  bool operator()(const Effort& a, const Effort& b) const {
    return a.value < b.value;
  }
};

}  // namespace

namespace xmotion {
template <>
struct CostTraits<Effort> {
  static Effort infinity() { return Effort(1000000); }
};
}  // namespace xmotion

namespace {

Graph<Node, Effort> EffortGraph() {
  Graph<Node, Effort> graph;
  graph.AddEdge(Node{0}, Node{1}, Effort(1));
  graph.AddEdge(Node{1}, Node{2}, Effort(1));
  graph.AddEdge(Node{2}, Node{3}, Effort(1));
  graph.AddEdge(Node{0}, Node{3}, Effort(10));
  return graph;
}

Effort NoEffort(Node, Node) { return Effort(); }

TEST(SearchEntryPointsTest, EveryEntryPointOfDijkstraTakesAComparator) {
  const Graph<Node, Effort> graph = EffortGraph();
  SearchContext<Node, Effort> context;
  const LessEffort less;
  const IdList cheapest{0, 1, 2, 3};

  EXPECT_EQ(Ids(Dijkstra::Search(graph, context, Node{0}, Node{3}, less)),
            cheapest);
  EXPECT_EQ(Ids(Dijkstra::Search(&graph, context, Node{0}, Node{3}, less)),
            cheapest);
  EXPECT_EQ(Ids(Dijkstra::Search(graph, Node{0}, Node{3}, less)), cheapest);
  EXPECT_EQ(Ids(Dijkstra::Search(&graph, Node{0}, Node{3}, less)), cheapest);

  const auto result =
      Dijkstra::SearchWithResult(graph, context, Node{0}, Node{3}, less);
  EXPECT_EQ(Ids(result.path), cheapest);
  EXPECT_EQ(result.total_cost.value, 3);
  EXPECT_EQ(Ids(Dijkstra::SearchWithResult(&graph, context, Node{0}, Node{3},
                                           less)
                    .path),
            cheapest);

  const SearchLimits enough = SearchLimits::MaxExpansions(10);
  EXPECT_EQ(Ids(Dijkstra::SearchWithLimits(graph, context, Node{0}, Node{3},
                                           enough, less)
                    .path),
            cheapest);
  EXPECT_EQ(Ids(Dijkstra::SearchWithLimits(&graph, context, Node{0}, Node{3},
                                           enough, less)
                    .path),
            cheapest);

  EXPECT_TRUE(Dijkstra::SearchAll(graph, context, Node{0}, less));
  EXPECT_EQ(context.GetGCost(3).value, 3);
  EXPECT_TRUE(Dijkstra::SearchAll(&graph, context, Node{0}, less));
  EXPECT_EQ(context.GetGCost(2).value, 2);

  const std::vector<Node> goals{Node{3}, Node{2}};
  const auto nearest =
      Dijkstra::SearchMultiGoal(graph, context, Node{0}, goals, less);
  EXPECT_EQ(nearest.goal_vertex_id, 2);
  EXPECT_EQ(nearest.total_cost.value, 2);
  EXPECT_EQ(Dijkstra::SearchMultiGoal(&graph, context, Node{0}, goals, less)
                .goal_vertex_id,
            2);
}

TEST(SearchEntryPointsTest, TheNewEntryPointsOfAStarTakeAComparator) {
  const Graph<Node, Effort> graph = EffortGraph();
  SearchContext<Node, Effort> context;
  const LessEffort less;
  const IdList cheapest{0, 1, 2, 3};

  const auto result = AStar::SearchWithResult(graph, context, Node{0}, Node{3},
                                              NoEffort, less);
  EXPECT_EQ(Ids(result.path), cheapest);
  EXPECT_EQ(result.total_cost.value, 3);
  EXPECT_EQ(Ids(AStar::SearchWithLimits(&graph, context, Node{0}, Node{3},
                                        NoEffort,
                                        SearchLimits::MaxExpansions(10), less)
                    .path),
            cheapest);
}

// A comparator may be a function, passed by its name as a heuristic may be
bool EffortIsLess(const Effort& a, const Effort& b) {
  return a.value < b.value;
}

TEST(SearchEntryPointsTest, AComparatorMayBeAFunctionPassedByItsName) {
  const Graph<Node, Effort> graph = EffortGraph();
  SearchContext<Node, Effort> context;
  const IdList cheapest{0, 1, 2, 3};
  const std::vector<Node> goals{Node{3}, Node{2}};
  const SearchLimits enough = SearchLimits::MaxExpansions(10);

  EXPECT_EQ(
      Ids(Dijkstra::Search(graph, context, Node{0}, Node{3}, EffortIsLess)),
      cheapest);
  EXPECT_EQ(Ids(Dijkstra::Search(graph, Node{0}, Node{3}, EffortIsLess)),
            cheapest);
  EXPECT_EQ(Ids(Dijkstra::SearchWithResult(graph, context, Node{0}, Node{3},
                                           EffortIsLess)
                    .path),
            cheapest);
  EXPECT_EQ(Ids(Dijkstra::SearchWithLimits(graph, context, Node{0}, Node{3},
                                           enough, EffortIsLess)
                    .path),
            cheapest);
  EXPECT_TRUE(Dijkstra::SearchAll(graph, context, Node{0}, EffortIsLess));
  EXPECT_EQ(Dijkstra::SearchMultiGoal(graph, context, Node{0}, goals,
                                      EffortIsLess)
                .goal_vertex_id,
            2);

  EXPECT_EQ(Ids(AStar::Search(graph, context, Node{0}, Node{3}, NoEffort,
                              EffortIsLess)),
            cheapest);
  EXPECT_EQ(
      Ids(AStar::Search(graph, Node{0}, Node{3}, NoEffort, EffortIsLess)),
      cheapest);
  EXPECT_EQ(Ids(AStar::SearchWithResult(graph, context, Node{0}, Node{3},
                                        NoEffort, EffortIsLess)
                    .path),
            cheapest);
  EXPECT_EQ(Ids(AStar::SearchWithLimits(graph, context, Node{0}, Node{3},
                                        NoEffort, enough, EffortIsLess)
                    .path),
            cheapest);
  EXPECT_EQ(AStar::SearchMultiGoal(graph, context, Node{0}, goals, NoEffort,
                                   EffortIsLess)
                .goal_vertex_id,
            2);

  // A pointer to the function is the same comparator
  EXPECT_EQ(
      Ids(Dijkstra::Search(graph, context, Node{0}, Node{3}, &EffortIsLess)),
      cheapest);
}

// ---------------------------------------------------------------------
// A* to the nearest of several goals
// ---------------------------------------------------------------------

// 0 -> 1 costs 10; 0 -> 2 -> 3 costs 6 + 6. Vertices 1 and 3 are the goals,
// and 1 is the nearer.
Graph<Node> TwoGoals() {
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 10.0);
  graph.AddEdge(Node{0}, Node{2}, 6.0);
  graph.AddEdge(Node{2}, Node{3}, 6.0);
  return graph;
}

// A consistent heuristic for each of the two goals. From vertex 1 no path
// leads to vertex 3 and from vertex 3 none leads to vertex 1, so those two
// values are free: one is large and one is zero, which makes the largest
// of the two estimates, and the estimate for one goal alone, order the
// vertices wrongly.
struct TwoGoalHeuristic {
  std::vector<std::pair<int64_t, int64_t>>* calls;

  double operator()(Node from, Node to) const {
    calls->push_back(std::make_pair(from.id, to.id));
    static const double to_goal_1[] = {10.0, 0.0, 5.0, 0.0};
    static const double to_goal_3[] = {12.0, 100.0, 6.0, 0.0};
    if (to.id == 1) return to_goal_1[from.id];
    if (to.id == 3) return to_goal_3[from.id];
    ADD_FAILURE() << "the heuristic was called with vertex " << to.id
                  << ", which is not a goal";
    return 0.0;
  }
};

TEST(AStarMultiGoalTest, TheEstimateIsTheSmallestOverTheGoals) {
  const Graph<Node> graph = TwoGoals();
  SearchContext<Node> context;

  for (const std::vector<Node>& goals :
       {std::vector<Node>{Node{1}, Node{3}},
        std::vector<Node>{Node{3}, Node{1}}}) {
    std::vector<std::pair<int64_t, int64_t>> calls;
    const auto result = AStar::SearchMultiGoal(graph, context, Node{0}, goals,
                                               TwoGoalHeuristic{&calls});
    ASSERT_TRUE(result.found);
    EXPECT_EQ(result.goal_vertex_id, 1) << "goals from " << goals[0].id;
    EXPECT_EQ(result.total_cost, 10.0);
    EXPECT_EQ(Ids(result.path), (IdList{0, 1}));
    EXPECT_EQ(goals[result.goal_index].id, 1);

    // The start and the two vertices it reaches are estimated, each once
    // for each goal; vertex 1 is then taken from the open list
    std::vector<std::pair<int64_t, int64_t>> want;
    for (int64_t from : {0, 1, 2}) {
      for (const Node& goal : goals) want.push_back({from, goal.id});
    }
    std::sort(calls.begin(), calls.end());
    std::sort(want.begin(), want.end());
    EXPECT_EQ(calls, want);
  }
}

TEST(AStarMultiGoalTest, AGoalOutsideTheGraphIsNotEstimated) {
  const Graph<Node> graph = TwoGoals();
  SearchContext<Node> context;
  std::vector<std::pair<int64_t, int64_t>> calls;
  const std::vector<Node> goals{Node{99}, Node{3}, Node{98}};

  const auto result = AStar::SearchMultiGoal(&graph, context, Node{0}, goals,
                                             TwoGoalHeuristic{&calls});
  ASSERT_TRUE(result.found);
  EXPECT_EQ(result.goal_vertex_id, 3);
  EXPECT_EQ(result.goal_index, 1u);
  EXPECT_EQ(result.total_cost, 12.0);
  EXPECT_FALSE(calls.empty());
  for (const auto& call : calls) EXPECT_EQ(call.second, 3);
}

// A search for one goal asks for the estimate from each vertex it reaches
// to that goal, in each of the three functions
TEST(AStarGoalTest, EveryEstimateIsTowardsTheGoal) {
  const Graph<Node> graph = TwoWays();
  SearchContext<Node> context;
  std::vector<std::pair<int64_t, int64_t>> calls;
  const auto heuristic = [&calls](Node from, Node to) {
    calls.push_back({from.id, to.id});
    return 0.0;
  };
  const auto expect_goal_three = [&calls](const char* function) {
    std::vector<int64_t> from;
    for (const auto& call : calls) {
      from.push_back(call.first);
      EXPECT_EQ(call.second, 3) << function << ", from " << call.first;
    }
    for (int64_t id : {0, 1, 2, 3}) {
      EXPECT_NE(std::find(from.begin(), from.end(), id), from.end())
          << function << ", vertex " << id;
    }
    calls.clear();
  };

  EXPECT_FALSE(
      AStar::Search(graph, context, Node{0}, Node{3}, heuristic).empty());
  expect_goal_three("Search");
  EXPECT_TRUE(
      AStar::SearchWithResult(graph, context, Node{0}, Node{3}, heuristic)
          .found);
  expect_goal_three("SearchWithResult");
  EXPECT_TRUE(AStar::SearchWithLimits(graph, context, Node{0}, Node{3},
                                      heuristic,
                                      SearchLimits::MaxExpansions(100))
                  .found);
  expect_goal_three("SearchWithLimits");
}

// A grid of 20 by 20 cells, each joined to its neighbours at a cost of 1
const int kSide = 20;

Graph<Node> Grid() {
  Graph<Node> graph;
  for (int y = 0; y < kSide; ++y) {
    for (int x = 0; x < kSide; ++x) {
      const int64_t id = y * kSide + x;
      if (x + 1 < kSide) graph.AddUndirectedEdge(Node{id}, Node{id + 1}, 1.0);
      if (y + 1 < kSide) {
        graph.AddUndirectedEdge(Node{id}, Node{id + kSide}, 1.0);
      }
    }
  }
  return graph;
}

double Manhattan(Node from, Node to) {
  const int64_t dx = from.id % kSide - to.id % kSide;
  const int64_t dy = from.id / kSide - to.id / kSide;
  return static_cast<double>((dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy));
}

// From the corner, one goal is 10 cells down the first column and the
// other 19 cells along the first row. Only the 11 cells of the column down
// to the goal have the estimate of the goal, 10; every other cell has more.
TEST(AStarMultiGoalTest, TheHeuristicGuidesTheSearch) {
  const Graph<Node> graph = Grid();
  SearchContext<Node> context;
  const Node near_goal{10 * kSide};
  const Node far_goal{kSide - 1};
  const std::vector<Node> goals{far_goal, near_goal};

  const auto astar =
      AStar::SearchMultiGoal(graph, context, Node{0}, goals, Manhattan);
  ASSERT_TRUE(astar.found);
  EXPECT_EQ(astar.goal_vertex_id, near_goal.id);
  EXPECT_EQ(astar.goal_index, 1u);
  EXPECT_EQ(astar.total_cost, 10.0);
  EXPECT_EQ(astar.nodes_expanded, 11u);

  const auto dijkstra =
      Dijkstra::SearchMultiGoal(graph, context, Node{0}, goals);
  EXPECT_EQ(dijkstra.goal_vertex_id, near_goal.id);
  EXPECT_EQ(dijkstra.total_cost, 10.0);
  EXPECT_GT(dijkstra.nodes_expanded, 50u);

  // With one goal the search is the single-goal search
  const auto one = AStar::SearchMultiGoal(graph, context, Node{0},
                                          std::vector<Node>{near_goal},
                                          Manhattan);
  const auto single = AStar::SearchWithResult(graph, context, Node{0},
                                              near_goal, Manhattan);
  EXPECT_EQ(one.nodes_expanded, single.nodes_expanded);
  EXPECT_EQ(one.total_cost, single.total_cost);
  EXPECT_EQ(Ids(one.path), Ids(single.path));
}

// A strategy from MakeAStarStrategy holds no goals. SearchAlgorithm then
// runs a multi-goal search by cost alone, as Dijkstra's.
TEST(AStarMultiGoalTest, AStrategyWithoutGoalsEstimatesNothing) {
  const Graph<Node> graph = TwoGoals();
  SearchContext<Node> context;
  std::vector<std::pair<int64_t, int64_t>> calls;
  const auto strategy = MakeAStarStrategy<Node, double, DefaultIndexer<Node>>(
      TwoGoalHeuristic{&calls});
  const std::vector<Graph<Node>::const_vertex_iterator> goals{
      graph.FindVertex(3), graph.FindVertex(1)};

  const auto result =
      SearchAlgorithm<decltype(strategy), Node, double, DefaultIndexer<Node>>::
          SearchMultiGoal(&graph, context, graph.FindVertex(0), goals,
                          strategy);
  EXPECT_EQ(result.goal_vertex_id, 1);
  EXPECT_EQ(result.total_cost, 10.0);
  EXPECT_TRUE(calls.empty());
}

// The same strategy where one estimate for all vertices, other than zero,
// would let the goal be taken from the open list before its cost is final
TEST(AStarMultiGoalTest, AStrategyWithoutGoalsReturnsAShortestPath) {
  // 0 -> 1 costs 10; 0 -> 2 -> 3 -> 1 costs 3
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 10.0);
  graph.AddEdge(Node{0}, Node{2}, 1.0);
  graph.AddEdge(Node{2}, Node{3}, 1.0);
  graph.AddEdge(Node{3}, Node{1}, 1.0);
  const Graph<Node>& read = graph;

  SearchContext<Node> context;
  const auto strategy =
      MakeAStarStrategy<Node, double, DefaultIndexer<Node>>(ZeroHeuristic);
  const std::vector<Graph<Node>::const_vertex_iterator> goals{
      read.FindVertex(1)};
  const auto result =
      SearchAlgorithm<decltype(strategy), Node, double, DefaultIndexer<Node>>::
          SearchMultiGoal(&read, context, read.FindVertex(0), goals, strategy);
  EXPECT_EQ(result.total_cost, 3.0);
  EXPECT_EQ(Ids(result.path), (IdList{0, 2, 3, 1}));
}

TEST(MultiGoalResultTest, ASearchThatReachesNoGoalReportsItsExpansions) {
  // 0 -> 1, and 2 on its own
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddVertex(Node{2});
  const std::vector<Node> goals{Node{2}};

  SearchContext<Node> context;
  const auto dijkstra =
      Dijkstra::SearchMultiGoal(graph, context, Node{0}, goals);
  EXPECT_FALSE(dijkstra.found);
  EXPECT_EQ(dijkstra.nodes_expanded, 2u);

  const auto astar =
      AStar::SearchMultiGoal(graph, context, Node{0}, goals, ZeroHeuristic);
  EXPECT_FALSE(astar.found);
  EXPECT_EQ(astar.nodes_expanded, 2u);
}

TEST(SearchEntryPointsTest, AResultCountsItsExpansionsWhereThereIsNoPathOrNoEdge) {
  // 0 -> 1, and 2 on its own
  Graph<Node> graph;
  graph.AddEdge(Node{0}, Node{1}, 1.0);
  graph.AddVertex(Node{2});
  SearchContext<Node> context;

  EXPECT_EQ(Dijkstra::SearchWithResult(graph, context, Node{0}, Node{2})
                .nodes_expanded,
            2u);
  EXPECT_EQ(AStar::SearchWithResult(graph, context, Node{0}, Node{2},
                                    ZeroHeuristic)
                .nodes_expanded,
            2u);
  EXPECT_EQ(Dijkstra::SearchWithResult(graph, context, Node{0}, Node{0})
                .nodes_expanded,
            1u);
  EXPECT_EQ(AStar::SearchWithResult(graph, context, Node{0}, Node{0},
                                    ZeroHeuristic)
                .nodes_expanded,
            1u);
}

// ---------------------------------------------------------------------
// A comparator that holds state
// ---------------------------------------------------------------------

// A cost of two parts, and a comparator that is told which of them counts.
// One made by default orders by the other part, so a search that made its
// own comparator of this type would return the other path.
struct TimeAndRisk {
  int time = 0;
  int risk = 0;
  TimeAndRisk() = default;
  TimeAndRisk(int t, int r) : time(t), risk(r) {}
  TimeAndRisk operator+(const TimeAndRisk& other) const {
    return TimeAndRisk(time + other.time, risk + other.risk);
  }
};

struct ByPart {
  bool by_risk = false;
  bool operator()(const TimeAndRisk& a, const TimeAndRisk& b) const {
    return by_risk ? a.risk < b.risk : a.time < b.time;
  }
};

}  // namespace

namespace xmotion {
template <>
struct CostTraits<TimeAndRisk> {
  static TimeAndRisk infinity() { return TimeAndRisk(1000000, 1000000); }
};
}  // namespace xmotion

namespace {

TimeAndRisk NoTimeNoRisk(Node, Node) { return TimeAndRisk(); }

// Of the estimates to several goals the comparator given picks the smallest.
// From vertex 1 the goal 4 is near in risk and far in time, and the goal 5
// the other way round. Picked by time, the estimate would hide the way over
// vertex 1 behind the direct edge, which is of more risk.
TEST(SearchEntryPointsTest, TheComparatorPicksTheNearestOfSeveralGoals) {
  using Cost = TimeAndRisk;
  Graph<Node, Cost> graph;
  graph.AddEdge(Node{0}, Node{1}, Cost(1, 1));
  graph.AddEdge(Node{1}, Node{4}, Cost(9, 1));
  graph.AddEdge(Node{1}, Node{5}, Cost(1, 50));
  graph.AddEdge(Node{0}, Node{4}, Cost(1, 5));
  const auto h = [](Node from, Node to) {
    if (from.id == to.id) return Cost(0, 0);
    if (from.id == 0) return to.id == 4 ? Cost(1, 2) : Cost(2, 51);
    if (from.id == 1) return to.id == 4 ? Cost(9, 1) : Cost(1, 50);
    return Cost(1000, 1000);
  };
  ByPart by_risk;
  by_risk.by_risk = true;
  SearchContext<Node, Cost> context;
  const std::vector<Node> goals{Node{4}, Node{5}};
  const auto result = AStar::SearchMultiGoal(graph, context, Node{0}, goals,
                                             h, by_risk);
  EXPECT_EQ(Ids(result.path), (IdList{0, 1, 4}));
  EXPECT_EQ(result.total_cost.risk, 2);
}

TEST(SearchEntryPointsTest, EveryEntryPointKeepsTheStateOfItsComparator) {
  using Cost = TimeAndRisk;
  using Indexer = DefaultIndexer<Node>;
  // 0 -> 1 -> 3 is the faster way, 0 -> 2 -> 3 the one of less risk
  Graph<Node, Cost> graph;
  graph.AddEdge(Node{0}, Node{1}, Cost(1, 9));
  graph.AddEdge(Node{1}, Node{3}, Cost(1, 9));
  graph.AddEdge(Node{0}, Node{2}, Cost(9, 1));
  graph.AddEdge(Node{2}, Node{3}, Cost(9, 1));
  const Graph<Node, Cost>& read = graph;
  SearchContext<Node, Cost> context;
  const SearchLimits enough = SearchLimits::MaxExpansions(10);
  const std::vector<Node> goals{Node{3}};
  const Node from{0};
  const Node to{3};

  for (const bool by_risk : {false, true}) {
    SCOPED_TRACE(by_risk);
    ByPart comp;
    comp.by_risk = by_risk;
    const IdList best = by_risk ? IdList{0, 2, 3} : IdList{0, 1, 3};

    EXPECT_EQ(Ids(Dijkstra::Search(read, context, from, to, comp)), best);
    EXPECT_EQ(Ids(Dijkstra::Search(&read, context, from, to, comp)), best);
    EXPECT_EQ(Ids(Dijkstra::Search(read, from, to, comp)), best);
    EXPECT_EQ(Ids(Dijkstra::Search(&read, from, to, comp)), best);
    EXPECT_EQ(
        Ids(Dijkstra::SearchWithResult(read, context, from, to, comp).path),
        best);
    EXPECT_EQ(
        Ids(Dijkstra::SearchWithResult(&read, context, from, to, comp).path),
        best);
    EXPECT_EQ(Ids(Dijkstra::SearchWithLimits(read, context, from, to, enough,
                                             comp)
                      .path),
              best);
    EXPECT_EQ(Ids(Dijkstra::SearchWithLimits(&read, context, from, to, enough,
                                             comp)
                      .path),
              best);
    EXPECT_TRUE(Dijkstra::SearchAll(read, context, from, comp));
    EXPECT_EQ(context.GetParent(3), best[1]);
    EXPECT_TRUE(Dijkstra::SearchAll(&read, context, from, comp));
    EXPECT_EQ(context.GetParent(3), best[1]);
    EXPECT_EQ(
        Ids(Dijkstra::SearchMultiGoal(read, context, from, goals, comp).path),
        best);
    EXPECT_EQ(
        Ids(Dijkstra::SearchMultiGoal(&read, context, from, goals, comp).path),
        best);

    const auto h = NoTimeNoRisk;
    EXPECT_EQ(Ids(AStar::Search(read, context, from, to, h, comp)), best);
    EXPECT_EQ(Ids(AStar::Search(&read, context, from, to, h, comp)), best);
    EXPECT_EQ(Ids(AStar::Search(read, from, to, h, comp)), best);
    EXPECT_EQ(Ids(AStar::Search(&read, from, to, h, comp)), best);
    EXPECT_EQ(
        Ids(AStar::SearchWithResult(read, context, from, to, h, comp).path),
        best);
    EXPECT_EQ(
        Ids(AStar::SearchWithResult(&read, context, from, to, h, comp).path),
        best);
    EXPECT_EQ(Ids(AStar::SearchWithLimits(read, context, from, to, h, enough,
                                          comp)
                      .path),
              best);
    EXPECT_EQ(Ids(AStar::SearchWithLimits(&read, context, from, to, h, enough,
                                          comp)
                      .path),
              best);
    EXPECT_EQ(
        Ids(AStar::SearchMultiGoal(read, context, from, goals, h, comp).path),
        best);
    EXPECT_EQ(
        Ids(AStar::SearchMultiGoal(&read, context, from, goals, h, comp).path),
        best);

    const auto by_cost = MakeDijkstraStrategy<Node, Cost, Indexer>(comp);
    EXPECT_EQ(Ids(SearchAlgorithm<decltype(by_cost), Node, Cost, Indexer>::
                      Search(&read, context, read.FindVertex(0),
                             read.FindVertex(3), by_cost)),
              best);
    const auto by_estimate =
        MakeAStarStrategy<Node, Cost, Indexer>(NoTimeNoRisk, comp);
    EXPECT_EQ(Ids(SearchAlgorithm<decltype(by_estimate), Node, Cost, Indexer>::
                      Search(&read, context, read.FindVertex(0),
                             read.FindVertex(3), by_estimate)),
              best);
  }
}

// The estimate for a cost type of the program's own is asked as the one for
// a number is: from the vertex, to the goal
TEST(SearchEntryPointsTest, AHeuristicOfAClassTypeIsGivenTheVertexThenTheGoal) {
  Graph<Node, TimeAndRisk> graph;
  graph.AddEdge(Node{0}, Node{1}, TimeAndRisk(1, 0));
  graph.AddEdge(Node{1}, Node{2}, TimeAndRisk(1, 0));
  SearchContext<Node, TimeAndRisk> context;
  std::vector<std::pair<int64_t, int64_t>> calls;
  const auto heuristic = [&calls](Node from, Node to) {
    calls.emplace_back(from.id, to.id);
    return TimeAndRisk();
  };
  const auto result = AStar::SearchWithResult(graph, context, Node{0}, Node{2},
                                              heuristic, ByPart());
  EXPECT_EQ(Ids(result.path), (IdList{0, 1, 2}));
  EXPECT_EQ(calls, (std::vector<std::pair<int64_t, int64_t>>{
                       {0, 2}, {1, 2}, {2, 2}}));
}

}  // namespace
