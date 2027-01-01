/*
 * whole_id_test.cpp
 *
 * A vertex id is an int64_t, and every comparison of ids has to look at all
 * 64 bits. Here each graph is built twice: with the ids 0, 1, 2 ..., and with
 * ids of which many share their lower 32 bits. A search takes the edges of a
 * vertex in the order they were added, so everything it returns must be the
 * same for both, but for the names of the vertices. The searches without a
 * goal are compared too, and BFS::IsReachable(). The path of each search is
 * checked against an independent reference in search_reference_test.cpp.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cstdint>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include "gtest/gtest.h"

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

const int kVertexCount = 24;

// Six groups of four; the ids of a group follow each other, and the ids at
// the same place of each group share their lower 32 bits
int64_t FarId(int number) {
  return number % 4 + (number / 4 - 2) * (int64_t{1} << 32);
}

int64_t NearId(int number) { return number; }

// The number of the vertex with this id, or -1
int NumberOf(int64_t id, int64_t (*id_of)(int)) {
  for (int number = 0; number < kVertexCount; ++number) {
    if (id_of(number) == id) return number;
  }
  return -1;
}

struct Arc {
  int from;
  int to;
  double cost;
};

std::vector<Arc> RandomArcs(unsigned seed) {
  std::mt19937 rng(seed);
  std::vector<Arc> arcs;
  for (int i = 0; i < 2 * kVertexCount; ++i) {
    const int from = static_cast<int>(rng() % kVertexCount);
    const int to = static_cast<int>(rng() % kVertexCount);
    // No two costs are equal, so no two paths tie by accident of order
    arcs.push_back(Arc{from, to, 1.0 + static_cast<double>(rng()) / 1e9});
  }
  return arcs;
}

struct Built {
  Graph<Node> graph;
  int64_t (*id_of)(int);

  Built(const std::vector<Arc>& arcs, int64_t (*ids)(int)) : id_of(ids) {
    for (int number = 0; number < kVertexCount; ++number) {
      graph.AddVertex(Node{id_of(number)});
    }
    for (const Arc& arc : arcs) {
      graph.AddEdge(Node{id_of(arc.from)}, Node{id_of(arc.to)}, arc.cost);
    }
  }
};

// What a search returned and left in its context, by vertex number
using Answer = std::vector<double>;

void AddContext(const Built& built, const SearchContext<Node>& context,
                Answer& answer) {
  answer.push_back(NumberOf(context.GetStartVertexId(), built.id_of));
  answer.push_back(static_cast<double>(context.GetNodesExpanded()));
  for (int number = 0; number < kVertexCount; ++number) {
    const int64_t id = built.id_of(number);
    answer.push_back(context.HasParent(id)
                         ? NumberOf(context.GetParent(id), built.id_of)
                         : -2);
  }
}

template <typename Result>
void AddResult(const Built& built, const Result& result, Answer& answer) {
  answer.push_back(result.found);
  answer.push_back(result.total_cost);
  answer.push_back(static_cast<double>(result.nodes_expanded));
  for (const Node& node : result.path) {
    answer.push_back(NumberOf(node.id, built.id_of));
  }
}

// `limited` is a search for one goal that stops after 5 expansions, and
// `traverse` one without a goal.
template <typename OneGoal, typename ManyGoals, typename Limited,
          typename Traverse>
Answer Searched(const Built& built, const OneGoal& one_goal,
                const ManyGoals& many_goals, const Limited& limited,
                const Traverse& traverse) {
  Answer answer;
  SearchContext<Node> context;
  for (int start : {0, 9, 23}) {
    for (int goal = 0; goal < kVertexCount; ++goal) {
      AddResult(built,
                one_goal(built.graph, context, built.id_of(start),
                         built.id_of(goal)),
                answer);
      AddContext(built, context, answer);
      const auto result = many_goals(
          built.graph, context, built.id_of(start),
          std::vector<int64_t>{built.id_of(goal), built.id_of(goal / 2)});
      AddResult(built, result, answer);
      if (result.found) {
        answer.push_back(NumberOf(result.goal_vertex_id, built.id_of));
        answer.push_back(static_cast<double>(result.goal_index));
      }
      AddContext(built, context, answer);
      const auto stopped = limited(built.graph, context, built.id_of(start),
                                   built.id_of(goal));
      AddResult(built, stopped, answer);
      answer.push_back(stopped.limit_reached);
      AddContext(built, context, answer);
      answer.push_back(BFS::IsReachable(built.graph, built.id_of(start),
                                        built.id_of(goal)));
    }
    traverse(built.graph, context, built.id_of(start));
    AddContext(built, context, answer);
  }
  return answer;
}

using G = Graph<Node>;
using X = SearchContext<Node>;
using Goals = std::vector<int64_t>;

const SearchLimits kFiveExpansions = SearchLimits::MaxExpansions(5);

void Traverse(Dijkstra, const G& g, X& x, int64_t start) {
  Dijkstra::SearchAll(g, x, start);
}
template <typename Search>
void Traverse(Search, const G& g, X& x, int64_t start) {
  Search::TraverseAll(g, x, start);
}

template <typename Search>
Answer AnswerOf(const Built& built) {
  return Searched(
      built,
      [](const G& g, X& x, int64_t start, int64_t goal) {
        return Search::SearchWithResult(g, x, start, goal);
      },
      [](const G& g, X& x, int64_t start, const Goals& goals) {
        return Search::SearchMultiGoal(g, x, start, goals);
      },
      [](const G& g, X& x, int64_t start, int64_t goal) {
        return Search::SearchWithLimits(g, x, start, goal, kFiveExpansions);
      },
      [](const G& g, X& x, int64_t start) { Traverse(Search(), g, x, start); });
}

double NoEstimate(const Node&, const Node&) { return 0.0; }

template <>
Answer AnswerOf<AStar>(const Built& built) {
  return Searched(
      built,
      [](const G& g, X& x, int64_t start, int64_t goal) {
        return AStar::SearchWithResult(g, x, start, goal, NoEstimate);
      },
      [](const G& g, X& x, int64_t start, const Goals& goals) {
        return AStar::SearchMultiGoal(g, x, start, goals, NoEstimate);
      },
      [](const G& g, X& x, int64_t start, int64_t goal) {
        return AStar::SearchWithLimits(g, x, start, goal, NoEstimate,
                                       kFiveExpansions);
      },
      // AStar has no search without a goal
      [](const G&, X&, int64_t) {});
}

template <typename Search>
MultiGoalResult<Node> SearchForMany(const G& graph, X& context,
                                    const Goals& goals) {
  return Search::SearchMultiGoal(graph, context, int64_t{0}, goals);
}

template <>
MultiGoalResult<Node> SearchForMany<AStar>(const G& graph, X& context,
                                           const Goals& goals) {
  return AStar::SearchMultiGoal(graph, context, int64_t{0}, goals, NoEstimate);
}

template <typename Search>
class WholeIdTest : public ::testing::Test {};
using Searches = ::testing::Types<Dijkstra, AStar, BFS, DFS>;
TYPED_TEST_SUITE(WholeIdTest, Searches);

}  // namespace

TYPED_TEST(WholeIdTest, TheAnswerDoesNotDependOnTheIds) {
  for (unsigned seed = 1; seed <= 20; ++seed) {
    const std::vector<Arc> arcs = RandomArcs(seed);
    const Answer want = AnswerOf<TypeParam>(Built(arcs, NearId));
    ASSERT_EQ(AnswerOf<TypeParam>(Built(arcs, FarId)), want) << "seed " << seed;
  }
}

// An edge from a vertex to itself leads nowhere new, so it changes nothing
TYPED_TEST(WholeIdTest, AnEdgeToItsOwnVertexChangesNothing) {
  std::vector<Arc> arcs;
  for (const Arc& arc : RandomArcs(7)) {
    if (arc.from != arc.to) arcs.push_back(arc);
  }
  const Answer without = AnswerOf<TypeParam>(Built(arcs, NearId));
  for (int number = 0; number < kVertexCount; ++number) {
    arcs.push_back(Arc{number, number, 1.0});
  }
  EXPECT_EQ(AnswerOf<TypeParam>(Built(arcs, NearId)), without);
}

// The last of 20 goals is the only one the search can reach
TYPED_TEST(WholeIdTest, EveryGoalOfALongListIsLookedAt) {
  const int last = 20;
  const Built built({Arc{0, last, 1.0}}, NearId);
  Goals goals;
  for (int number = 1; number <= last; ++number) goals.push_back(number);
  SearchContext<Node> context;
  const auto result = SearchForMany<TypeParam>(built.graph, context, goals);
  ASSERT_TRUE(result.found);
  EXPECT_EQ(result.goal_index, goals.size() - 1);
}

TEST(VertexIdTest, AnEdgeIsFoundByItsWholeId) {
  const int64_t near_id = 2;
  const int64_t far_id = near_id + (int64_t{1} << 32);
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{far_id}, 7.0);
  graph.AddEdge(Node{1}, Node{near_id}, 8.0);
  const Graph<Node>& unchanged = graph;

  auto from = graph.FindVertex(1);
  EXPECT_EQ(from->FindEdge(near_id)->cost, 8.0);
  EXPECT_EQ(from->FindEdge(Node{near_id})->cost, 8.0);
  EXPECT_EQ(unchanged.FindVertex(1)->FindEdge(near_id)->cost, 8.0);
  EXPECT_EQ(unchanged.FindVertex(1)->FindEdge(Node{near_id})->cost, 8.0);

  EXPECT_FALSE(*graph.FindVertex(near_id) == *graph.FindVertex(far_id));
  EXPECT_FALSE(Graph<Node>::vertex_iterator::Equal()(
      graph.FindVertex(near_id), graph.FindVertex(far_id)));
}

TEST(VertexIdTest, ANeighbourIsKnownByItsWholeId) {
  const int64_t far_id = 2 + (int64_t{1} << 32);
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  EXPECT_TRUE(graph.FindVertex(1)->CheckNeighbour(int64_t{2}));
  EXPECT_FALSE(graph.FindVertex(1)->CheckNeighbour(far_id));
}

TEST(VertexIdTest, AVertexIsAddedAndRemovedByItsWholeId) {
  const int64_t far_id = 1 + (int64_t{1} << 32);
  Graph<Node> graph;
  graph.AddVertex(Node{1});
  EXPECT_FALSE(graph.RemoveVertexWithResult(Node{far_id}));
  EXPECT_TRUE(graph.AddVertexWithResult(Node{far_id}).second);
  EXPECT_EQ(graph.GetVertexCount(), 2u);
}

// Each function of Graph that takes a vertex, by id and by state. `id` is a
// negative id or one of more than 32 bits, and the graph also holds the
// vertex whose id is the lowest 31 bits of it.
TEST(VertexIdTest, EveryFunctionOfAGraphServesEveryId) {
  const int64_t two_to_the_32 = int64_t{1} << 32;
  for (const int64_t id :
       {int64_t{-7}, two_to_the_32 + 5, 5 - two_to_the_32,
        std::numeric_limits<int64_t>::min(),
        std::numeric_limits<int64_t>::max()}) {
    SCOPED_TRACE(id);
    const int64_t half = id & 0x7fffffff;
    const Node node{id};
    ASSERT_NE(id, half);

    Graph<Node> graph;
    graph.AddVertices({Node{half}, node});
    ASSERT_EQ(graph.GetVertexCount(), 2u);
    graph.AddEdges({std::make_tuple(node, Node{1}, 1.0),
                    std::make_tuple(node, Node{2}, 1.0),
                    std::make_tuple(Node{1}, node, 1.0)});
    ASSERT_EQ(graph.GetEdgeCount(), 3u);
    const Graph<Node>& read = graph;

    ASSERT_NE(graph.FindVertex(id), graph.vertex_end());
    EXPECT_EQ(graph.FindVertex(id)->state.id, id);
    ASSERT_NE(graph.FindVertex(node), graph.vertex_end());
    EXPECT_EQ(graph.FindVertex(node)->state.id, id);
    ASSERT_NE(read.FindVertex(id), read.vertex_end());
    EXPECT_EQ(read.FindVertex(id)->state.id, id);
    ASSERT_NE(read.FindVertex(node), read.vertex_end());
    EXPECT_EQ(read.FindVertex(node)->state.id, id);

    ASSERT_NE(graph.GetVertex(id), nullptr);
    EXPECT_EQ(graph.GetVertex(id)->state.id, id);
    ASSERT_NE(graph.GetVertex(node), nullptr);
    EXPECT_EQ(graph.GetVertex(node)->state.id, id);
    ASSERT_NE(read.GetVertex(id), nullptr);
    EXPECT_EQ(read.GetVertex(id)->state.id, id);
    ASSERT_NE(read.GetVertex(node), nullptr);
    EXPECT_EQ(read.GetVertex(node)->state.id, id);
    EXPECT_EQ(graph.GetVertexSafe(id).state.id, id);
    EXPECT_EQ(read.GetVertexSafe(id).state.id, id);

    EXPECT_TRUE(read.HasVertex(id));
    EXPECT_TRUE(read.HasVertex(node));
    EXPECT_EQ(read.GetOutDegree(id), 2u);
    EXPECT_EQ(read.GetInDegree(id), 1u);
    EXPECT_EQ(read.GetVertexDegree(id), 3u);
    EXPECT_EQ(read.GetNeighbors(id).size(), 2u);
    EXPECT_EQ(read.GetNeighbors(node).size(), 2u);

    // The checks look at the edges out of the vertex
    EXPECT_NO_THROW(read.ValidateAllEdgeWeights());
    graph.GetVertex(id)->edges_to.front().cost = -3.0;
    EXPECT_THROW(read.ValidateAllEdgeWeights(), InvalidArgumentError);
    graph.GetVertex(id)->edges_to.front().cost = 1.0;
    EXPECT_NO_THROW(read.ValidateStructure());
    graph.GetVertex(id)->edges_to.front().src = graph.GetVertex(half);
    EXPECT_THROW(read.ValidateStructure(), DataCorruptionError);
    graph.GetVertex(id)->edges_to.front().src = graph.GetVertex(id);

    // Each way to remove the vertex, and to add it, leaves the other one
    graph.RemoveVertex(id);
    EXPECT_FALSE(graph.HasVertex(id));
    EXPECT_TRUE(graph.AddVertexWithResult(node).second);
    EXPECT_FALSE(graph.AddVertexWithResult(node).second);
    graph.RemoveVertex(node);
    EXPECT_FALSE(graph.HasVertex(id));
    graph.AddVertex(node);
    EXPECT_TRUE(graph.RemoveVertexWithResult(id));
    EXPECT_FALSE(graph.HasVertex(id));
    graph.AddVertex(node);
    EXPECT_TRUE(graph.RemoveVertexWithResult(node));
    EXPECT_FALSE(graph.HasVertex(id));
    graph.AddVertex(node);
    graph.RemoveVertices({node});
    EXPECT_FALSE(graph.HasVertex(id));
    EXPECT_TRUE(graph.HasVertex(half));
  }
}

// The same ids as the root and as another vertex of a tree, through the forms
// for a tree that is const and for one that is not
TEST(VertexIdTest, ATreeServesEveryId) {
  const int64_t two_to_the_32 = int64_t{1} << 32;
  for (const int64_t id :
       {int64_t{-7}, two_to_the_32 + 5, 5 - two_to_the_32,
        std::numeric_limits<int64_t>::min(),
        std::numeric_limits<int64_t>::max()}) {
    SCOPED_TRACE(id);
    const Node node{id};
    const Node half{id & 0x7fffffff};

    Tree<Node> tree;
    tree.AddEdge(node, half, 1.0);
    const Tree<Node>& read = tree;
    ASSERT_NE(tree.GetRootVertex(), tree.vertex_end());
    EXPECT_EQ(tree.GetRootVertex()->state.id, id);
    ASSERT_NE(read.GetRootVertex(), read.vertex_end());
    EXPECT_EQ(read.GetRootVertex()->state.id, id);
    EXPECT_EQ(read.GetParentVertex(node), read.vertex_end());
    ASSERT_NE(read.GetParentVertex(half), read.vertex_end());
    EXPECT_EQ(read.GetParentVertex(half)->state.id, id);
    EXPECT_EQ(read.GetVertexDepth(half), 1);
    EXPECT_EQ(read.GetChildren(id).size(), 1u);
    EXPECT_EQ(read.GetSubtreeSize(id), 2u);

    Tree<Node> other;
    other.AddEdge(half, node, 1.0);
    const Tree<Node>& read_other = other;
    EXPECT_EQ(read_other.GetRootVertex()->state.id, half.id);
    EXPECT_EQ(read_other.GetVertexDepth(node), 1);
    ASSERT_NE(read_other.GetParentVertex(node), read_other.vertex_end());
    EXPECT_EQ(read_other.GetParentVertex(node)->state.id, half.id);
    other.RemoveSubtree(id);
    EXPECT_FALSE(other.HasVertex(id));
    EXPECT_TRUE(other.HasVertex(half));
  }
}

namespace {
// A cost whose copy throws once `copies_left` copies have been made
struct CountedCost {
  static int copies_left;
  CountedCost() = default;
  CountedCost(const CountedCost&) {
    if (copies_left-- == 0) throw std::runtime_error("no copy");
  }
  CountedCost& operator=(const CountedCost&) = default;
};
int CountedCost::copies_left = -1;
}  // namespace

// The two new vertices of an edge that could not be added are both taken out
TEST(VertexIdTest, AFailedEdgeLeavesNeitherVertex) {
  const Node near_node{1};
  const Node far_node{1 + (int64_t{1} << 32)};
  for (bool both_ways : {false, true}) {
    int failures = 0;
    for (int copies = 0; copies < 10; ++copies) {
      Graph<Node, CountedCost> graph;
      const CountedCost cost;
      CountedCost::copies_left = copies;
      bool thrown = false;
      try {
        if (both_ways) {
          graph.AddUndirectedEdge(near_node, far_node, cost);
        } else {
          graph.AddEdge(near_node, far_node, cost);
        }
      } catch (const std::runtime_error&) {
        thrown = true;
      }
      CountedCost::copies_left = -1;
      failures += thrown;
      EXPECT_EQ(graph.GetVertexCount(), thrown ? 0u : 2u)
          << copies << " copies, both ways: " << both_ways;
    }
    EXPECT_GT(failures, 0);
    EXPECT_LT(failures, 10);
  }
}

TEST(FindEdgeTest, AnEdgeToItsOwnVertexIsFoundByState) {
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{1}, 7.0);
  const Graph<Node>& unchanged = graph;
  auto it = graph.FindVertex(1);
  ASSERT_NE(it->FindEdge(Node{1}), it->edge_end());
  EXPECT_EQ(it->FindEdge(Node{1})->cost, 7.0);
  auto fixed = unchanged.FindVertex(1);
  ASSERT_NE(fixed->FindEdge(Node{1}), fixed->edge_end());
  EXPECT_EQ(fixed->FindEdge(Node{1})->cost, 7.0);
}

TEST(LargeGraphTest, EdgesAreCountedBeyondSixteenBits) {
  const int64_t count = 70000;
  Graph<Node> graph;
  for (int64_t id = 1; id <= count; ++id) {
    graph.AddEdge(Node{id}, Node{0}, 1.0);
  }
  EXPECT_EQ(graph.GetEdgeCount(), static_cast<std::size_t>(count));
  EXPECT_EQ(graph.GetInDegree(0), static_cast<std::size_t>(count));
}

TEST(LargeGraphTest, TheEdgesOutOfOneVertexAreCounted) {
  const int64_t count = 300;
  Graph<Node> graph;
  for (int64_t id = 1; id <= count; ++id) {
    graph.AddEdge(Node{0}, Node{id}, 1.0);
  }
  EXPECT_EQ(graph.GetOutDegree(0), static_cast<std::size_t>(count));
}

TEST(VertexIdTest, TheErrorForAnAbsentVertexHoldsItsWholeId) {
  const int64_t far_id = 7 + 5 * (int64_t{1} << 32);
  Graph<Node> graph;
  const Graph<Node>& unchanged = graph;
  for (bool through_const : {false, true}) {
    try {
      if (through_const) {
        unchanged.GetVertexSafe(far_id);
      } else {
        graph.GetVertexSafe(far_id);
      }
      FAIL() << "a vertex that is not there was found";
    } catch (const ElementNotFoundError& error) {
      EXPECT_EQ(error.GetElementId(), far_id);
      EXPECT_NE(std::string(error.what()).find(std::to_string(far_id)),
                std::string::npos)
          << error.what();
    }
  }
}
