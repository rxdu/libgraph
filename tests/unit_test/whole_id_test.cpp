/*
 * whole_id_test.cpp
 *
 * A vertex id is an int64_t, and every comparison of ids has to look at all
 * 64 bits. Here each graph is built twice: with the ids 0, 1, 2 ..., and with
 * ids of which many share their lower 32 bits. A search takes the edges of a
 * vertex in the order they were added, so everything it returns must be the
 * same for both, but for the names of the vertices.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cstdint>
#include <random>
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

template <typename OneGoal, typename ManyGoals>
Answer Searched(const Built& built, const OneGoal& one_goal,
                const ManyGoals& many_goals) {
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
    }
  }
  return answer;
}

using G = Graph<Node>;
using X = SearchContext<Node>;
using Goals = std::vector<int64_t>;

template <typename Search>
Answer AnswerOf(const Built& built) {
  return Searched(
      built,
      [](const G& g, X& x, int64_t start, int64_t goal) {
        return Search::SearchWithResult(g, x, start, goal);
      },
      [](const G& g, X& x, int64_t start, const Goals& goals) {
        return Search::SearchMultiGoal(g, x, start, goals);
      });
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
      });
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
