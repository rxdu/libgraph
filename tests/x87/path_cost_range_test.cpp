/*
 * path_cost_range_test.cpp
 *
 * Description: The test of a path cost against infinity() where the
 *   compiler evaluates a floating-point sum in a wider format than the cost
 *   type, as x87 arithmetic does. There a sum can lie below the largest
 *   value of the type while it is evaluated and round to that value when it
 *   is stored. The build gives this program -mfpmath=387; the other test
 *   programs evaluate a sum in the format of its type.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cfloat>
#include <cmath>
#include <cstdint>
#include <limits>

#include "gtest/gtest.h"

#include "graph/exceptions.hpp"
#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/dijkstra.hpp"

#if defined(FLT_EVAL_METHOD) && FLT_EVAL_METHOD == 0
#error "Build this program so that a sum is evaluated in a wider format than its type, for example with -mfpmath=387."
#endif

using namespace xmotion;

namespace {

struct Node {
  int64_t id;
};

template <typename Cost>
Cost NoEstimate(Node, Node) {
  return Cost{};
}

template <typename Cost>
Graph<Node, Cost> TwoEdges(Cost first, Cost second) {
  Graph<Node, Cost> graph;
  graph.AddEdge(Node{0}, Node{1}, first);
  graph.AddEdge(Node{1}, Node{2}, second);
  return graph;
}

// The value below the largest one of the type, and the gap between the two.
// A volatile object holds a value of its type, so the tests compare through
// one.
template <typename Cost>
class WideEvaluationTest : public ::testing::Test {
 protected:
  const Cost largest_ = std::numeric_limits<Cost>::max();
  const Cost below_ = std::nextafter(largest_, Cost{0});
  const Cost gap_ = largest_ - below_;
};

using CostsNarrowerThanTheirSums = ::testing::Types<float, double>;
TYPED_TEST_SUITE(WideEvaluationTest, CostsNarrowerThanTheirSums);

// The value below the largest one, and three quarters of the gap: evaluated
// in the wider format the sum lies below the largest value, and as a value
// of the type it is the largest value, which stands for "not reached".
TYPED_TEST(WideEvaluationTest, ASumThatRoundsToTheLargestValueThrows) {
  using Cost = TypeParam;
  const Cost most_of_gap = this->gap_ / 2 + this->gap_ / 4;
  volatile Cost stored = this->below_ + most_of_gap;
  ASSERT_EQ(stored, this->largest_);
  const auto graph = TwoEdges<Cost>(this->below_, most_of_gap);
  SearchContext<Node, Cost> context;

  EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{2}),
               InvalidArgumentError);
  EXPECT_THROW(
      AStar::Search(graph, context, Node{0}, Node{2}, NoEstimate<Cost>),
      InvalidArgumentError);
}

// With a quarter of the gap the sum lies above the value below the largest
// one while it is evaluated, and is that value once stored.
TYPED_TEST(WideEvaluationTest, ASumThatRoundsToTheValueBelowIsFound) {
  using Cost = TypeParam;
  const Cost quarter_of_gap = this->gap_ / 4;
  volatile Cost stored = this->below_ + quarter_of_gap;
  ASSERT_EQ(stored, this->below_);
  const auto graph = TwoEdges<Cost>(this->below_, quarter_of_gap);
  SearchContext<Node, Cost> context;

  const auto dijkstra =
      Dijkstra::SearchWithResult(graph, context, Node{0}, Node{2});
  volatile Cost dijkstra_cost = dijkstra.total_cost;
  EXPECT_TRUE(dijkstra.found);
  EXPECT_EQ(dijkstra_cost, this->below_);

  const auto astar = AStar::SearchWithResult(graph, context, Node{0}, Node{2},
                                             NoEstimate<Cost>);
  volatile Cost astar_cost = astar.total_cost;
  EXPECT_TRUE(astar.found);
  EXPECT_EQ(astar_cost, this->below_);
}

}  // namespace
