/*
 * overflow_flag_test.cpp
 *
 * A search refuses a sum of costs that would pass the largest finite value
 * without forming it, so it raises no overflow in the floating-point
 * environment: a program that traps the overflow gets the exception of the
 * library and not the trap.
 *
 * That holds where the compiler keeps the floating-point environment. A
 * compiler that is told nothing may assume that no program reads the flags,
 * and add two costs before the test that guards the sum: Clang does from
 * -O1 on. So this program is built with the option that tells the compiler,
 * see tests/CMakeLists.txt, and is a program of its own for that.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cfenv>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>

#include "gtest/gtest.h"

#include "graph/exceptions.hpp"
#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/dijkstra.hpp"

using namespace xmotion;

namespace {

struct Node {
  int64_t id;
};

// The vertices 0, 1, 2, ... with one edge from each to the next
template <typename Cost>
Graph<Node, Cost> Chain(std::initializer_list<Cost> costs) {
  Graph<Node, Cost> graph;
  int64_t id = 0;
  for (Cost cost : costs) {
    graph.AddEdge(Node{id}, Node{id + 1}, cost);
    ++id;
  }
  return graph;
}

template <typename Cost>
Cost NoEstimate(Node, Node) {
  return Cost{};
}

template <typename Cost>
class OverflowFlagTest : public ::testing::Test {};

using FloatingCosts = ::testing::Types<float, double, long double>;
TYPED_TEST_SUITE(OverflowFlagTest, FloatingCosts);

// The second and the third graph hold the sum that lies half a gap past the
// largest value. It rounds to the IEEE infinity, and the largest value less
// its first cost rounds to its second cost, so a test of one cost against
// that difference lets it by.
TYPED_TEST(OverflowFlagTest, TheRefusedSumIsNotFormed) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost below = std::nextafter(largest, Cost{0});
  const Cost gap = largest - below;
  const Cost three_quarters = largest / 2 + largest / 4;
  volatile Cost half_a_gap_past = static_cast<Cost>(gap + gap / 2) + below;
  ASSERT_TRUE(std::isinf(half_a_gap_past));
  SearchContext<Node, Cost> context;

  for (const auto& graph :
       {Chain<Cost>({three_quarters, three_quarters}),
        Chain<Cost>({static_cast<Cost>(gap + gap / 2), below}),
        Chain<Cost>({below, static_cast<Cost>(gap + gap / 2)})}) {
    ASSERT_EQ(std::feclearexcept(FE_OVERFLOW), 0);
    EXPECT_THROW(Dijkstra::Search(graph, context, Node{0}, Node{2}),
                 InvalidArgumentError);
    EXPECT_EQ(std::fetestexcept(FE_OVERFLOW), 0);
    EXPECT_THROW(
        AStar::Search(graph, context, Node{0}, Node{2}, NoEstimate<Cost>),
        InvalidArgumentError);
    EXPECT_EQ(std::fetestexcept(FE_OVERFLOW), 0);
  }
}

// A* adds a heuristic value to a path cost to order its open list, and stops
// that sum at the largest finite value: search_precondition_test.cpp holds
// the test of the value. Here the two graphs of that test are searched for
// the flag. In the second the two values add up to half a gap past the
// largest value.
TYPED_TEST(OverflowFlagTest, TheSumOfAPathCostAndAnEstimateIsNotFormedPastTheLargestValue) {
  using Cost = TypeParam;
  const Cost largest = std::numeric_limits<Cost>::max();
  const Cost below = std::nextafter(largest, Cost{0});
  const Cost gap = largest - below;
  struct Case {
    Cost to_dead_end;
    Cost estimate_of_dead_end;
  };
  for (const Case& c : {Case{largest / 4, largest},
                        Case{static_cast<Cost>(gap + gap / 2), below}}) {
    // 0 -> 3 is the way to the dead end, and 0 -> 2 the way to the goal
    Graph<Node, Cost> graph;
    graph.AddEdge(Node{0}, Node{3}, c.to_dead_end);
    graph.AddEdge(Node{0}, Node{2}, c.to_dead_end);
    const Cost estimate = c.estimate_of_dead_end;
    const auto heuristic = [estimate](Node from, Node) {
      return from.id == 3 ? estimate : Cost{0};
    };
    SearchContext<Node, Cost> context;

    ASSERT_EQ(std::feclearexcept(FE_OVERFLOW), 0);
    const auto result = AStar::SearchWithResult(graph, context, Node{0},
                                                Node{2}, heuristic);
    EXPECT_EQ(std::fetestexcept(FE_OVERFLOW), 0);
    EXPECT_TRUE(result.found);
    ASSERT_TRUE(context.HasSearchInfo(3));
    EXPECT_EQ(context.GetSearchInfo(3).GetFCost(), largest);
  }
}

}  // namespace
