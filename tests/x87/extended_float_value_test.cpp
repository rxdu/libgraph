/*
 * extended_float_value_test.cpp
 *
 * Description: A heuristic that returns one of GCC's extended
 *   floating-point types, such as `_Float128`, over `float` or `double`
 *   costs. The library assigns such a value to a cost, as 3.x did. GCC
 *   allows that narrowing in an assignment, with a warning that has no
 *   option of its own, and does not allow it for a function argument. The
 *   build gives this file -w for that warning.
 *
 *   It is part of x87_tests because that program is built by GCC only.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cstdint>

#include "gtest/gtest.h"

#include "graph/exceptions.hpp"
#include "graph/graph.hpp"
#include "graph/search/astar.hpp"

// `_Float128` and its kin are types of C++ in GCC from version 13
#if defined(__GNUC__) && !defined(__clang__) && __GNUC__ >= 13

using namespace xmotion;

namespace {

struct Node {
  int64_t id;
};

template <typename Value, typename Cost>
void ExpectAssignedAndChecked() {
  Graph<Node, Cost> graph;
  graph.AddEdge(Node{0}, Node{1}, Cost(1));
  graph.AddEdge(Node{1}, Node{2}, Cost(1));
  SearchContext<Node, Cost> context;
  EXPECT_EQ(AStar::Search(graph, context, Node{0}, Node{2},
                          [](const Node& from, const Node&) {
                            return static_cast<Value>(from.id == 1 ? 0.5 : 0.0);
                          })
                .size(),
            3u);
  EXPECT_EQ(context.GetSearchInfo(1).GetHCost(), Cost(0.5));
  EXPECT_THROW(AStar::Search(graph, context, Node{0}, Node{2},
                             [](const Node& from, const Node&) {
                               return static_cast<Value>(from.id == 1 ? -1.0
                                                                      : 0.0);
                             }),
               InvalidArgumentError);
}

TEST(HeuristicValueOfAnExtendedFloatTest, ItIsAssignedToACostAndChecked) {
  ExpectAssignedAndChecked<_Float128, double>();
  ExpectAssignedAndChecked<_Float128, float>();
  ExpectAssignedAndChecked<_Float64x, double>();
  ExpectAssignedAndChecked<_Float64, float>();
  ExpectAssignedAndChecked<_Float32x, float>();
}

}  // namespace

#endif
