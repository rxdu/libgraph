/*
 * cases.cpp
 *
 * Uses of the library that must not compile. check_compile_fail.py compiles
 * this file once for each case and says how a case is written.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cstdint>

#include "graph/graph.hpp"
#include "graph/tree.hpp"

#ifndef CASE
#error "CASE is not defined: this file is compiled by check_compile_fail.py"
#endif

namespace {

struct Node {
  int64_t id;
};

using NodeGraph = xmotion::Graph<Node>;
using NodeTree = xmotion::Tree<Node>;

}  // namespace

//! CASE 0: the control, which uses the same objects in ways that are allowed
#if CASE == 0
void Control(NodeGraph& graph, const NodeGraph& const_graph, NodeTree& tree,
             const NodeTree& const_tree) {
  graph.GetAllEdges().front()->cost = 42.0;
  graph.GetAllEdges().front()->SetCost(42.0);
  graph.FindVertex(1)->edge_begin()->GetDestination()->GetState().id = 77;
  const double cost = const_graph.GetAllEdges().front()->GetCost();
  const int64_t id =
      const_graph.FindVertex(1)->edge_begin()->GetDestination()->GetState().id;
  tree.GetRootVertex()->GetState().id = 5;
  const int64_t root = const_tree.GetRootVertex()->GetState().id;
  (void)cost;
  (void)id;
  (void)root;
}
#endif

//! CASE 1: a cost assigned through the edges of a const graph
#if CASE == 1
void Case(const NodeGraph& const_graph) {
  const_graph.GetAllEdges().front()->cost = 42.0;  // MUST FAIL
}
#endif

//! CASE 2: a cost set through the edges of a const graph
#if CASE == 2
void Case(const NodeGraph& const_graph) {
  const_graph.GetAllEdges().front()->SetCost(42.0);  // MUST FAIL
}
#endif

//! CASE 3: a state changed through the accessors of a const graph
#if CASE == 3
void Case(const NodeGraph& const_graph) {
  const_graph.FindVertex(1)->edge_begin()->GetDestination()->GetState().id = 77;  // MUST FAIL
}
#endif

//! CASE 4: the root of a const tree changed
#if CASE == 4
void Case(const NodeTree& const_tree) {
  const_tree.GetRootVertex()->state.id = 5;  // MUST FAIL
}
#endif
