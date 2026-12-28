/*
 * cases.cpp
 *
 * Uses of the library that must not compile. check_compile_fail.py compiles
 * this file once for each case and says how a case is written.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cstdint>

#include <string>

#include "graph/graph.hpp"
#include "graph/search/search_context.hpp"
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

// An indexer type that is a pointer to a function
using FunctionIndexer = int64_t (*)(const Node&);

// An indexer that is made from a number, and has no default constructor
struct ScaledIndexer {
  explicit ScaledIndexer(int64_t scale) : scale_(scale) {}
  int64_t operator()(const Node& node) const { return scale_ * node.id; }
  int64_t scale_;
};

// An indexer that is not the identity
struct OffsetIndexer {
  int64_t operator()(int cell) const { return 1000 + cell; }
  int64_t operator()(const Node& node) const { return 1000 + node.id; }
};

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

  // An integer state with the default indexer, and an indexer of the
  // caller's for a state that is not an integer
  xmotion::Graph<int> cells;
  cells.AddEdge(7, 8, 1.0);
  xmotion::Graph<Node, double, OffsetIndexer> offset_nodes;
  offset_nodes.AddEdge(Node{7}, Node{8}, 1.0);
  // A cost of a type that converts to the cost type
  xmotion::SearchContext<Node> context;
  context.GetSearchInfo(1).SetGCost(0);
  xmotion::Tree<Node, double, OffsetIndexer> offset_tree;
  offset_tree.AddEdge(Node{7}, Node{8}, 1.0);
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

//! CASE 5: a graph whose state is an integer, with an indexer of the caller's
//! EXPECT: is its own vertex id
#if CASE == 5
void Case() {
  xmotion::Graph<int, double, OffsetIndexer> graph;  // MUST FAIL
  graph.AddEdge(7, 8, 1.0);
}
#endif

//! CASE 6: a tree whose state is an integer, with an indexer of the caller's
//! EXPECT: is its own vertex id
#if CASE == 6
void Case() {
  xmotion::Tree<long, double, OffsetIndexer> tree;  // MUST FAIL
  tree.AddEdge(7, 8, 1.0);
}
#endif

//! CASE 7: a cost of a type that does not convert to the cost type
#if CASE == 7
void Case(xmotion::SearchContext<Node>& context) {
  context.GetSearchInfo(1).SetGCost(std::string("far"));  // MUST FAIL
}
#endif

//! CASE 8: two limits given as two numbers, of which 0 once meant "no limit"
#if CASE == 8
void Case() {
  const xmotion::SearchLimits limits(5, 0);  // MUST FAIL
  (void)limits;
}
#endif

//! CASE 9: the same with braces
#if CASE == 9
void Case() {
  const xmotion::SearchLimits limits{5, 0};  // MUST FAIL
  (void)limits;
}
#endif

//! CASE 10: a graph whose indexer is a pointer to a function, which the graph
//! would make as a null pointer
//! EXPECT: the StateIndexer must be a class
#if CASE == 10
void Case() {
  xmotion::Graph<Node, double, FunctionIndexer> graph;  // MUST FAIL
  graph.AddVertex(Node{1});
}
#endif

//! CASE 11: a graph whose indexer has no default constructor
//! EXPECT: the StateIndexer must be a class
#if CASE == 11
void Case() {
  xmotion::Graph<Node, double, ScaledIndexer> graph;  // MUST FAIL
  graph.AddVertex(Node{1});
}
#endif
