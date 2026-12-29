/*
 * cases.cpp
 *
 * Uses of the library that must not compile. check_compile_fail.py compiles
 * this file once for each case and says how a case is written.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cstddef>
#include <cstdint>

#include <string>

#include "graph/attributes.hpp"
#include "graph/graph.hpp"
#include "graph/impl/dynamic_priority_queue.hpp"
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

// Types at the least alignment that operator new does not align for before
// C++17, and one at the greatest it does align for
struct alignas(2 * alignof(std::max_align_t)) WideNode {
  int64_t id;
};

struct alignas(2 * alignof(std::max_align_t)) WideCost {
  double value;
  bool operator<(const WideCost& other) const { return value < other.value; }
};

struct alignas(2 * alignof(std::max_align_t)) WideIndexer {
  int64_t operator()(const Node& node) const { return node.id; }
};

struct alignas(alignof(std::max_align_t)) MaxAlignedNode {
  int64_t id;
};

// States whose only `id` or `id_` is one that every object of the type
// shares
struct NodeWithASharedId {
  static int64_t id;
};

struct NodeWithASharedIdUnderscore {
  static int64_t id_;
};

struct NodeWithAnEnumeratorId {
  enum { id = 5 };
};

struct NodeWithAnEnumeratorIdUnderscore {
  enum { id_ = 5 };
};

struct LowerWideIdFirst {
  bool operator()(const WideNode& a, const WideNode& b) const {
    return a.id < b.id;
  }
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
  // A state at the alignment of std::max_align_t, which every operator new
  // aligns for
  xmotion::Graph<MaxAlignedNode> aligned_nodes;
  aligned_nodes.AddEdge(MaxAlignedNode{7}, MaxAlignedNode{8}, 1.0);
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
//! EXPECT: the StateIndexer cannot be a pointer
#if CASE == 10
void Case() {
  xmotion::Graph<Node, double, FunctionIndexer> graph;  // MUST FAIL
  graph.AddVertex(Node{1});
}
#endif

// Cases 11 to 16 and 21 hold for C++11 and C++14. From C++17 allocated
// memory is aligned for every type, and the seven must compile.

//! CASE 11: a vertex whose state is aligned more strictly than operator new
//! aligns for
//! EXPECT: a State aligned more strictly than std::max_align_t
//! UNTIL: c++14
#if CASE == 11
void Case() {
  xmotion::Graph<WideNode> graph;
  graph.AddVertex(WideNode{1});  // MUST FAIL
}
#endif

//! CASE 12: an edge whose cost is of such a type
//! EXPECT: a Transition aligned more strictly than std::max_align_t
//! UNTIL: c++14
#if CASE == 12
void Case() {
  xmotion::Graph<Node, WideCost> graph;
  graph.AddEdge(Node{1}, Node{2}, WideCost{1.0});  // MUST FAIL
}
#endif

//! CASE 13: an attribute value of such a type
//! EXPECT: an attribute value aligned more strictly than std::max_align_t
//! UNTIL: c++14
#if CASE == 13
void Case() {
  xmotion::AttributeMap attributes;
  attributes.SetAttribute("pose", WideNode{1});  // MUST FAIL
}
#endif

//! CASE 14: a priority queue of elements of such a type
//! EXPECT: an element aligned more strictly than std::max_align_t
//! UNTIL: c++14
#if CASE == 14
void Case() {
  xmotion::DynamicPriorityQueue<WideNode, LowerWideIdFirst> queue;  // MUST FAIL
}
#endif

//! CASE 15: the search information of a vertex, which holds costs of such a
//! type
//! EXPECT: a Transition aligned more strictly than std::max_align_t
//! UNTIL: c++14
#if CASE == 15
void Case() {
  xmotion::SearchContext<Node, WideCost> context;
  context.GetSearchInfo(1);  // MUST FAIL
}
#endif

//! CASE 16: a vertex of a graph whose indexer is of such a type: each vertex
//! holds an indexer
//! EXPECT: a StateIndexer aligned more strictly than std::max_align_t
//! UNTIL: c++14
#if CASE == 16
void Case() {
  xmotion::Graph<Node, double, WideIndexer> graph;
  graph.AddVertex(Node{1});  // MUST FAIL
}
#endif

//! CASE 17: a state whose only id is a static member, which would make
//! every state the same vertex
#if CASE == 17
void Case() {
  xmotion::Graph<NodeWithASharedId> graph;
  graph.AddVertex(NodeWithASharedId{});  // MUST FAIL
}
#endif

//! CASE 18: the same with a static member id_
#if CASE == 18
void Case() {
  xmotion::Graph<NodeWithASharedIdUnderscore> graph;
  graph.AddVertex(NodeWithASharedIdUnderscore{});  // MUST FAIL
}
#endif

//! CASE 19: the same with an enumerator named id
#if CASE == 19
void Case() {
  xmotion::Graph<NodeWithAnEnumeratorId> graph;
  graph.AddVertex(NodeWithAnEnumeratorId{});  // MUST FAIL
}
#endif

//! CASE 20: the same with an enumerator named id_
#if CASE == 20
void Case() {
  xmotion::Graph<NodeWithAnEnumeratorIdUnderscore> graph;
  graph.AddVertex(NodeWithAnEnumeratorIdUnderscore{});  // MUST FAIL
}
#endif

//! CASE 21: a priority queue of elements aligned more strictly than operator
//! new aligns for, which the program never destroys
//! EXPECT: an element aligned more strictly than std::max_align_t
//! UNTIL: c++14
#if CASE == 21
xmotion::DynamicPriorityQueue<WideNode, LowerWideIdFirst>* Case() {
  return new xmotion::DynamicPriorityQueue<WideNode, LowerWideIdFirst>();  // MUST FAIL
}
#endif

//! CASE 22: the default indexer of a class state called with an integer:
//! only an integer state is its own id
#if CASE == 22
int64_t Case() {
  return xmotion::DefaultIndexer<Node>()(5);  // MUST FAIL
}
#endif

//! CASE 23: the same for a pointer state, where the integer would stand for
//! a null pointer
#if CASE == 23
int64_t Case() {
  return xmotion::DefaultIndexer<Node*>()(0);  // MUST FAIL
}
#endif

//! CASE 24: a cost type of the compiler's own that is not float, double,
//! long double or an integer type, without a specialization of CostTraits.
//! In the GNU dialect the compiler takes __float128 as an arithmetic type,
//! and 3.x compiled this there: CTest runs the cases in that dialect too
//! EXPECT: must be specialized for a cost type that is not
#if CASE == 24
#if defined(__SIZEOF_FLOAT128__)
__extension__ typedef __float128 Quad;
#else
struct Quad {};  // no such type here: a class is refused the same way
#endif
Quad Case() {
  return xmotion::CostTraits<Quad>::infinity();  // MUST FAIL
}
#endif

