/*
 * graph_interface_test.cpp
 *
 * What the functions of Graph return and throw where release 4.0.0 changed
 * it. docs/adr/0017 holds the decision behind each test.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <type_traits>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/tree.hpp"

using namespace xmotion;

namespace {

struct Node {
  int64_t id;
};

TEST(GraphInterfaceTest, GetEdgeWeightThrowsForAnEdgeThatIsNotThere) {
  Graph<Node> graph;
  graph.AddEdge(Node{1}, Node{2}, 0.0);
  graph.AddVertex(Node{3});

  // An edge of cost 0 is an edge
  EXPECT_EQ(graph.GetEdgeWeight(Node{1}, Node{2}), 0.0);

  EXPECT_THROW(graph.GetEdgeWeight(Node{2}, Node{1}), ElementNotFoundError)
      << "both vertices are there, the edge is not";
  EXPECT_THROW(graph.GetEdgeWeight(Node{1}, Node{3}), ElementNotFoundError);
  EXPECT_THROW(graph.GetEdgeWeight(Node{1}, Node{9}), ElementNotFoundError)
      << "the destination is not in the graph";
  EXPECT_THROW(graph.GetEdgeWeight(Node{9}, Node{1}), ElementNotFoundError)
      << "the source is not in the graph";

  const Graph<Node>& const_graph = graph;
  EXPECT_THROW(const_graph.GetEdgeWeight(Node{2}, Node{1}),
               ElementNotFoundError);
  EXPECT_EQ(graph.GetVertexCount(), 3u) << "a question adds no vertex";
}

// What the standard asks of an iterator, where the vertex iterators did not
// follow it: value_type names no const, an iterator that is const still
// gives the vertex it points to, and the two kinds compare with each other.
TEST(GraphInterfaceTest, VertexIteratorsFollowTheConventionsOfTheStandard) {
  using G = Graph<Node>;
  static_assert(
      std::is_same<std::iterator_traits<G::const_vertex_iterator>::value_type,
                   G::Vertex>::value,
      "value_type of a const iterator is the type without const");
  static_assert(
      std::is_same<std::iterator_traits<G::const_vertex_iterator>::reference,
                   const G::Vertex&>::value,
      "its reference is to a const vertex");
  static_assert(
      std::is_same<std::iterator_traits<G::vertex_iterator>::value_type,
                   G::Vertex>::value,
      "");

  G graph;
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  const G& const_graph = graph;

  // The two kinds compare, in either order
  EXPECT_TRUE(graph.vertex_end() == const_graph.vertex_end());
  EXPECT_TRUE(const_graph.vertex_end() == graph.vertex_end());
  EXPECT_TRUE(graph.vertex_begin() != const_graph.vertex_end());
  EXPECT_TRUE(const_graph.vertex_begin() != graph.vertex_end());
  EXPECT_TRUE(graph.FindVertex(1) == const_graph.FindVertex(1));
  EXPECT_FALSE(graph.FindVertex(1) != const_graph.FindVertex(1));
  EXPECT_TRUE(graph.FindVertex(1) != const_graph.FindVertex(2));
  EXPECT_FALSE(graph.FindVertex(1) == const_graph.FindVertex(2));

  // A const iterator object is not an iterator to a const vertex
  const G::vertex_iterator fixed = graph.FindVertex(1);
  static_assert(std::is_same<decltype(*fixed), G::Vertex&>::value, "");
  static_assert(std::is_same<decltype(fixed.operator->()), G::Vertex*>::value,
                "");
  fixed->edges_to.front().cost = 4.0;
  EXPECT_EQ(graph.GetEdgeWeight(Node{1}, Node{2}), 4.0);
  (*fixed).edges_to.front().cost = 5.0;
  EXPECT_EQ(graph.GetEdgeWeight(Node{1}, Node{2}), 5.0);

  // An algorithm of the standard takes them
  EXPECT_EQ(std::distance(const_graph.vertex_begin(), const_graph.vertex_end()),
            2);
  const auto two = std::find_if(
      graph.vertex_begin(), graph.vertex_end(),
      [](const G::Vertex& vertex) { return vertex.vertex_id == 2; });
  ASSERT_TRUE(two != graph.vertex_end());
  EXPECT_EQ(two->vertex_id, 2);
}

// A graph that is const gives const edges, and the accessors of a const
// edge give const vertices. tests/compile_fail holds the writes that must
// not compile.
TEST(GraphInterfaceTest, AConstGraphGivesConstEdgesAndVertices) {
  using G = Graph<Node>;
  static_assert(
      std::is_same<decltype(std::declval<const G&>().GetAllEdges()),
                   std::vector<G::const_edge_iterator>>::value,
      "");
  static_assert(std::is_same<decltype(std::declval<G&>().GetAllEdges()),
                             std::vector<G::edge_iterator>>::value,
                "");
  static_assert(
      std::is_same<decltype(std::declval<const Tree<Node>&>().GetRootVertex()),
                   Tree<Node>::const_vertex_iterator>::value,
      "");
  static_assert(
      std::is_same<decltype(std::declval<Tree<Node>&>().GetRootVertex()),
                   Tree<Node>::vertex_iterator>::value,
      "");

  G graph;
  graph.AddEdge(Node{1}, Node{2}, 1.5);
  graph.AddEdge(Node{2}, Node{3}, 2.5);
  const G& const_graph = graph;

  const auto const_edges = const_graph.GetAllEdges();
  ASSERT_EQ(const_edges.size(), 2u);
  double sum = 0.0;
  for (const auto& edge : const_edges) {
    static_assert(
        std::is_same<decltype(edge->GetDestination()), const G::Vertex*>::value,
        "");
    static_assert(
        std::is_same<decltype(edge->GetSource()), const G::Vertex*>::value, "");
    static_assert(std::is_same<decltype(edge->GetDestination()->GetState()),
                               const Node&>::value,
                  "");
    static_assert(std::is_same<decltype(edge->GetCost()), const double&>::value,
                  "");
    EXPECT_EQ(edge->GetSource(), edge->src);
    EXPECT_EQ(edge->GetDestination(), edge->dst);
    EXPECT_EQ(edge->GetDestination()->GetState().id,
              edge->GetSource()->GetState().id + 1);
    sum += edge->GetCost();
  }
  EXPECT_DOUBLE_EQ(sum, 4.0);

  // A graph that is not const gives edges and vertices that can be changed
  auto edges = graph.GetAllEdges();
  ASSERT_EQ(edges.size(), 2u);
  for (auto& edge : edges) {
    static_assert(
        std::is_same<decltype(edge->GetDestination()), G::Vertex*>::value, "");
    EXPECT_EQ(edge->GetSource(), edge->src);
    EXPECT_EQ(edge->GetDestination(), edge->dst);
    EXPECT_EQ(&edge->GetSource()->GetState(), &edge->src->state);
    edge->SetCost(edge->GetCost() + 10.0);
  }
  EXPECT_DOUBLE_EQ(graph.GetEdgeWeight(Node{1}, Node{2}), 11.5);
  EXPECT_DOUBLE_EQ(graph.GetEdgeWeight(Node{2}, Node{3}), 12.5);

  Tree<Node> tree;
  tree.AddEdge(Node{1}, Node{2}, 1.0);
  const Tree<Node>& const_tree = tree;
  ASSERT_TRUE(const_tree.GetRootVertex() != const_tree.vertex_end());
  EXPECT_EQ(const_tree.GetRootVertex()->GetState().id, 1);
  EXPECT_TRUE(const_tree.GetRootVertex() == tree.GetRootVertex());
  // A tree without a root gives its own end, const or not
  Tree<Node> empty;
  const Tree<Node>& const_empty = empty;
  EXPECT_TRUE(empty.GetRootVertex() == empty.vertex_end());
  EXPECT_TRUE(const_empty.GetRootVertex() == const_empty.vertex_end());
}

// A const tree answers for the parent of a vertex as it answers for its
// depth, and gives a vertex that cannot be changed
TEST(ConstAccessTest, AConstTreeGivesTheParentOfAVertex) {
  Tree<Node> tree;
  tree.AddEdge(Node{1}, Node{2}, 1.0);
  tree.AddEdge(Node{2}, Node{3}, 1.0);
  tree.AddEdge(Node{1}, Node{4}, 1.0);
  const Tree<Node>& const_tree = tree;

  static_assert(
      std::is_same<decltype(const_tree.GetParentVertex(int64_t{3})),
                   Tree<Node>::const_vertex_iterator>::value,
      "");
  static_assert(std::is_same<decltype(const_tree.GetParentVertex(Node{3})),
                             Tree<Node>::const_vertex_iterator>::value,
                "");
  static_assert(std::is_same<decltype(tree.GetParentVertex(int64_t{3})),
                             Tree<Node>::vertex_iterator>::value,
                "");

  for (int64_t id : {2, 3, 4}) {
    const auto parent = const_tree.GetParentVertex(id);
    ASSERT_TRUE(parent != const_tree.vertex_end()) << id;
    EXPECT_EQ(parent->GetState().id, tree.GetParentVertex(id)->vertex_id);
    EXPECT_TRUE(parent == tree.GetParentVertex(id)) << id;
  }
  EXPECT_EQ(const_tree.GetParentVertex(int64_t{3})->vertex_id, 2);
  EXPECT_EQ(const_tree.GetParentVertex(Node{4})->vertex_id, 1);
  // The root has none
  EXPECT_TRUE(const_tree.GetParentVertex(int64_t{1}) == const_tree.vertex_end());
  // The two forms report a vertex that is not there in the same way
  EXPECT_THROW(const_tree.GetParentVertex(int64_t{9}), ElementNotFoundError);
  EXPECT_THROW(const_tree.GetParentVertex(Node{9}), ElementNotFoundError);
  EXPECT_THROW(tree.GetParentVertex(int64_t{9}), ElementNotFoundError);

  // The top of a detached branch has none either
  tree.RemoveEdge(Node{1}, Node{2});
  EXPECT_TRUE(const_tree.GetParentVertex(int64_t{2}) == const_tree.vertex_end());
  EXPECT_EQ(const_tree.GetParentVertex(int64_t{3})->vertex_id, 2);
}

// A const vertex lists its neighbours as vertices that cannot be changed
TEST(ConstAccessTest, AConstVertexGivesItsNeighbours) {
  using G = Graph<Node>;
  G graph;
  graph.AddEdge(Node{1}, Node{2}, 1.0);
  graph.AddEdge(Node{1}, Node{3}, 1.0);
  graph.AddEdge(Node{3}, Node{1}, 1.0);
  const G& const_graph = graph;

  const G::Vertex& vertex = *const_graph.FindVertex(1);
  static_assert(std::is_same<decltype(vertex.GetNeighbours()),
                             std::vector<const G::Vertex*>>::value,
                "");
  static_assert(
      std::is_same<decltype(graph.FindVertex(1)->GetNeighbours()),
                   std::vector<G::Vertex*>>::value,
      "");

  const std::vector<const G::Vertex*> neighbours = vertex.GetNeighbours();
  ASSERT_EQ(neighbours.size(), 2u);
  EXPECT_EQ(neighbours[0]->vertex_id, 2);
  EXPECT_EQ(neighbours[1]->vertex_id, 3);
  EXPECT_EQ(neighbours[0], &*graph.FindVertex(2));
  EXPECT_EQ(neighbours[1], &*graph.FindVertex(3));
  EXPECT_TRUE(const_graph.FindVertex(2)->GetNeighbours().empty());
}

}  // namespace
