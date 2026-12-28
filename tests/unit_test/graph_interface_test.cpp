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

}  // namespace
