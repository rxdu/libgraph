/*
 * graph_interface_test.cpp
 *
 * What the functions of Graph return and throw where release 4.0.0 changed
 * it. docs/adr/0017 holds the decision behind each test.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cstdint>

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

}  // namespace
