/*
 * graph_bigfive_test.cpp
 *
 * Created on: Sep 04, 2018 02:15
 * Description: the default, copy and move constructors and the two
 * assignments of Graph, by the vertices and edges each graph holds
 * afterwards.
 *
 * Copyright (c) 2018 Ruixiang Du (rdu)
 */

#include <stdio.h>
#include <vector>
#include <memory>
#include <utility>

#include "gtest/gtest.h"

#include "graph/graph.hpp"

using namespace xmotion;

namespace {

struct TestState {
  TestState(uint64_t id) : id_(id){};

  int64_t id_;
};

struct GraphBigFiveTest : testing::Test {
  std::vector<TestState *> nodes;
  std::vector<std::shared_ptr<TestState>> shared_nodes;

  GraphBigFiveTest() {
    for (int i = 0; i < 9; i++) {
      nodes.push_back(new TestState(i));
      shared_nodes.push_back(std::make_shared<TestState>(i));
    }
  }

  virtual ~GraphBigFiveTest() {
    for (auto &nd : nodes) delete nd;
  }
};

TEST_F(GraphBigFiveTest, DefaultConstructor) {
  // create a graph
  Graph<TestState> graph;

  graph.AddEdge(*(nodes[0]), *(nodes[1]), 1.0);
  graph.AddEdge(*(nodes[0]), *(nodes[3]), 1.5);
  graph.AddEdge(*(nodes[1]), *(nodes[0]), 2.0);
  graph.AddEdge(*(nodes[1]), *(nodes[4]), 2.5);
  graph.AddEdge(*(nodes[1]), *(nodes[2]), 1.0);
  graph.AddEdge(*(nodes[2]), *(nodes[5]), 2.0);

  ASSERT_EQ(graph.GetVertexCount(), 6u)
      << "Failed to add vertices to original graph ";
  ASSERT_EQ(graph.GetEdgeCount(), 6u)
      << "Failed to add edges to original graph ";
}

TEST_F(GraphBigFiveTest, CopyConstructor) {
  // create a graph
  Graph<TestState> graph;

  graph.AddEdge(*(nodes[0]), *(nodes[1]), 1.0);
  graph.AddEdge(*(nodes[0]), *(nodes[3]), 1.5);
  graph.AddEdge(*(nodes[1]), *(nodes[0]), 2.0);
  graph.AddEdge(*(nodes[1]), *(nodes[4]), 2.5);
  graph.AddEdge(*(nodes[1]), *(nodes[2]), 1.0);
  graph.AddEdge(*(nodes[2]), *(nodes[5]), 2.0);

  ASSERT_EQ(graph.GetVertexCount(), 6u)
      << "Failed to add vertices to original graph ";
  ASSERT_EQ(graph.GetEdgeCount(), 6u)
      << "Failed to add edges to original graph ";

  Graph<TestState> copy_graph(graph);

  ASSERT_EQ(copy_graph.GetVertexCount(), 6u)
      << "Failed to add vertices to copied graph ";
  ASSERT_EQ(copy_graph.GetEdgeCount(), 6u)
      << "Failed to add vertices to copied graph ";

  Graph<TestState> copy_graph2 = copy_graph;

  ASSERT_EQ(copy_graph2.GetVertexCount(), 6u)
      << "Failed to add vertices to copied graph 2 ";
  ASSERT_EQ(copy_graph2.GetEdgeCount(), 6u)
      << "Failed to add vertices to copied graph 2 ";

  // A copy holds the costs, and vertices of its own
  EXPECT_DOUBLE_EQ(copy_graph2.GetEdgeWeight(*(nodes[1]), *(nodes[4])), 2.5);
  graph.RemoveVertex(1);
  EXPECT_EQ(copy_graph.GetVertexCount(), 6u);
  EXPECT_EQ(copy_graph.GetEdgeCount(), 6u);
}

TEST_F(GraphBigFiveTest, AssignmentOperator) {
  // create a graph
  Graph<TestState> graph;

  graph.AddEdge(*(nodes[0]), *(nodes[1]), 1.0);
  graph.AddEdge(*(nodes[0]), *(nodes[3]), 1.5);
  graph.AddEdge(*(nodes[1]), *(nodes[0]), 2.0);
  graph.AddEdge(*(nodes[1]), *(nodes[4]), 2.5);
  graph.AddEdge(*(nodes[1]), *(nodes[2]), 1.0);
  graph.AddEdge(*(nodes[2]), *(nodes[5]), 2.0);

  ASSERT_EQ(graph.GetVertexCount(), 6u)
      << "Failed to add vertices to original graph ";
  ASSERT_EQ(graph.GetEdgeCount(), 6u)
      << "Failed to add edges to original graph ";

  Graph<TestState> assign_graph;
  assign_graph = graph;

  ASSERT_EQ(assign_graph.GetVertexCount(), 6u)
      << "Failed to add vertices to assigned graph ";
  ASSERT_EQ(assign_graph.GetEdgeCount(), 6u)
      << "Failed to add vertices to assigned graph ";

  // The target holds the costs, and vertices of its own
  EXPECT_DOUBLE_EQ(assign_graph.GetEdgeWeight(*(nodes[1]), *(nodes[4])), 2.5);
  graph.RemoveVertex(1);
  EXPECT_EQ(assign_graph.GetVertexCount(), 6u);
  EXPECT_EQ(assign_graph.GetEdgeCount(), 6u);
}

Graph<TestState> CreateGraph() {
  Graph<TestState> graph;

  graph.AddEdge(TestState(0), TestState(1), 1.0);
  graph.AddEdge(TestState(0), TestState(3), 1.5);
  graph.AddEdge(TestState(1), TestState(0), 2.0);
  graph.AddEdge(TestState(1), TestState(4), 2.5);
  graph.AddEdge(TestState(1), TestState(2), 1.0);
  graph.AddEdge(TestState(2), TestState(5), 2.0);

  return graph;
}

TEST_F(GraphBigFiveTest, MoveConstructor) {
  // create a graph
  // std::move: from a temporary the compiler may build the graph in place
  // and never call the move constructor
  Graph<TestState> source = CreateGraph();
  Graph<TestState> move_graph(std::move(source));
  EXPECT_EQ(source.GetVertexCount(), 0u);

  ASSERT_EQ(move_graph.GetVertexCount(), 6u)
      << "Failed to add vertices to moved graph ";
  ASSERT_EQ(move_graph.GetEdgeCount(), 6u)
      << "Failed to add vertices to moved graph ";
}

TEST_F(GraphBigFiveTest, MoveAssignConstructor) {
  // create a graph
  Graph<TestState> move_graph;
  move_graph = CreateGraph();

  ASSERT_EQ(move_graph.GetVertexCount(), 6u)
      << "Failed to add vertices to move assigned graph ";
  ASSERT_EQ(move_graph.GetEdgeCount(), 6u)
      << "Failed to add vertices to move assigned graph ";
}

// A move assignment exchanges the vertices of the two graphs
TEST_F(GraphBigFiveTest, MoveAssignmentHandsTheOldVerticesToTheSource) {
  Graph<TestState> target;
  target.AddVertex(TestState(50));
  const auto* old_vertex = target.GetVertex(50);
  Graph<TestState> source = CreateGraph();

  target = std::move(source);
  EXPECT_EQ(target.GetVertexCount(), 6u);
  EXPECT_EQ(source.GetVertexCount(), 1u);
  EXPECT_EQ(source.GetVertex(50), old_vertex);
}

TEST_F(GraphBigFiveTest, AGraphMovedToItselfKeepsItsVertices) {
  Graph<TestState> graph = CreateGraph();
  Graph<TestState>& same = graph;
  graph = std::move(same);
  EXPECT_EQ(graph.GetVertexCount(), 6u);
  EXPECT_EQ(graph.GetEdgeCount(), 6u);
}

TEST_F(GraphBigFiveTest, AGraphSwappedWithItselfKeepsItsVertices) {
  Graph<TestState> graph = CreateGraph();
  graph.swap(graph);
  EXPECT_EQ(graph.GetVertexCount(), 6u);
  EXPECT_EQ(graph.GetEdgeCount(), 6u);
  EXPECT_NO_THROW(graph.ValidateStructure());
}

// An empty graph is assigned like any other, by a copy and by a move
TEST_F(GraphBigFiveTest, AnEmptyGraphAssignedEmptiesTheTarget) {
  const Graph<TestState> empty;
  Graph<TestState> copied_to = CreateGraph();
  copied_to = empty;
  EXPECT_TRUE(copied_to.empty());
  EXPECT_EQ(copied_to.GetEdgeCount(), 0u);

  Graph<TestState> moved_to = CreateGraph();
  moved_to = Graph<TestState>();
  EXPECT_TRUE(moved_to.empty());
  EXPECT_EQ(moved_to.GetEdgeCount(), 0u);
  EXPECT_FALSE(moved_to.HasVertex(0));
}

TEST_F(GraphBigFiveTest, AnEmptyListChangesNothing) {
  Graph<TestState> graph = CreateGraph();
  graph.AddVertices({});
  graph.AddEdges({});
  graph.RemoveVertices({});
  EXPECT_EQ(graph.GetVertexCount(), 6u);
  EXPECT_EQ(graph.GetEdgeCount(), 6u);
}

}  // namespace
