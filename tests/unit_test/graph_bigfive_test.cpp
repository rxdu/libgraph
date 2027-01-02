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

// A state and a cost that are left without their number when they are moved
// from
struct Room {
  int64_t id;
  std::shared_ptr<int> number;
};
struct Toll {
  std::shared_ptr<int> number;
};

// Vertex 9 has no edge, and vertex 1 has one to itself
Graph<Room, Toll> Rooms() {
  const auto room = [](int64_t id) {
    return Room{id, std::make_shared<int>(static_cast<int>(10 * id))};
  };
  const auto toll = [](int number) {
    return Toll{std::make_shared<int>(number)};
  };
  Graph<Room, Toll> graph;
  graph.AddVertex(room(9));
  graph.AddEdge(room(1), room(3), toll(13));
  graph.AddEdge(room(1), room(1), toll(11));
  graph.AddEdge(room(1), room(2), toll(12));
  graph.AddEdge(room(2), room(3), toll(23));
  graph.AddEdge(room(3), room(1), toll(31));
  return graph;
}

// The number of each state and, in order, of each edge; -1 for none
std::vector<int> Numbers(const Graph<Room, Toll>& graph) {
  const auto value = [](const std::shared_ptr<int>& number) {
    return number ? *number : -1;
  };
  std::vector<int> numbers;
  for (int64_t id : {1, 2, 3, 9}) {
    const auto* vertex = graph.GetVertex(id);
    if (vertex == nullptr) continue;
    numbers.push_back(value(vertex->state.number));
    for (const auto& edge : vertex->edges_to) {
      numbers.push_back(value(edge.cost.number));
    }
  }
  return numbers;
}

TEST(CopiedGraphTest, TheOriginalKeepsItsStatesAndCosts) {
  const std::vector<int> all{10, 13, 11, 12, 20, 23, 30, 31, 90};
  const Graph<Room, Toll> graph = Rooms();
  ASSERT_EQ(Numbers(graph), all);

  const Graph<Room, Toll> copy(graph);
  EXPECT_EQ(Numbers(copy), all);
  EXPECT_EQ(Numbers(graph), all);

  Graph<Room, Toll> assigned;
  assigned = graph;
  EXPECT_EQ(Numbers(assigned), all);
  EXPECT_EQ(Numbers(graph), all);
}

// An edge of a copy, and the list of the vertices with an edge into one,
// point to vertices of the copy. The original points to its own as before.
TEST(CopiedGraphTest, EachGraphJoinsItsOwnVertices) {
  const Graph<Room, Toll> graph = Rooms();
  const Graph<Room, Toll> copy(graph);
  for (const auto* joined : {&graph, &copy}) {
    ASSERT_EQ(joined->GetVertexCount(), 4u);
    ASSERT_EQ(joined->GetEdgeCount(), 5u);
    std::size_t incoming = 0;
    for (const auto& vertex : joined->vertices()) {
      for (const auto& edge : vertex.edges_to) {
        EXPECT_EQ(edge.src, &vertex);
        EXPECT_EQ(edge.dst, joined->GetVertex(edge.dst->vertex_id));
      }
      for (const auto* from : vertex.vertices_from) {
        EXPECT_EQ(from, joined->GetVertex(from->vertex_id));
        EXPECT_NE(from->FindEdge(vertex.vertex_id), from->edge_end());
        ++incoming;
      }
    }
    EXPECT_EQ(incoming, 5u);
    EXPECT_NO_THROW(joined->ValidateStructure());
  }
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
