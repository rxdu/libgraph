/*
 * graph_mod_test.cpp
 *
 * Created on: Mar 14, 2018 15:37
 * Description: adding and removing the vertices and edges of a Graph, the
 * functions that count and query them, the forms that return a result, and
 * the functions that take several vertices or edges.
 *
 * Copyright (c) 2018 Ruixiang Du (rdu)
 */

#include <limits>
#include <cmath>
#include <cstdint>
#include <functional>
#include <stdexcept>
#include <vector>
#include <set>
#include <tuple>

#include "gtest/gtest.h"

#include "graph/graph.hpp"
#include "graph/tree.hpp"
#include "graph/search/search_context.hpp"

using namespace xmotion;

namespace {

struct TestState {
  TestState(uint64_t id) : id_(id) {};

  int64_t id_;
};

struct GraphModificationTest : testing::Test {
  GraphModificationTest() {
    for (int i = 0; i < 9; i++) nodes.push_back(new TestState(i));
  }

  virtual ~GraphModificationTest() {
    for (auto &nd : nodes) delete nd;
  }

  std::vector<TestState *> nodes;
};

TEST_F(GraphModificationTest, VertexMod) {
  // create a graph
  Graph<TestState *> graph;

  ASSERT_EQ(graph.GetVertexCount(), 0u)
      << "Graph should have no vertex now";

  graph.AddVertex(nodes[0]);
  graph.AddVertex(nodes[1]);

  ASSERT_EQ(graph.GetVertexCount(), 2u)
      << "Failed to add vertices to pointer-type graph ";

  ASSERT_EQ(graph.FindVertex(0)->vertex_id, 0)
      << "Failed to find added vertex by associated state ID from pointer-type "
         "graph ";
  ASSERT_EQ(graph.FindVertex(nodes[1])->vertex_id, 1)
      << "Failed to find added vertex by associated state from pointer-type "
         "graph ";

  ASSERT_EQ(graph.FindVertex(-1), graph.vertex_end());
  ASSERT_EQ(graph.FindVertex(nodes[2]), graph.vertex_end());

  graph.RemoveVertex(0);

  ASSERT_EQ(graph.GetVertexCount(), 1u)
      << "Failed to remove vertex by associated state ID from pointer-type "
         "graph ";
  ASSERT_TRUE(graph.FindVertex(0) == graph.vertex_end())
      << "Failed to remove vertex by associated state ID from pointer-type "
         "graph ";
  ASSERT_EQ(graph.FindVertex(1)->vertex_id, 1)
      << "Removed wrong vertex by associated state ID from pointer-type graph ";

  graph.RemoveVertex(nodes[1]);

  ASSERT_EQ(graph.GetVertexCount(), 0u)
      << "Failed to remove vertex by associated state from pointer-type graph ";
  ASSERT_TRUE(graph.FindVertex(1) == graph.vertex_end())
      << "Failed to remove vertex by associated state from pointer-type graph ";
}

TEST_F(GraphModificationTest, EdgeMod) {
  Graph<TestState *> graph;

  ASSERT_EQ(graph.GetEdgeCount(), 0u) << "Graph should have no edge now";

  graph.AddEdge(nodes[0], nodes[1], 1.2);
  graph.AddEdge(nodes[1], nodes[2], 1.5);

  // print edges
  {
    auto edges = graph.GetAllEdges();
    for (auto &edge : edges) {
    }
  }

  ASSERT_EQ(graph.GetEdgeCount(), 2u)
      << "Failed to add directed edges to pointer-type graph";
  std::vector<Graph<TestState *>::edge_iterator> edges;
  for (auto it = graph.FindVertex(0)->edge_begin();
       it != graph.FindVertex(0)->edge_end(); ++it)
    edges.push_back(it);
  ASSERT_EQ(edges.size(), 1)
      << "Wrong number of directed edges added to vertex in pointer-type graph";
  ASSERT_EQ(edges.front()->src->vertex_id, 0)
      << "Wrong src of directed edges added to vertex in pointer-type graph";
  ASSERT_EQ(edges.front()->dst->vertex_id, 1)
      << "Wrong dst of directed edges added to vertex in pointer-type graph";
  ASSERT_EQ(edges.front()->cost, 1.2)
      << "Wrong cost of directed edges added to vertex in pointer-type graph";

  ASSERT_EQ(graph.FindVertex(nodes[1])->edges_to.size(), 1)
      << "Failed to add edge to vertex";
  ASSERT_EQ(graph.FindVertex(nodes[2])->vertices_from.size(), 1)
      << "Failed to maintain list of vertices_from";

  graph.RemoveEdge(nodes[1], nodes[2]);

  ASSERT_EQ(graph.FindVertex(nodes[1])->edges_to.size(), 0)
      << "Failed to remove edge frome vertex";
  ASSERT_EQ(graph.FindVertex(nodes[2])->vertices_from.size(), 0)
      << "Failed to maintain list of vertices_from";

  ASSERT_EQ(graph.GetEdgeCount(), 1u)
      << "Failed to remove a directed edge from pointer-type graph";

  // remove non-existing edge
  graph.RemoveEdge(nodes[1], nodes[3]);
  ASSERT_EQ(graph.GetEdgeCount(), 1u);

  graph.RemoveUndirectedEdge(nodes[1], nodes[3]);
  ASSERT_EQ(graph.GetEdgeCount(), 1u);

  edges.clear();
  for (auto it = graph.FindVertex(0)->edge_begin();
       it != graph.FindVertex(0)->edge_end(); ++it)
    edges.push_back(it);
  bool edge_intact =
      (edges.size() == 1) && (edges.front()->src->vertex_id == 0) &&
      (edges.front()->dst->vertex_id == 1) && (edges.front()->cost == 1.2);
  ASSERT_TRUE(edge_intact) << "A wrong edge is removed from pointer-type graph";

  graph.AddUndirectedEdge(nodes[3], nodes[4], 1.8);
  graph.AddUndirectedEdge(nodes[4], nodes[5], 2.0);
  ASSERT_EQ(graph.GetEdgeCount(), 5u)
      << "Failed to add a undirected edge from pointer-type graph";

  graph.RemoveUndirectedEdge(nodes[4], nodes[5]);
  ASSERT_EQ(graph.GetEdgeCount(), 3u)
      << "Failed to remove a undirected edge from pointer-type graph";
}

// An undirected edge from a vertex to itself is one edge. Removing it is
// reported as a removal.
TEST(UndirectedSelfLoopTest, RemovingItReportsTheRemoval) {
  Graph<int> graph;
  graph.AddUndirectedEdge(1, 1, 2.0);
  graph.AddUndirectedEdge(1, 2, 3.0);
  ASSERT_EQ(graph.GetEdgeCount(), 3u);

  EXPECT_EQ(graph.RemoveUndirectedEdge(1, 1), 1u);
  EXPECT_EQ(graph.GetEdgeCount(), 2u);
  EXPECT_FALSE(graph.HasEdge(1, 1));
  EXPECT_EQ(graph.RemoveUndirectedEdge(1, 1), 0u) << "nothing was left to remove";
  EXPECT_NO_THROW(graph.ValidateStructure());

  EXPECT_EQ(graph.RemoveUndirectedEdge(2, 1), 2u);
  EXPECT_EQ(graph.GetEdgeCount(), 0u);
}

// As std::map::erase, RemoveUndirectedEdge() returns how many it removed:
// the directed edges between the two vertices that the graph held.
TEST(UndirectedEdgeTest, RemovingReturnsTheNumberOfDirectedEdgesRemoved) {
  Graph<int> graph;
  graph.AddUndirectedEdge(1, 2, 3.0);
  graph.AddEdge(3, 4, 1.0);
  graph.AddEdge(6, 5, 1.0);

  EXPECT_EQ(graph.RemoveUndirectedEdge(1, 2), 2u);
  EXPECT_EQ(graph.RemoveUndirectedEdge(1, 2), 0u);
  EXPECT_EQ(graph.RemoveUndirectedEdge(3, 4), 1u) << "only 3 to 4 was there";
  EXPECT_FALSE(graph.HasEdge(3, 4)) << "and it is removed";
  EXPECT_EQ(graph.RemoveUndirectedEdge(5, 6), 1u) << "only 6 to 5 was there";
  EXPECT_FALSE(graph.HasEdge(6, 5));
  EXPECT_EQ(graph.RemoveUndirectedEdge(7, 8), 0u) << "neither vertex is there";
  EXPECT_EQ(graph.GetEdgeCount(), 0u);

  // In a condition, the result says that the graph changed
  graph.AddEdge(3, 4, 1.0);
  EXPECT_TRUE(graph.RemoveUndirectedEdge(4, 3));
  EXPECT_NO_THROW(graph.ValidateStructure());
}

TEST_F(GraphModificationTest, RemoveVertexWithEdge) {
  Graph<TestState *> graph;

  ASSERT_EQ(graph.GetEdgeCount(), 0u) << "Graph should have no edge now";

  graph.AddEdge(nodes[0], nodes[1], 1.2);
  graph.AddEdge(nodes[1], nodes[2], 1.5);

  graph.RemoveVertex(2);
  ASSERT_EQ(graph.GetVertexCount(), 2u);
  ASSERT_EQ(graph.GetEdgeCount(), 1u);

  graph.AddEdge(nodes[1], nodes[2], 1.5);
  graph.AddEdge(nodes[1], nodes[3], 1.5);
  graph.RemoveVertex(1);
  ASSERT_EQ(graph.GetVertexCount(), 3u);
  ASSERT_EQ(graph.GetEdgeCount(), 0u);

  graph.AddEdge(nodes[0], nodes[1], 1.2);
  graph.AddEdge(nodes[1], nodes[2], 1.5);
  graph.AddEdge(nodes[1], nodes[3], 1.5);
  graph.RemoveVertex(2);
  // The first AddEdge put vertex 1 back; 0 -> 1 and 1 -> 3 are left
  ASSERT_EQ(graph.GetVertexCount(), 3u);
  ASSERT_EQ(graph.GetEdgeCount(), 2u);
}

TEST_F(GraphModificationTest, ClearVertexEdge) {
  Graph<TestState *> graph;

  ASSERT_EQ(graph.GetVertexCount(), 0u)
      << "Graph should have no vertex at beginning";
  ASSERT_EQ(graph.GetEdgeCount(), 0u)
      << "Graph should have no edge at beginning";

  graph.AddEdge(nodes[0], nodes[1], 1.2);
  graph.AddEdge(nodes[1], nodes[2], 1.5);

  ASSERT_TRUE(graph.GetVertexCount() == 3 &&
              graph.GetEdgeCount() == 2)
      << "Graph should have some vertices and edges now";

  graph.ClearAll();

  ASSERT_TRUE(graph.GetVertexCount() == 0 &&
              graph.GetEdgeCount() == 0)
      << "Graph should be empty now";
}

TEST_F(GraphModificationTest, ConvenienceMethodsVertexQueries) {
  Graph<TestState *> graph;
  
  // Test HasVertex
  ASSERT_FALSE(graph.HasVertex(0)) << "Empty graph should have no vertices";
  
  graph.AddVertex(nodes[0]);
  graph.AddVertex(nodes[1]);
  graph.AddVertex(nodes[2]);
  
  ASSERT_TRUE(graph.HasVertex(0)) << "Graph should have vertex 0";
  ASSERT_TRUE(graph.HasVertex(1)) << "Graph should have vertex 1";
  ASSERT_FALSE(graph.HasVertex(5)) << "Graph should not have vertex 5";
  ASSERT_TRUE(graph.HasVertex(nodes[0])) << "Graph should have vertex by state";
  
  // Test GetVertex
  auto* vertex = graph.GetVertex(0);
  ASSERT_NE(vertex, nullptr) << "GetVertex should return valid pointer";
  ASSERT_EQ(vertex->vertex_id, 0) << "Vertex should have correct ID";
  
  auto* null_vertex = graph.GetVertex(10);
  ASSERT_EQ(null_vertex, nullptr) << "GetVertex should return nullptr for non-existent vertex";
  
  // Test STL-like interface
  ASSERT_FALSE(graph.empty()) << "Graph with vertices should not be empty";
  ASSERT_EQ(graph.size(), 3) << "Graph should have 3 vertices";
}

TEST_F(GraphModificationTest, ConvenienceMethodsDegrees) {
  Graph<TestState *> graph;
  
  // Create a simple directed graph
  // 0 -> 1 -> 2
  // |    |
  // v    v
  // 3    4
  graph.AddEdge(nodes[0], nodes[1], 1.0);
  graph.AddEdge(nodes[0], nodes[3], 2.0);
  graph.AddEdge(nodes[1], nodes[2], 1.5);
  graph.AddEdge(nodes[1], nodes[4], 2.5);
  
  // Test out-degree
  ASSERT_EQ(graph.GetOutDegree(0), 2) << "Vertex 0 should have out-degree 2";
  ASSERT_EQ(graph.GetOutDegree(1), 2) << "Vertex 1 should have out-degree 2";
  ASSERT_EQ(graph.GetOutDegree(2), 0) << "Vertex 2 should have out-degree 0";
  ASSERT_EQ(graph.GetOutDegree(3), 0) << "Vertex 3 should have out-degree 0";
  
  // Test in-degree
  ASSERT_EQ(graph.GetInDegree(0), 0) << "Vertex 0 should have in-degree 0";
  ASSERT_EQ(graph.GetInDegree(1), 1) << "Vertex 1 should have in-degree 1";
  ASSERT_EQ(graph.GetInDegree(2), 1) << "Vertex 2 should have in-degree 1";
  ASSERT_EQ(graph.GetInDegree(3), 1) << "Vertex 3 should have in-degree 1";
  
  // Test total degree
  ASSERT_EQ(graph.GetVertexDegree(0), 2) << "Vertex 0 should have total degree 2";
  ASSERT_EQ(graph.GetVertexDegree(1), 3) << "Vertex 1 should have total degree 3";
  ASSERT_EQ(graph.GetVertexDegree(2), 1) << "Vertex 2 should have total degree 1";
  
  // Test non-existent vertex
  ASSERT_EQ(graph.GetVertexDegree(10), 0) << "Non-existent vertex should have degree 0";
}

TEST_F(GraphModificationTest, ConvenienceMethodsNeighbors) {
  Graph<TestState *> graph;
  
  graph.AddEdge(nodes[0], nodes[1], 1.0);
  graph.AddEdge(nodes[0], nodes[2], 2.0);
  graph.AddEdge(nodes[0], nodes[3], 3.0);
  
  auto neighbors = graph.GetNeighbors(nodes[0]);
  ASSERT_EQ(neighbors.size(), 3) << "Vertex 0 should have 3 neighbors";
  
  // Check that all expected neighbors are present
  std::set<int64_t> neighbor_ids;
  for (auto* neighbor : neighbors) {
    neighbor_ids.insert(neighbor->id_);
  }
  ASSERT_TRUE(neighbor_ids.count(1)) << "Should have neighbor 1";
  ASSERT_TRUE(neighbor_ids.count(2)) << "Should have neighbor 2";
  ASSERT_TRUE(neighbor_ids.count(3)) << "Should have neighbor 3";
  
  auto no_neighbors = graph.GetNeighbors(nodes[1]);
  ASSERT_EQ(no_neighbors.size(), 0) << "Vertex 1 should have no neighbors";
}

TEST_F(GraphModificationTest, ConvenienceMethodsEdgeQueries) {
  Graph<TestState *> graph;
  
  graph.AddEdge(nodes[0], nodes[1], 1.5);
  graph.AddEdge(nodes[1], nodes[2], 2.5);
  
  // Test HasEdge
  ASSERT_TRUE(graph.HasEdge(nodes[0], nodes[1])) << "Should have edge 0->1";
  ASSERT_FALSE(graph.HasEdge(nodes[1], nodes[0])) << "Should not have edge 1->0";
  ASSERT_TRUE(graph.HasEdge(nodes[1], nodes[2])) << "Should have edge 1->2";
  ASSERT_FALSE(graph.HasEdge(nodes[0], nodes[2])) << "Should not have edge 0->2";
  
  // Test GetEdgeWeight
  ASSERT_DOUBLE_EQ(graph.GetEdgeWeight(nodes[0], nodes[1]), 1.5);
  ASSERT_DOUBLE_EQ(graph.GetEdgeWeight(nodes[1], nodes[2]), 2.5);
  ASSERT_THROW(graph.GetEdgeWeight(nodes[1], nodes[0]), ElementNotFoundError);
  
  // Test GetEdgeCount
  ASSERT_EQ(graph.GetEdgeCount(), 2) << "Should have 2 edges";
  graph.AddEdge(nodes[2], nodes[3], 3.5);
  ASSERT_EQ(graph.GetEdgeCount(), 3) << "Should have 3 edges after addition";
}

TEST_F(GraphModificationTest, BatchOperations) {
  Graph<TestState *> graph;
  
  // Test batch vertex addition
  std::vector<TestState*> batch_nodes = {nodes[0], nodes[1], nodes[2], nodes[3]};
  graph.AddVertices(batch_nodes);
  ASSERT_EQ(graph.size(), 4) << "Should have 4 vertices after batch add";
  
  // Test batch edge addition
  std::vector<std::tuple<TestState*, TestState*, double>> edges = {
    std::make_tuple(nodes[0], nodes[1], 1.0),
    std::make_tuple(nodes[1], nodes[2], 2.0),
    std::make_tuple(nodes[2], nodes[3], 3.0)
  };
  graph.AddEdges(edges);
  ASSERT_EQ(graph.GetEdgeCount(), 3) << "Should have 3 edges after batch add";
  
  // Test batch vertex removal
  std::vector<TestState*> to_remove = {nodes[1], nodes[3]};
  graph.RemoveVertices(to_remove);
  ASSERT_EQ(graph.size(), 2) << "Should have 2 vertices after batch remove";
  ASSERT_FALSE(graph.HasVertex(1)) << "Vertex 1 should be removed";
  ASSERT_FALSE(graph.HasVertex(3)) << "Vertex 3 should be removed";
}

TEST_F(GraphModificationTest, StandardizedReturnTypesAddVertex) {
  Graph<TestState *> graph;
  
  // Test AddVertexWithResult - new vertex
  auto result1 = graph.AddVertexWithResult(nodes[0]);
  ASSERT_TRUE(result1.second) << "Should return true for new vertex";
  ASSERT_EQ(result1.first->vertex_id, 0) << "Should return iterator to added vertex";
  ASSERT_EQ(graph.size(), 1) << "Graph should have 1 vertex";
  
  // Test AddVertexWithResult - existing vertex
  auto result2 = graph.AddVertexWithResult(nodes[0]);
  ASSERT_FALSE(result2.second) << "Should return false for existing vertex";
  ASSERT_EQ(result2.first->vertex_id, 0) << "Should return iterator to existing vertex";
  ASSERT_EQ(graph.size(), 1) << "Graph size should remain 1";
  
  // Test different vertex
  auto result3 = graph.AddVertexWithResult(nodes[1]);
  ASSERT_TRUE(result3.second) << "Should return true for new vertex";
  ASSERT_EQ(result3.first->vertex_id, 1) << "Should return iterator to new vertex";
  ASSERT_EQ(graph.size(), 2) << "Graph should have 2 vertices";
}

// As std::map::insert_or_assign: the edge is added or takes the new cost,
// as AddEdge() does, and the result says whether it was new.
TEST_F(GraphModificationTest, AddEdgeWithResultTellsWhetherTheEdgeIsNew) {
  Graph<TestState *> graph;
  graph.AddVertex(nodes[0]);

  EXPECT_TRUE(graph.AddEdgeWithResult(nodes[0], nodes[1], 1.5))
      << "a new edge, whose destination the call adds";
  EXPECT_TRUE(graph.AddEdgeWithResult(nodes[5], nodes[6], 3.0))
      << "a new edge, both of whose vertices the call adds";
  EXPECT_EQ(graph.GetVertexCount(), 4u);
  EXPECT_EQ(graph.GetEdgeCount(), 2u);
  EXPECT_DOUBLE_EQ(graph.GetEdgeWeight(nodes[0], nodes[1]), 1.5);

  EXPECT_FALSE(graph.AddEdgeWithResult(nodes[0], nodes[1], 2.0))
      << "the edge was there";
  EXPECT_EQ(graph.GetEdgeCount(), 2u);
  EXPECT_DOUBLE_EQ(graph.GetEdgeWeight(nodes[0], nodes[1]), 2.0)
      << "an edge that was there takes the new cost";

  EXPECT_TRUE(graph.AddEdgeWithResult(nodes[1], nodes[0], 4.0))
      << "the edge back is another edge";
  EXPECT_NO_THROW(graph.ValidateStructure());
}

// An undirected edge is new when the graph held neither direction.
TEST_F(GraphModificationTest, AddUndirectedEdgeWithResultTellsWhetherTheEdgeIsNew) {
  Graph<TestState *> graph;

  EXPECT_TRUE(graph.AddUndirectedEdgeWithResult(nodes[0], nodes[1], 1.5))
      << "neither direction was there, nor either vertex";
  EXPECT_EQ(graph.GetVertexCount(), 2u);
  EXPECT_EQ(graph.GetEdgeCount(), 2u);
  EXPECT_DOUBLE_EQ(graph.GetEdgeWeight(nodes[0], nodes[1]), 1.5);
  EXPECT_DOUBLE_EQ(graph.GetEdgeWeight(nodes[1], nodes[0]), 1.5);

  EXPECT_FALSE(graph.AddUndirectedEdgeWithResult(nodes[1], nodes[0], 2.5))
      << "both directions were there";
  EXPECT_EQ(graph.GetEdgeCount(), 2u);
  EXPECT_DOUBLE_EQ(graph.GetEdgeWeight(nodes[0], nodes[1]), 2.5);
  EXPECT_DOUBLE_EQ(graph.GetEdgeWeight(nodes[1], nodes[0]), 2.5);

  graph.AddEdge(nodes[2], nodes[3], 7.0);
  EXPECT_FALSE(graph.AddUndirectedEdgeWithResult(nodes[2], nodes[3], 8.0))
      << "one direction was there";
  EXPECT_FALSE(graph.AddUndirectedEdgeWithResult(nodes[3], nodes[2], 9.0))
      << "named from the other end, both were there";
  graph.AddEdge(nodes[5], nodes[4], 7.0);
  EXPECT_FALSE(graph.AddUndirectedEdgeWithResult(nodes[4], nodes[5], 8.0))
      << "the direction back was there";
  EXPECT_DOUBLE_EQ(graph.GetEdgeWeight(nodes[4], nodes[5]), 8.0);
  EXPECT_DOUBLE_EQ(graph.GetEdgeWeight(nodes[5], nodes[4]), 8.0);
  EXPECT_NO_THROW(graph.ValidateStructure());
}

TEST_F(GraphModificationTest, StandardizedReturnTypesRemoveVertex) {
  Graph<TestState *> graph;
  
  // Add some vertices
  graph.AddVertex(nodes[0]);
  graph.AddVertex(nodes[1]);
  graph.AddEdge(nodes[0], nodes[1], 1.0);
  
  // Test RemoveVertexWithResult - existing vertex
  ASSERT_TRUE(graph.RemoveVertexWithResult(0)) << "Should return true for existing vertex";
  ASSERT_EQ(graph.size(), 1) << "Should have 1 vertex after removal";
  ASSERT_FALSE(graph.HasVertex(0)) << "Vertex 0 should be removed";
  
  // Test RemoveVertexWithResult - non-existent vertex
  ASSERT_FALSE(graph.RemoveVertexWithResult(0)) << "Should return false for non-existent vertex";
  ASSERT_FALSE(graph.RemoveVertexWithResult(10)) << "Should return false for non-existent vertex";
  ASSERT_EQ(graph.size(), 1) << "Size should remain unchanged";
  
  // Test RemoveVertexWithResult with state
  ASSERT_TRUE(graph.RemoveVertexWithResult(nodes[1])) << "Should return true for existing vertex by state";
  ASSERT_EQ(graph.size(), 0) << "Graph should be empty";
}

TEST_F(GraphModificationTest, StandardizedCountingMethods) {
  Graph<TestState *> graph;
  
  // Test empty graph
  ASSERT_EQ(graph.GetVertexCount(), 0) << "Empty graph should have 0 vertices";
  ASSERT_EQ(graph.GetEdgeCount(), 0) << "Empty graph should have 0 edges";
  
  // Add vertices and edges
  graph.AddVertex(nodes[0]);
  graph.AddVertex(nodes[1]);
  graph.AddVertex(nodes[2]);
  graph.AddEdge(nodes[0], nodes[1], 1.0);
  graph.AddEdge(nodes[1], nodes[2], 2.0);
  
  // Test counting methods return size_t
  size_t vertex_count = graph.GetVertexCount();
  size_t edge_count = graph.GetEdgeCount();
  
  ASSERT_EQ(vertex_count, 3) << "Should have 3 vertices";
  ASSERT_EQ(edge_count, 2) << "Should have 2 edges";
  
  // Verify type compatibility
  std::vector<TestState*> vertices;
  vertices.reserve(graph.GetVertexCount()); // size_t works with reserve
  ASSERT_GE(vertices.capacity(), vertex_count) << "size_t should work with STL methods";
}

// What a failing step leaves behind is tested in search_allocation_test.cpp
TEST_F(GraphModificationTest, AddUndirectedEdgeAddsOrUpdatesBothDirections) {
  Graph<TestState *> graph;

  // Pre-add vertices for a clean test
  graph.AddVertex(nodes[0]);
  graph.AddVertex(nodes[1]);
  graph.AddVertex(nodes[2]);

  // Test 1: Normal case - both edges should be added
  graph.AddUndirectedEdge(nodes[0], nodes[1], 1.5);
  ASSERT_EQ(graph.GetEdgeCount(), 2) << "Undirected edge should create 2 directed edges";
  ASSERT_TRUE(graph.HasEdge(nodes[0], nodes[1])) << "Forward edge 0->1 should exist";
  ASSERT_TRUE(graph.HasEdge(nodes[1], nodes[0])) << "Reverse edge 1->0 should exist";

  // Test 2: Adding edge between same vertices updates cost in both directions
  graph.AddUndirectedEdge(nodes[0], nodes[1], 2.0);
  ASSERT_EQ(graph.GetEdgeCount(), 2) << "Updating edge should not change count";
  ASSERT_DOUBLE_EQ(graph.GetEdgeWeight(nodes[0], nodes[1]), 2.0) << "Forward edge cost updated";
  ASSERT_DOUBLE_EQ(graph.GetEdgeWeight(nodes[1], nodes[0]), 2.0) << "Reverse edge cost updated";

  // Test 3: Self-loop creates proper undirected edge
  graph.AddUndirectedEdge(nodes[2], nodes[2], 3.0);
  ASSERT_EQ(graph.GetEdgeCount(), 3) << "Self-loop undirected should create 1 edge (both directions same)";
  ASSERT_TRUE(graph.HasEdge(nodes[2], nodes[2])) << "Self-loop edge should exist";

  // Test 4: Verify atomicity - removing one direction doesn't affect other
  graph.RemoveEdge(nodes[0], nodes[1]);
  ASSERT_FALSE(graph.HasEdge(nodes[0], nodes[1])) << "Forward edge should be removed";
  ASSERT_TRUE(graph.HasEdge(nodes[1], nodes[0])) << "Reverse edge should still exist";
}

TEST_F(GraphModificationTest, VertexAccessEdge) {
  Graph<TestState *> graph;

  graph.AddEdge(nodes[0], nodes[1], 1.2);
  graph.AddEdge(nodes[0], nodes[2], 1.5);
  graph.AddEdge(nodes[0], nodes[3], 1.8);
  graph.AddEdge(nodes[0], nodes[3], 2.0);

  std::vector<int64_t> nc = {1, 2, 3};

  auto neighbours = graph.FindVertex(0)->GetNeighbours();
  std::vector<int64_t> nids2;
  for (auto &n : neighbours) nids2.push_back(n->vertex_id);
  ASSERT_TRUE(nids2 == nc)
      << "Graph should have 3 neighbors (checked from vertex pointer)";

  auto nbs = graph.FindVertex(0)->GetNeighbours();
  std::vector<int64_t> nids;
  for (auto &nb : nbs) nids.push_back(nb->vertex_id);
  ASSERT_TRUE(nids.size() == 3) << "Graph should have 3 neighbors";
  ASSERT_TRUE(nids == nc) << "Graph should have 3 neighbors";

  auto edge_cost1 = graph.FindVertex(0)->FindEdge(1)->cost;
  auto edge_cost2 = graph.FindVertex(0)->FindEdge(2)->cost;
  auto edge_cost3 = graph.FindVertex(0)->FindEdge(3)->cost;

  ASSERT_TRUE(edge_cost1 == 1.2) << "Edge cost to vertex 1 should be 1.2";
  ASSERT_TRUE(edge_cost2 == 1.5) << "Edge cost to vertex 2 should be 1.5";
  ASSERT_TRUE(edge_cost3 == 2.0) << "Edge cost to vertex 3 should be 2.0";

  // try to find non-existing edge
  ASSERT_EQ(graph.FindVertex(0)->FindEdge(4), graph.FindVertex(0)->edge_end());
  ASSERT_EQ(graph.FindVertex(0)->FindEdge(nodes[4]),
            graph.FindVertex(0)->edge_end());

  bool check_neighbour = graph.FindVertex(0)->CheckNeighbour(1) &&
                         graph.FindVertex(0)->CheckNeighbour(2) &&
                         graph.FindVertex(0)->CheckNeighbour(3);
  ASSERT_TRUE(check_neighbour) << "Vertex 0 and 1,2,3 should be neighbours";
  ASSERT_FALSE(graph.FindVertex(0)->CheckNeighbour(4));
}

// A state for the argument forms of GetNeighbors
struct Place {
  int64_t id;
};

// Converts to a Place
struct PlaceHandle {
  int64_t number;
  operator Place() const { return Place{number}; }
};

// A state made from a key
struct NamedPlace {
  int64_t id;
  NamedPlace(int64_t place_id) : id(place_id) {}
  NamedPlace(const char* key) : id(key[0] - '0') {}
};

enum PlaceId { kSecondPlace = 2 };

// GetNeighbors takes a state or an id, and with them what converts to
// either: the state is a parameter of the graph's state type, as it was
// through 3.x, and not a type deduced from the argument.
TEST(GetNeighborsArgumentTest, WhatConvertsToAStateOrToAnIdIsTaken) {
  Graph<Place> graph;
  graph.AddEdge(Place{1}, Place{2}, 1.0);
  graph.AddEdge(Place{2}, Place{3}, 1.0);
  graph.AddEdge(Place{2}, Place{4}, 1.0);
  const Place second{2};

  EXPECT_EQ(graph.GetNeighbors(second).size(), 2u);
  EXPECT_EQ(graph.GetNeighbors(2).size(), 2u);
  EXPECT_EQ(graph.GetNeighbors({2}).size(), 2u);
  EXPECT_EQ(graph.GetNeighbors(std::cref(second)).size(), 2u);
  EXPECT_EQ(graph.GetNeighbors(PlaceHandle{2}).size(), 2u);
  EXPECT_EQ(graph.GetNeighbors(kSecondPlace).size(), 2u);

  Graph<NamedPlace> named;
  named.AddEdge(NamedPlace(1), NamedPlace(2), 1.0);
  named.AddEdge(NamedPlace(2), NamedPlace(3), 1.0);
  EXPECT_EQ(named.GetNeighbors("2").size(), 1u);
}

// For a state that is an integer the two forms are one: the integer is the id
TEST(GetNeighborsArgumentTest, AnIntegerStateIsItsId) {
  Graph<int64_t> wide;
  wide.AddEdge(int64_t{1}, int64_t{2}, 1.0);
  EXPECT_EQ(wide.GetNeighbors(1).size(), 1u);
  EXPECT_EQ(wide.GetNeighbors(int64_t{1}).size(), 1u);

  Graph<int> narrow;
  narrow.AddEdge(1, 2, 1.0);
  EXPECT_EQ(narrow.GetNeighbors(1).size(), 1u);
  EXPECT_EQ(narrow.GetNeighbors(kSecondPlace).size(), 0u);
}

// A cost that can be copied and has a deleted move constructor
struct CopiedNotMoved {
  long value;
  CopiedNotMoved() : value(0) {}
  explicit CopiedNotMoved(long v) : value(v) {}
  CopiedNotMoved(const CopiedNotMoved&) = default;
  CopiedNotMoved(CopiedNotMoved&&) = delete;
  CopiedNotMoved& operator=(const CopiedNotMoved&) = default;
};

// A cost whose copy constructor takes a reference that is not const
struct CopiedFromAVariable {
  long value;
  CopiedFromAVariable() : value(0) {}
  explicit CopiedFromAVariable(long v) : value(v) {}
  CopiedFromAVariable(CopiedFromAVariable& other) : value(other.value) {}
  CopiedFromAVariable& operator=(const CopiedFromAVariable&) = default;
};

// A function that takes a cost by value hands it on as the variable it is,
// neither moved nor const, so each kind of cost above is copied. Every
// function of a graph and of a tree that adds an edge is called.
template <typename Cost>
class CostThatIsCopiedOnlyTest : public ::testing::Test {};
using CostsThatAreCopiedOnly =
    ::testing::Types<CopiedNotMoved, CopiedFromAVariable>;
TYPED_TEST_SUITE(CostThatIsCopiedOnlyTest, CostsThatAreCopiedOnly);

TYPED_TEST(CostThatIsCopiedOnlyTest, AnEdgeIsAddedByEveryFunction) {
  using Cost = TypeParam;
  Cost one(1);
  Cost two(2);
  Graph<Place, Cost> graph;
  graph.AddEdge(Place{1}, Place{2}, one);
  graph.AddUndirectedEdge(Place{2}, Place{3}, one);
  EXPECT_TRUE(graph.AddEdgeWithResult(Place{3}, Place{4}, one));
  EXPECT_FALSE(graph.AddEdgeWithResult(Place{3}, Place{4}, two));
  EXPECT_TRUE(graph.AddUndirectedEdgeWithResult(Place{4}, Place{5}, one));
  EXPECT_FALSE(graph.AddUndirectedEdgeWithResult(Place{4}, Place{5}, two));
  EXPECT_EQ(graph.GetEdgeCount(), 6u);
  EXPECT_EQ(graph.FindVertex(Place{3})->FindEdge(Place{4})->cost.value, 2);
  EXPECT_EQ(graph.FindVertex(Place{5})->FindEdge(Place{4})->cost.value, 2);
  Graph<Place, Cost> graph_copy(graph);
  EXPECT_EQ(graph_copy.GetEdgeCount(), 6u);
  EXPECT_EQ(graph_copy.FindVertex(Place{5})->FindEdge(Place{4})->cost.value, 2);

  Tree<Place, Cost> tree;
  tree.AddRoot(Place{1});
  tree.AddEdge(Place{1}, Place{2}, one);
  tree.AddUndirectedEdge(Place{2}, Place{3}, one);
  // Both vertices are in the tree: the edge between them takes the new cost
  EXPECT_TRUE(tree.AddEdgeWithResult(Place{2}, Place{3}, two));
  EXPECT_TRUE(tree.AddUndirectedEdgeWithResult(Place{1}, Place{2}, two));
  EXPECT_FALSE(tree.AddEdgeWithResult(Place{3}, Place{1}, one));
  EXPECT_FALSE(tree.AddUndirectedEdgeWithResult(Place{3}, Place{1}, one));
  EXPECT_EQ(tree.GetEdgeCount(), 2u);
  EXPECT_EQ(tree.FindVertex(Place{1})->FindEdge(Place{2})->cost.value, 2);
  EXPECT_EQ(tree.FindVertex(Place{2})->FindEdge(Place{3})->cost.value, 2);
  Tree<Place, Cost> tree_copy(tree);
  EXPECT_EQ(tree_copy.GetEdgeCount(), 2u);
  EXPECT_EQ(tree_copy.FindVertex(Place{2})->FindEdge(Place{3})->cost.value, 2);
}

TEST(AddEdgesTest, AnEdgeThatIsThereGetsTheNewCost) {
  Graph<Place> graph;
  graph.AddEdge(Place{1}, Place{2}, 1.0);
  graph.AddEdges({std::make_tuple(Place{1}, Place{2}, 7.0)});
  EXPECT_EQ(graph.GetEdgeCount(), 1u);
  EXPECT_EQ(graph.GetEdgeWeight(Place{1}, Place{2}), 7.0);
}

// AddEdges() reads its edges from tuples that are const, which the cost
// copied from a variable cannot be copied from
TEST(CostWithADeletedMoveConstructorTest, EdgesAreAddedFromAList) {
  using EdgeList = std::vector<std::tuple<Place, Place, CopiedNotMoved>>;
  const CopiedNotMoved one(1);
  EdgeList edges;
  edges.reserve(2);
  edges.emplace_back(Place{1}, Place{2}, one);
  edges.emplace_back(Place{2}, Place{3}, one);

  Graph<Place, CopiedNotMoved> graph;
  graph.AddEdges(edges);
  EXPECT_EQ(graph.GetEdgeCount(), 2u);

  Tree<Place, CopiedNotMoved> tree;
  tree.AddEdges(edges);
  EXPECT_EQ(tree.GetEdgeCount(), 2u);
}

// A class may hold a graph and a tree before the cost type is complete:
// neither reads the cost type where the class is named. A context keeps its
// costs in a std::unordered_map, which has to allow that: the one of GCC 13
// does, and the one of GCC 11 does not.
#if defined(_GLIBCXX_RELEASE) && _GLIBCXX_RELEASE >= 13
#define MAP_TAKES_AN_INCOMPLETE_TYPE
#endif
struct Road;
struct RoadMap {
  Graph<Place, Road> graph;
  Tree<Place, Road> tree;
#ifdef MAP_TAKES_AN_INCOMPLETE_TYPE
  SearchContext<Place, Road> context;
#endif
  int64_t Roads() const;
};
struct Road {
  double length;
  // A cost may name a type of its own graph
  Graph<Place, Road>::const_vertex_iterator surveyed_from;
};
int64_t RoadMap::Roads() const {
  return static_cast<int64_t>(graph.GetEdgeCount() + tree.GetEdgeCount());
}

TEST(CostThatIsIncompleteTest, AClassHoldsAGraphOfIt) {
  RoadMap map;
  map.graph.AddEdge(Place{1}, Place{2}, Road{1.5, {}});
  EXPECT_TRUE(map.graph.AddEdgeWithResult(Place{2}, Place{3}, Road{2.5, {}}));
  EXPECT_TRUE(
      map.graph.AddUndirectedEdgeWithResult(Place{3}, Place{4}, Road{1.0, {}}));
  map.tree.AddEdge(Place{1}, Place{2}, Road{1.5, {}});
  EXPECT_EQ(map.Roads(), 5);
  EXPECT_EQ(map.graph.GetEdgeWeight(Place{2}, Place{3}).length, 2.5);
#ifdef MAP_TAKES_AN_INCOMPLETE_TYPE
  EXPECT_EQ(map.context.Size(), 0u);
#endif
}

// A cost and a state that count the copies made of them, and can be moved
// without one
template <typename Tag>
struct Counted {
  static int copies;
  int64_t id;
  Counted() : id(0) {}
  explicit Counted(int64_t v) : id(v) {}
  Counted(const Counted& other) : id(other.id) { ++copies; }
  Counted(Counted&& other) noexcept : id(other.id) {}
  Counted& operator=(const Counted& other) {
    id = other.id;
    ++copies;
    return *this;
  }
  Counted& operator=(Counted&& other) noexcept {
    id = other.id;
    return *this;
  }
};
template <typename Tag>
int Counted<Tag>::copies = 0;
using CountedCost = Counted<struct CostTag>;
using CountedState = Counted<struct StateTag>;

// An indexer that reads a state where it is, so it copies none
struct IdOfCountedState {
  int64_t operator()(const CountedState& state) const { return state.id; }
};

// A function that says whether the edge was new hands its cost on to the
// code that adds the edge, and makes no copy of its own
TEST(CostThatCanBeMovedTest, AFunctionThatHandsACostOnMakesNoCopyOfItsOwn) {
  Graph<Place, CountedCost> plain;
  CountedCost::copies = 0;
  plain.AddEdge(Place{1}, Place{2}, CountedCost(1));
  const int copies_of_add_edge = CountedCost::copies;
  CountedCost::copies = 0;
  plain.AddUndirectedEdge(Place{2}, Place{3}, CountedCost(1));
  const int copies_of_both_ways = CountedCost::copies;

  Graph<Place, CountedCost> graph;
  CountedCost::copies = 0;
  EXPECT_TRUE(graph.AddEdgeWithResult(Place{1}, Place{2}, CountedCost(1)));
  EXPECT_EQ(CountedCost::copies, copies_of_add_edge);
  CountedCost::copies = 0;
  EXPECT_TRUE(
      graph.AddUndirectedEdgeWithResult(Place{2}, Place{3}, CountedCost(1)));
  EXPECT_EQ(CountedCost::copies, copies_of_both_ways);

  Tree<Place, CountedCost> tree;
  tree.AddRoot(Place{1});
  CountedCost::copies = 0;
  tree.AddEdge(Place{1}, Place{2}, CountedCost(1));
  EXPECT_EQ(CountedCost::copies, copies_of_add_edge);

  // On an edge that exists, where the tree's function takes a new cost
  CountedCost::copies = 0;
  tree.AddEdge(Place{1}, Place{2}, CountedCost(2));
  const int copies_of_a_new_cost = CountedCost::copies;
  CountedCost::copies = 0;
  EXPECT_TRUE(tree.AddEdgeWithResult(Place{1}, Place{2}, CountedCost(3)));
  EXPECT_EQ(CountedCost::copies, copies_of_a_new_cost);
}

namespace {

// A cost whose copy assignment throws once a set number of them were made
struct CostWhoseAssignmentThrows {
  static int assignments_left;  // the one after them throws; -1 for none
  int value;
  CostWhoseAssignmentThrows() : value(0) {}
  explicit CostWhoseAssignmentThrows(int v) : value(v) {}
  CostWhoseAssignmentThrows(const CostWhoseAssignmentThrows&) = default;
  CostWhoseAssignmentThrows& operator=(const CostWhoseAssignmentThrows& other) {
    if (assignments_left == 0) throw std::runtime_error("no assignment");
    if (assignments_left > 0) --assignments_left;
    value = other.value;
    return *this;
  }
};
int CostWhoseAssignmentThrows::assignments_left = -1;

struct TaggedPlace {
  int64_t id;
  int tag;
};

}  // namespace

// AddUndirectedEdge() adds the direction that is missing before it gives
// the other its new cost. If that assignment throws, the added direction is
// taken out again.
TEST(CostWhoseAssignmentThrowsTest, AnUndirectedEdgeTakesOutTheDirectionItAdded) {
  Graph<Place, CostWhoseAssignmentThrows> graph;
  graph.AddEdge(Place{1}, Place{2}, CostWhoseAssignmentThrows(5));

  CostWhoseAssignmentThrows::assignments_left = 0;
  EXPECT_THROW(graph.AddUndirectedEdge(Place{1}, Place{2},
                                       CostWhoseAssignmentThrows(7)),
               std::runtime_error);
  CostWhoseAssignmentThrows::assignments_left = -1;

  EXPECT_EQ(graph.GetEdgeCount(), 1u);
  EXPECT_EQ(graph.FindVertex(2)->FindEdge(1), graph.FindVertex(2)->edge_end());
  ASSERT_NE(graph.FindVertex(1)->FindEdge(2), graph.FindVertex(1)->edge_end());
  EXPECT_EQ(graph.FindVertex(1)->FindEdge(2)->cost.value, 5);
}

// Both directions are there, so none was added and none is taken out
TEST(CostWhoseAssignmentThrowsTest, AnUndirectedEdgeThatIsThereStays) {
  for (int copies = 0; copies < 2; ++copies) {
    Graph<Place, CostWhoseAssignmentThrows> graph;
    graph.AddUndirectedEdge(Place{1}, Place{2}, CostWhoseAssignmentThrows(5));

    CostWhoseAssignmentThrows::assignments_left = copies;
    EXPECT_THROW(graph.AddUndirectedEdge(Place{1}, Place{2},
                                         CostWhoseAssignmentThrows(7)),
                 std::runtime_error);
    CostWhoseAssignmentThrows::assignments_left = -1;

    EXPECT_EQ(graph.GetEdgeCount(), 2u) << "after " << copies;
    EXPECT_TRUE(graph.HasEdge(Place{1}, Place{2})) << "after " << copies;
    EXPECT_TRUE(graph.HasEdge(Place{2}, Place{1})) << "after " << copies;
    // The first direction is handled first
    EXPECT_EQ(graph.GetVertex(1)->FindEdge(2)->cost.value, copies ? 7 : 5);
    EXPECT_EQ(graph.GetVertex(2)->FindEdge(1)->cost.value, 5);
  }
}

TEST(GraphAssignmentTest, AnEmptyGraphAssignedEmptiesTheTarget) {
  const Graph<Place> empty;
  Graph<Place> graph;
  graph.AddEdge(Place{1}, Place{2}, 1.0);
  graph = empty;
  EXPECT_EQ(graph.GetVertexCount(), 0u);
  EXPECT_EQ(graph.GetEdgeCount(), 0u);
}

// The vertex that is there keeps its state, whatever the call that names it
TEST(VertexStateTest, AStateThatIsThereIsNotReplaced) {
  Graph<TaggedPlace> graph;
  graph.AddVertex(TaggedPlace{1, 10});
  graph.AddVertex(TaggedPlace{1, 11});
  graph.AddEdge(TaggedPlace{1, 12}, TaggedPlace{2, 20}, 1.0);
  graph.AddUndirectedEdge(TaggedPlace{2, 21}, TaggedPlace{1, 13}, 1.0);
  EXPECT_EQ(graph.GetVertex(1)->state.tag, 10);
  EXPECT_EQ(graph.GetVertex(2)->state.tag, 20);
}

// A search takes the edges of a vertex in the order they were added
TEST(EdgeOrderTest, ANewCostLeavesAnEdgeInItsPlace) {
  Graph<Place> graph;
  for (int64_t to : {2, 3, 4}) graph.AddEdge(Place{1}, Place{to}, 1.0);
  graph.AddEdge(Place{1}, Place{2}, 5.0);
  std::vector<int64_t> order;
  for (const auto& edge : graph.GetVertex(1)->edges_to) {
    order.push_back(edge.dst->vertex_id);
  }
  EXPECT_EQ(order, (std::vector<int64_t>{2, 3, 4}));
}

// Neither smaller nor larger than the cost before it, and still the new cost
TEST(EdgeCostTest, ACostThatIsNotOrderedIsSet) {
  Graph<Place> graph;
  graph.AddEdge(Place{1}, Place{2}, 1.0);
  graph.FindVertex(1)->FindEdge(2)->SetCost(
      std::numeric_limits<double>::quiet_NaN());
  EXPECT_TRUE(std::isnan(graph.GetEdgeWeight(Place{1}, Place{2})));
}

// A state given as a temporary is copied once, into the vertex the call
// adds, and not at all where the vertex is there. The library copies a
// state besides only for an indexer that takes it by value, and this one
// does not.
TEST(StateThatCanBeMovedTest, AStateGivenAsATemporaryIsCopiedIntoItsVertexOnly) {
  using CountedGraph = Graph<CountedState, double, IdOfCountedState>;
  using CountedTree = Tree<CountedState, double, IdOfCountedState>;
  CountedGraph graph;
  const auto copies_of = [](const std::function<void()>& call) {
    CountedState::copies = 0;
    call();
    return CountedState::copies;
  };

  EXPECT_EQ(copies_of([&] { graph.AddVertex(CountedState(1)); }), 1);
  EXPECT_EQ(copies_of([&] { graph.AddVertex(CountedState(1)); }), 0);
  EXPECT_EQ(
      copies_of([&] { graph.AddEdge(CountedState(1), CountedState(2), 1.0); }),
      1);
  EXPECT_EQ(
      copies_of([&] { graph.AddEdge(CountedState(3), CountedState(3), 1.0); }),
      1);
  EXPECT_EQ(
      copies_of([&] { graph.AddEdge(CountedState(1), CountedState(2), 2.0); }),
      0);
  EXPECT_EQ(copies_of([&] {
              graph.AddUndirectedEdge(CountedState(4), CountedState(5), 1.0);
            }),
            2);
  EXPECT_EQ(copies_of([&] {
              graph.AddUndirectedEdge(CountedState(1), CountedState(2), 2.0);
            }),
            0);
  EXPECT_EQ(copies_of([&] {
              graph.AddEdgeWithResult(CountedState(6), CountedState(7), 1.0);
            }),
            2);
  EXPECT_EQ(copies_of([&] {
              graph.AddUndirectedEdgeWithResult(CountedState(8),
                                                CountedState(9), 1.0);
            }),
            2);
  EXPECT_EQ(graph.GetVertexCount(), 9u);
  EXPECT_EQ(graph.GetEdgeCount(), 8u);

  CountedTree tree;
  EXPECT_EQ(copies_of([&] { tree.AddRoot(CountedState(1)); }), 1);
  EXPECT_EQ(
      copies_of([&] { tree.AddEdge(CountedState(1), CountedState(2), 1.0); }),
      1);
  EXPECT_EQ(copies_of([&] {
              tree.AddUndirectedEdge(CountedState(2), CountedState(3), 1.0);
            }),
            1);
  // AddEdgeWithResult() first looks both vertices up with FindVertex(),
  // which takes a state by value: one copy of each, and none after that
  EXPECT_EQ(copies_of([&] {
              tree.AddEdgeWithResult(CountedState(1), CountedState(2), 2.0);
            }),
            2);
  EXPECT_EQ(tree.GetVertexCount(), 3u);
}

// A state whose indexer counts its calls
struct IdThatIsCounted {
  static int calls;
  int64_t operator()(const CountedState& state) const {
    ++calls;
    return state.id;
  }
};
int IdThatIsCounted::calls = 0;

// A copy takes the ids from the vertices of the original, and a state for
// each vertex: an edge costs neither a state nor a call of the indexer
TEST(CopiedGraphTest, AnEdgeCopiesNoStateAndNoIdIsAskedFor) {
  using CountedGraph = Graph<CountedState, double, IdThatIsCounted>;
  CountedGraph graph;
  for (int64_t id = 0; id < 5; ++id) graph.AddVertex(CountedState(id));
  CountedState::copies = 0;
  { const CountedGraph without_edges(graph); }
  const int for_the_vertices = CountedState::copies;
  ASSERT_GE(for_the_vertices, 5);

  for (int64_t from = 0; from < 5; ++from) {
    for (int64_t to = 0; to < 5; ++to) {
      graph.AddEdge(CountedState(from), CountedState(to), 1.0);
    }
  }
  CountedState::copies = 0;
  IdThatIsCounted::calls = 0;
  const CountedGraph copy(graph);
  EXPECT_EQ(CountedState::copies, for_the_vertices);
  EXPECT_EQ(IdThatIsCounted::calls, 0);
  EXPECT_EQ(copy.GetVertexCount(), 5u);
  EXPECT_EQ(copy.GetEdgeCount(), 25u);
}

}  // namespace

namespace {

// A graph that tells the size of its vertex table
struct GraphWithBuckets : Graph<Place> {
  std::size_t Buckets() const { return vertex_map_.bucket_count(); }
};

}  // namespace

TEST(ReservedGraphTest, ABatchKeepsTheTableThatWasReserved) {
  GraphWithBuckets graph;
  graph.reserve(10000);
  const std::size_t reserved = graph.Buckets();
  ASSERT_GE(reserved, 10000u);

  graph.AddVertices({Place{0}, Place{1}, Place{2}});
  EXPECT_EQ(graph.Buckets(), reserved);
  graph.AddEdges({std::make_tuple(Place{2}, Place{3}, 1.0)});
  EXPECT_EQ(graph.Buckets(), reserved);
  EXPECT_EQ(graph.GetVertexCount(), 4u);
}

// The same for a graph that holds a vertex. With libstdc++, a table of 2000
// vertices that grew step by step ends with another size.
TEST(ReservedGraphTest, ABatchMakesRoomInAGraphThatIsNotEmpty) {
  std::vector<Place> places;
  for (int64_t id = 1; id < 2000; ++id) places.push_back(Place{id});
  GraphWithBuckets grown;
  grown.AddVertex(Place{0});
  grown.AddVertices(places);

  GraphWithBuckets reserved;
  reserved.AddVertex(Place{0});
  reserved.reserve(places.size() + 1);
  EXPECT_EQ(grown.Buckets(), reserved.Buckets());
}

TEST(ReservedGraphTest, ManySmallBatchesDoNotRehashEachTime) {
  GraphWithBuckets graph;
  int rehashes = 0;
  for (int64_t id = 0; id < 5000; ++id) {
    const std::size_t before = graph.Buckets();
    graph.AddVertices({Place{id}});
    if (graph.Buckets() != before) ++rehashes;
  }
  // The table doubles, so about the logarithm of the count
  EXPECT_LE(rehashes, 20);
}

TEST(ReservedGraphTest, ABatchMakesRoomForAllOfItAtOnce) {
  // With libstdc++, a table of 2000 vertices that grew from nothing, or from
  // room for half of them, ends with another size
  GraphWithBuckets reserved;
  reserved.reserve(2000);

  GraphWithBuckets by_vertices;
  std::vector<Place> places;
  for (int64_t id = 0; id < 2000; ++id) places.push_back(Place{id});
  by_vertices.AddVertices(places);
  EXPECT_EQ(by_vertices.Buckets(), reserved.Buckets());

  // 1000 edges that share no vertex
  GraphWithBuckets by_edges;
  std::vector<std::tuple<Place, Place, double>> edges;
  for (int64_t id = 0; id < 2000; id += 2) {
    edges.push_back(std::make_tuple(Place{id}, Place{id + 1}, 1.0));
  }
  by_edges.AddEdges(edges);
  EXPECT_EQ(by_edges.GetVertexCount(), 2000u);
  EXPECT_EQ(by_edges.Buckets(), reserved.Buckets());

  // A copy, of a graph whose own table grew from nothing
  GraphWithBuckets grown;
  for (const Place& place : places) grown.AddVertex(place);
  ASSERT_NE(grown.Buckets(), reserved.Buckets());
  const GraphWithBuckets copy(grown);
  EXPECT_EQ(copy.GetVertexCount(), 2000u);
  EXPECT_EQ(copy.Buckets(), reserved.Buckets());
}

// A batch passes over what it need not do, and goes on
TEST(GraphBatchTest, ABatchGoesOnAfterAStateThatIsThereOrAbsent) {
  Graph<Place> graph;
  graph.AddVertex(Place{1});
  graph.AddVertices({Place{0}, Place{1}, Place{2}});
  EXPECT_EQ(graph.GetVertexCount(), 3u);
  EXPECT_TRUE(graph.HasVertex(2));

  graph.RemoveVertices({Place{0}, Place{7}, Place{2}});
  EXPECT_EQ(graph.GetVertexCount(), 1u);
  EXPECT_FALSE(graph.HasVertex(2));
}

namespace {
// Has no id for a state of id 99
struct IdOfAllButOne {
  int64_t operator()(const TaggedPlace& place) const {
    if (place.id == 99) throw std::runtime_error("no id");
    return place.id;
  }
};
}  // namespace

// The elements before the one that failed stay, and none after it was tried
TEST(GraphBatchTest, ABatchThatFailsKeepsWhatCameBefore) {
  using GraphType = Graph<TaggedPlace, double, IdOfAllButOne>;
  using Road = std::tuple<TaggedPlace, TaggedPlace, double>;
  const TaggedPlace no_id{99, 0};

  GraphType by_vertices;
  EXPECT_THROW(by_vertices.AddVertices({TaggedPlace{1, 0}, TaggedPlace{2, 0},
                                        no_id, TaggedPlace{3, 0}}),
               std::runtime_error);
  EXPECT_EQ(by_vertices.GetVertexCount(), 2u);
  EXPECT_TRUE(by_vertices.HasVertex(1));
  EXPECT_TRUE(by_vertices.HasVertex(2));

  GraphType by_edges;
  EXPECT_THROW(
      by_edges.AddEdges({Road(TaggedPlace{1, 0}, TaggedPlace{2, 0}, 1.0),
                         Road(TaggedPlace{1, 0}, no_id, 1.0),
                         Road(TaggedPlace{3, 0}, TaggedPlace{4, 0}, 1.0)}),
      std::runtime_error);
  EXPECT_EQ(by_edges.GetVertexCount(), 2u);
  EXPECT_EQ(by_edges.GetEdgeCount(), 1u);
  EXPECT_TRUE(by_edges.HasEdge(TaggedPlace{1, 0}, TaggedPlace{2, 0}));

  GraphType removed;
  removed.AddVertices(
      {TaggedPlace{1, 0}, TaggedPlace{2, 0}, TaggedPlace{3, 0}});
  EXPECT_THROW(
      removed.RemoveVertices({TaggedPlace{1, 0}, no_id, TaggedPlace{3, 0}}),
      std::runtime_error);
  EXPECT_EQ(removed.GetVertexCount(), 2u);
  EXPECT_FALSE(removed.HasVertex(1));
}

// Of two states with one id the first stays, of two costs the last
TEST(GraphBatchTest, ABatchIsAddedFromTheFirstElementToTheLast) {
  Graph<TaggedPlace> graph;
  graph.AddVertices({TaggedPlace{1, 10}, TaggedPlace{1, 20}});
  EXPECT_EQ(graph.GetVertex(1)->state.tag, 10);

  using Road = std::tuple<TaggedPlace, TaggedPlace, double>;
  graph.AddEdges({Road(TaggedPlace{1, 0}, TaggedPlace{2, 0}, 1.0),
                  Road(TaggedPlace{1, 0}, TaggedPlace{3, 0}, 1.0),
                  Road(TaggedPlace{1, 0}, TaggedPlace{2, 0}, 7.0)});
  EXPECT_EQ(graph.GetEdgeWeight(TaggedPlace{1, 0}, TaggedPlace{2, 0}), 7.0);
  ASSERT_EQ(graph.GetVertex(1)->edges_to.size(), 2u);
  EXPECT_EQ(graph.GetVertex(1)->edges_to.front().dst->vertex_id, 2);
}

// Whether an edge is there does not depend on its cost
TEST(EdgeCostTest, AnEdgeOfNoCostIsAnEdge) {
  Graph<Place> graph;
  graph.AddEdge(Place{1}, Place{2}, 0.0);
  EXPECT_TRUE(graph.HasEdge(Place{1}, Place{2}));
  EXPECT_EQ(graph.GetEdgeWeight(Place{1}, Place{2}), 0.0);
  Tree<Place> tree;
  tree.AddEdge(Place{1}, Place{2}, 0.0);
  EXPECT_TRUE(tree.HasEdge(Place{1}, Place{2}));
}

// A neighbour with an edge back is one all the same, by state and by id
TEST(GetNeighborsArgumentTest, ANeighbourMayLeadBack) {
  Graph<Place> graph;
  graph.AddUndirectedEdge(Place{1}, Place{2}, 1.0);
  graph.AddEdge(Place{1}, Place{3}, 1.0);
  EXPECT_EQ(graph.GetNeighbors(Place{1}).size(), 2u);
  EXPECT_EQ(graph.GetNeighbors(int64_t{1}).size(), 2u);
}

TEST(GraphDegreeTest, AnEdgeToItselfCountsOnceInEachDirection) {
  Graph<Place> graph;
  graph.AddEdge(Place{1}, Place{1}, 1.0);
  EXPECT_EQ(graph.GetInDegree(1), 1u);
  EXPECT_EQ(graph.GetOutDegree(1), 1u);
  EXPECT_EQ(graph.GetVertexDegree(1), 2u);
}

TEST(GraphAssignmentTest, AGraphAssignedToItselfKeepsItsVertices) {
  Graph<Place> graph;
  graph.AddEdge(Place{1}, Place{2}, 1.0);
  const auto* vertex = graph.GetVertex(1);
  const Graph<Place>& same = graph;
  graph = same;
  EXPECT_EQ(graph.GetVertex(1), vertex);
  EXPECT_NO_THROW(graph.ValidateStructure());
}

TEST(GraphAddWithResultTest, AVertexThatIsThereKeepsItsState) {
  struct Tagged {
    int64_t id;
    int tag;
  };
  Graph<Tagged> graph;
  EXPECT_TRUE(graph.AddVertexWithResult(Tagged{1, 7}).second);
  const auto again = graph.AddVertexWithResult(Tagged{1, 8});
  EXPECT_FALSE(again.second);
  EXPECT_EQ(again.first->state.tag, 7);
}

// The weight is taken by value. By reference, a program built as C++11 or
// C++14 that passes a static constexpr member of a class would need a
// definition of that member outside the class, or not link.
TEST(ValidateEdgeWeightTest, TheWeightIsTakenByValue) {
  void (Graph<Place>::*check)(double) const = &Graph<Place>::ValidateEdgeWeight;
  const Graph<Place> graph;
  EXPECT_NO_THROW((graph.*check)(0.5));
  EXPECT_THROW((graph.*check)(-0.5), InvalidArgumentError);
}

TEST(ManyVerticesTest, AddVertexWithResultNamesTheVertexThatIsThere) {
  Graph<Place> graph;
  for (int id = 0; id < 5; ++id) graph.AddVertex(Place{id});
  for (int id = 0; id < 5; ++id) {
    const auto result = graph.AddVertexWithResult(Place{id});
    EXPECT_FALSE(result.second);
    EXPECT_EQ(result.first->vertex_id, id);
  }
}

TEST(OneVertexTest, TheConstRangeHoldsIt) {
  Graph<Place> graph;
  graph.AddVertex(Place{4});
  ASSERT_NE(graph.vertex_cbegin(), graph.vertex_cend());
  EXPECT_EQ(graph.vertex_cbegin()->vertex_id, 4);
}

TEST(SelfLoopTest, AddEdgesAddsIt) {
  Graph<Place> graph;
  graph.AddEdges({std::make_tuple(Place{1}, Place{1}, 2.0),
                  std::make_tuple(Place{1}, Place{2}, 3.0)});
  EXPECT_EQ(graph.GetEdgeCount(), 2u);
  EXPECT_TRUE(graph.HasEdge(Place{1}, Place{1}));
}

// The ids are spread, so that some share a bucket of the hash table: a vertex
// that is alone in its bucket can be the first of the graph as well
TEST(AddVertexWithResultTest, TheIteratorNamesTheNewVertex) {
  Graph<Place> graph;
  int vertices_that_are_not_the_first = 0;
  for (int64_t step = 0; step < 300; ++step) {
    const int64_t id = step * step * 7919;
    const auto added = graph.AddVertexWithResult(Place{id});
    EXPECT_TRUE(added.second);
    ASSERT_NE(added.first, graph.vertex_end());
    EXPECT_EQ(added.first->vertex_id, id);
    if (added.first != graph.vertex_begin()) ++vertices_that_are_not_the_first;
  }
  EXPECT_GT(vertices_that_are_not_the_first, 0) << "the test shows nothing";
}

// A key of an unordered container keeps its hash while the graph changes
TEST(VertexIteratorHashTest, AnEdgeChangesNoHash) {
  Graph<Place> graph;
  const auto vertex = graph.AddVertex(Place{1});
  const Graph<Place>::vertex_iterator::Hash hash;
  const std::size_t before = hash(vertex);
  graph.AddEdge(Place{1}, Place{2}, 1.0);
  graph.AddEdge(Place{2}, Place{1}, 1.0);
  EXPECT_EQ(hash(vertex), before);
}

namespace {

// A vertex that is not in the graph has no edge, so nothing searches the
// edges of the source for one: at a vertex with many edges that search would
// make the building of a tree quadratic. The list of vertex 1 holds an edge to
// a vertex of the same id outside the graph, which such a search would find.
template <typename G>
struct WithAnEdgeOutOfTheGraph {
  WithAnEdgeOutOfTheGraph() : outside(Place{7}, 7) {
    graph.AddEdge(Place{1}, Place{2}, 1.0);
    typename G::Vertex* source = graph.GetVertex(1);
    source->edges_to.emplace_back(source, &outside, 5.0);
  }
  typename G::Vertex outside;
  G graph;
};

template <typename G>
class AbsentDestinationTest : public ::testing::Test {};
using GraphAndTree = ::testing::Types<Graph<Place>, Tree<Place>>;

}  // namespace

TYPED_TEST_SUITE(AbsentDestinationTest, GraphAndTree);

TYPED_TEST(AbsentDestinationTest, AddEdgeDoesNotSearchTheEdgesOfTheSource) {
  WithAnEdgeOutOfTheGraph<TypeParam> held;
  held.graph.AddEdge(Place{1}, Place{7}, 2.0);
  EXPECT_TRUE(held.graph.HasVertex(7));
  EXPECT_EQ(held.graph.GetVertex(1)->edges_to.size(), 3u);
}

TYPED_TEST(AbsentDestinationTest, RemoveEdgeDoesNotSearchTheEdgesOfTheSource) {
  WithAnEdgeOutOfTheGraph<TypeParam> held;
  EXPECT_FALSE(held.graph.RemoveEdge(Place{1}, Place{7}));
  EXPECT_EQ(held.graph.GetVertex(1)->edges_to.size(), 2u);
}

TEST(AbsentDestinationTest, NeitherDoTheUndirectedForms) {
  WithAnEdgeOutOfTheGraph<Graph<Place>> held;
  EXPECT_EQ(held.graph.RemoveUndirectedEdge(Place{1}, Place{7}), 0u);
  EXPECT_EQ(held.graph.GetVertex(1)->edges_to.size(), 2u);
  held.graph.AddUndirectedEdge(Place{1}, Place{7}, 2.0);
  EXPECT_TRUE(held.graph.HasVertex(7));
  EXPECT_TRUE(held.graph.HasEdge(Place{7}, Place{1}));
}

// The second edge of the pair is added when both vertices are in the graph,
// and is not looked for again
TEST(AbsentDestinationTest, NorDoesAnUndirectedEdgeFromTheNewVertex) {
  WithAnEdgeOutOfTheGraph<Graph<Place>> held;
  held.graph.AddUndirectedEdge(Place{7}, Place{1}, 2.0);
  EXPECT_EQ(held.graph.GetVertex(1)->edges_to.size(), 3u);
  EXPECT_TRUE(held.graph.HasEdge(Place{7}, Place{1}));
}
