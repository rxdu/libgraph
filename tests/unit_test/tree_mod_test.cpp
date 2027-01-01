/*
 * tree_mod_test.cpp
 *
 * Created on: Mar 14, 2018 15:37
 * Description: adding and removing the root, vertices, edges and subtrees of a
 * Tree.
 *
 * Copyright (c) 2018 Ruixiang Du (rdu)
 */

#include <cstddef>
#include <functional>
#include <tuple>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "graph/tree.hpp"

using namespace xmotion;

namespace {

struct TestState {
  TestState(uint64_t id) : id_(id){};

  int64_t id_;
};

struct TreeModificationTest : testing::Test {
  TreeModificationTest() {
    for (int i = 0; i < 9; i++) nodes.push_back(new TestState(i));
    nodes.push_back(new TestState(9));
  }

  virtual ~TreeModificationTest() {
    for (auto &nd : nodes) delete nd;
  }

  std::vector<TestState *> nodes;
};

TEST_F(TreeModificationTest, RootVertexMod) {
  // create a tree
  Tree<TestState *> tree;

  ASSERT_EQ(tree.GetVertexCount(), 0u) << "Tree should have no vertex now";
  ASSERT_EQ(tree.GetRootVertex(), tree.vertex_end())
      << "Root vertex should not exist";

  tree.AddRoot(nodes[0]);
  ASSERT_EQ(tree.GetRootVertex()->GetVertexID(), 0)
      << "Root vertex should have id 0";

  tree.ClearAll();
  ASSERT_EQ(tree.GetRootVertex(), tree.vertex_end())
      << "Root vertex should not exist after ClearAll 1";

  tree.AddEdge(nodes[1], nodes[2], 1.5);
  ASSERT_EQ(tree.GetRootVertex()->GetVertexID(), 1)
      << "Root vertex should have id 1";

  tree.ClearAll();
  ASSERT_EQ(tree.GetRootVertex(), tree.vertex_end())
      << "Root vertex should not exist after ClearAll 2";

  tree.AddEdge(nodes[3], nodes[1], 1.5);
  ASSERT_EQ(tree.GetRootVertex()->GetVertexID(), 3)
      << "Root vertex should have id 3";
}

TEST_F(TreeModificationTest, VertexMod) {
  // create a tree
  Tree<TestState *> tree;

  ASSERT_EQ(tree.GetVertexCount(), 0u) << "Tree should have no vertex now";

  tree.AddRoot(nodes[0]);
  ASSERT_TRUE(tree.AddRoot(nodes[1]) == tree.vertex_end())
      << "A tree with a root took a second one";

  ASSERT_EQ(tree.GetVertexCount(), 1u)
      << "Failed to add vertices to pointer-type tree ";
  ASSERT_EQ(tree.GetRootVertex()->vertex_id, 0)
      << "The second AddRoot changed the root";

  tree.AddEdge(nodes[0], nodes[1], 1.5);
  ASSERT_EQ(tree.FindVertex(0)->vertex_id, 0)
      << "Failed to find added vertex by associated state ID from pointer-type "
         "tree ";
  ASSERT_EQ(tree.FindVertex(nodes[1])->vertex_id, 1)
      << "Failed to find added vertex by associated state from pointer-type "
         "tree ";

  tree.RemoveVertex(1);

  ASSERT_EQ(tree.GetVertexCount(), 1u)
      << "Failed to remove vertex by associated state ID from pointer-type "
         "tree ";
  ASSERT_TRUE(tree.FindVertex(1) == tree.vertex_end())
      << "Failed to remove vertex by associated state ID from pointer-type "
         "tree ";
  ASSERT_EQ(tree.FindVertex(0)->vertex_id, 0)
      << "Removed wrong vertex by associated state ID from pointer-type tree ";

  tree.RemoveVertex(nodes[0]);

  ASSERT_EQ(tree.GetVertexCount(), 0u)
      << "Failed to remove vertex by associated state from pointer-type tree ";
  ASSERT_TRUE(tree.FindVertex(0) == tree.vertex_end())
      << "Failed to remove vertex by associated state from pointer-type tree ";
  ASSERT_TRUE(tree.GetRootVertex() == tree.vertex_end())
      << "A tree whose root was removed still names a root";

  tree.AddEdge(nodes[0], nodes[1], 1.5);
  tree.AddEdge(nodes[0], nodes[2], 1.5);
  tree.AddEdge(nodes[1], nodes[3], 1.5);
  tree.AddEdge(nodes[2], nodes[4], 1.5);

  ASSERT_EQ(tree.GetVertexCount(), 5u)
      << "Failed to add vertices to pointer-type tree ";

  tree.RemoveVertex(nodes[1]);
  ASSERT_EQ(tree.GetVertexCount(), 4u)
      << "Failed to remove vertex and vertex by associated state ID from "
         "pointer-type tree ";
  ASSERT_TRUE(tree.FindVertex(1) == tree.vertex_end())
      << "Failed to remove vertex by associated state ID from pointer-type "
         "tree ";
  ASSERT_TRUE(tree.FindVertex(3) != tree.vertex_end())
      << "Failed to remove vertex by associated state ID from pointer-type "
         "tree ";
  ASSERT_EQ(tree.GetEdgeCount(), 2u)
      << "Failed to remove a vertex from pointer-type tree";
}

TEST_F(TreeModificationTest, EdgeMod) {
  Tree<TestState *> tree;

  ASSERT_EQ(tree.GetEdgeCount(), 0u) << "Tree should have no edge now";

  tree.AddEdge(nodes[0], nodes[1], 1.2);
  tree.AddEdge(nodes[1], nodes[2], 1.5);

  ASSERT_EQ(tree.GetEdgeCount(), 2u)
      << "Failed to add edges to pointer-type tree";
  std::vector<Tree<TestState *>::edge_iterator> edges;
  for (auto it = tree.FindVertex(0)->edge_begin();
       it != tree.FindVertex(0)->edge_end(); ++it)
    edges.push_back(it);
  ASSERT_EQ(edges.size(), 1)
      << "Wrong number of edges added to vertex in pointer-type tree";
  ASSERT_EQ(edges.front()->src->vertex_id, 0)
      << "Wrong src of edges added to vertex in pointer-type tree";
  ASSERT_EQ(edges.front()->dst->vertex_id, 1)
      << "Wrong dst of edges added to vertex in pointer-type tree";
  ASSERT_EQ(edges.front()->cost, 1.2)
      << "Wrong cost of edges added to vertex in pointer-type tree";

  ASSERT_EQ(tree.FindVertex(nodes[1])->edges_to.size(), 1)
      << "Failed to add edge to vertex";
  ASSERT_EQ(tree.FindVertex(nodes[2])->vertices_from.size(), 1)
      << "Failed to maintain list of vertices_from";

  tree.RemoveEdge(nodes[1], nodes[2]);

  ASSERT_EQ(tree.FindVertex(nodes[1])->edges_to.size(), 0)
      << "Failed to remove edge frome vertex";
  ASSERT_EQ(tree.GetEdgeCount(), 1u)
      << "Failed to remove a edge from pointer-type tree";

  tree.AddEdge(nodes[1], nodes[2], 1.2);
  tree.AddEdge(nodes[2], nodes[3], 1.5);
  ASSERT_EQ(tree.GetEdgeCount(), 3u)
      << "Failed to remove a edge from pointer-type tree";

  tree.RemoveEdge(nodes[1], nodes[2]);
  ASSERT_EQ(tree.GetEdgeCount(), 2u)
      << "Failed to remove a edge from pointer-type tree";

  tree.AddEdge(nodes[1], nodes[2], 1.2);
  ASSERT_EQ(tree.GetEdgeCount(), 3u)
      << "Failed to add a edge from pointer-type tree";

  tree.AddEdge(nodes[0], nodes[4], 1.2);
  tree.AddEdge(nodes[4], nodes[5], 1.2);
  ASSERT_EQ(tree.GetEdgeCount(), 5u)
      << "Failed to remove subtree from pointer-type tree";

  tree.RemoveSubtree(nodes[4]);
  ASSERT_EQ(tree.GetEdgeCount(), 3u)
      << "Failed to remove subtree from pointer-type tree";

  edges.clear();
  for (auto it = tree.FindVertex(0)->edge_begin();
       it != tree.FindVertex(0)->edge_end(); ++it)
    edges.push_back(it);
  bool edge_intact =
      (edges.size() == 1) && (edges.front()->src->vertex_id == 0) &&
      (edges.front()->dst->vertex_id == 1) && (edges.front()->cost == 1.2);
  ASSERT_TRUE(edge_intact) << "A wrong edge is removed from pointer-type tree";

  tree.AddUndirectedEdge(nodes[3], nodes[4], 1.8);
  tree.AddUndirectedEdge(nodes[4], nodes[5], 2.0);
  ASSERT_EQ(tree.GetEdgeCount(), 5u)
      << "Failed to add a unedge from pointer-type tree";

  EXPECT_EQ(tree.RemoveUndirectedEdge(nodes[4], nodes[5]), 1u);
  ASSERT_EQ(tree.GetEdgeCount(), 4u)
      << "Failed to remove a unedge from pointer-type tree";
  EXPECT_EQ(tree.RemoveUndirectedEdge(nodes[4], nodes[5]), 0u)
      << "nothing was left to remove";
}

// An edge added twice keeps the later cost; the depth and the parent of a
// vertex in a tree of four levels
TEST_F(TreeModificationTest, EdgeCostUpdateDepthAndParent) {
  // create a tree
  Tree<TestState *> tree;

  ASSERT_EQ(tree.GetVertexCount(), 0u) << "Tree should have no vertex now";

  tree.AddEdge(nodes[0], nodes[1], 1.5);
  tree.AddEdge(nodes[0], nodes[2], 1.5);
  tree.AddEdge(nodes[2], nodes[3], 1.5);
  tree.AddEdge(nodes[1], nodes[4], 1.5);
  tree.AddEdge(nodes[1], nodes[5], 1.5);
  tree.AddEdge(nodes[5], nodes[6], 1.5);
  tree.AddEdge(nodes[5], nodes[7], 1.5);
  tree.AddEdge(nodes[7], nodes[8], 1.5);
  tree.AddEdge(nodes[7], nodes[8], 2.5);

  ASSERT_FLOAT_EQ(tree.FindVertex(7)->FindEdge(8)->cost, 2.5)
      << "Failed to add vertices to pointer-type tree ";

  ASSERT_EQ(tree.GetVertexCount(), 9u)
      << "Failed to add vertices to pointer-type tree ";
  ASSERT_EQ(tree.GetEdgeCount(), 8u)
      << "Failed to add vertices to pointer-type tree ";

  ASSERT_EQ(tree.GetVertexDepth(0), 0)
      << "Failed to get depth of vertex by id in the tree ";
  ASSERT_EQ(tree.GetVertexDepth(nodes[1]), 1)
      << "Failed to get depth of vertex in the tree ";
  ASSERT_EQ(tree.GetVertexDepth(nodes[2]), 1)
      << "Failed to get depth of vertex in the tree ";
  ASSERT_EQ(tree.GetVertexDepth(nodes[7]), 3)
      << "Failed to get depth of vertex in the tree ";
  ASSERT_EQ(tree.GetVertexDepth(nodes[8]), 4)
      << "Failed to get depth of vertex in the tree ";

  ASSERT_EQ(tree.GetVertexDepth(nodes[9]), -1)
      << "Failed to get depth of vertex in the tree ";

  ASSERT_EQ(tree.GetParentVertex(0), tree.vertex_end())
      << "Failed to get parent vertex in the tree ";
  ASSERT_EQ(tree.GetParentVertex(5)->vertex_id, 1)
      << "Failed to get parent vertex in the tree ";
  ASSERT_EQ(tree.GetParentVertex(nodes[8])->vertex_id, 7)
      << "Failed to get parent vertex in the tree ";
}

TEST_F(TreeModificationTest, SubtreeRemove1) {
  // create a tree
  Tree<TestState *> tree;

  ASSERT_EQ(tree.GetVertexCount(), 0u) << "Tree should have no vertex now";

  tree.AddEdge(nodes[0], nodes[1], 1.5);
  tree.AddEdge(nodes[0], nodes[2], 1.5);
  tree.AddEdge(nodes[2], nodes[3], 1.5);
  tree.AddEdge(nodes[1], nodes[4], 1.5);
  tree.AddEdge(nodes[1], nodes[5], 1.5);
  tree.AddEdge(nodes[5], nodes[6], 1.5);
  tree.AddEdge(nodes[5], nodes[7], 1.5);
  tree.AddEdge(nodes[7], nodes[8], 1.5);

  tree.RemoveSubtree(0);

  ASSERT_EQ(tree.GetVertexCount(), 0u)
      << "Failed to remove vertex and subtree by associated state ID from "
         "pointer-type tree ";
  ASSERT_EQ(tree.GetEdgeCount(), 0u)
      << "Failed to add vertices to pointer-type tree ";
}

TEST_F(TreeModificationTest, SubtreeRemove2) {
  // create a tree
  Tree<TestState *> tree;

  ASSERT_EQ(tree.GetVertexCount(), 0u) << "Tree should have no vertex now";

  tree.AddEdge(nodes[0], nodes[1], 1.5);
  tree.AddEdge(nodes[0], nodes[2], 1.5);
  tree.AddEdge(nodes[2], nodes[3], 1.5);
  tree.AddEdge(nodes[1], nodes[4], 1.5);
  tree.AddEdge(nodes[1], nodes[5], 1.5);
  tree.AddEdge(nodes[5], nodes[6], 1.5);
  tree.AddEdge(nodes[5], nodes[7], 1.5);
  tree.AddEdge(nodes[7], nodes[8], 1.5);

  tree.RemoveSubtree(1);

  ASSERT_EQ(tree.GetVertexCount(), 3u)
      << "Failed to remove vertex and subtree by associated state ID from "
         "pointer-type tree ";
  ASSERT_EQ(tree.GetEdgeCount(), 2u)
      << "The edges of the removed subtree were not all removed";

  // The other branch is left, and nothing of the removed one
  for (int64_t id : {0, 2, 3}) {
    EXPECT_TRUE(tree.FindVertex(id) != tree.vertex_end()) << "vertex " << id;
  }
  for (int64_t id : {1, 4, 5, 6, 7, 8}) {
    EXPECT_TRUE(tree.FindVertex(id) == tree.vertex_end()) << "vertex " << id;
  }
  EXPECT_EQ(tree.GetRootVertex()->vertex_id, 0);
  EXPECT_EQ(tree.GetParentVertex(3)->vertex_id, 2);
  EXPECT_TRUE(tree.FindVertex(0)->FindEdge(1) == tree.FindVertex(0)->edge_end());
}

TEST_F(TreeModificationTest, ClearVertexEdge) {
  Tree<TestState *> tree;

  ASSERT_EQ(tree.GetVertexCount(), 0u)
      << "Tree should have no vertex at beginning";
  ASSERT_EQ(tree.GetEdgeCount(), 0u)
      << "Tree should have no edge at beginning";

  tree.AddEdge(nodes[0], nodes[1], 1.2);
  tree.AddEdge(nodes[1], nodes[2], 1.5);

  ASSERT_TRUE(tree.GetVertexCount() == 3 &&
              tree.GetEdgeCount() == 2)
      << "Tree should have some vertices and edges now";

  tree.ClearAll();

  ASSERT_TRUE(tree.GetVertexCount() == 0 &&
              tree.GetEdgeCount() == 0)
      << "Tree should be empty now";
}

TEST_F(TreeModificationTest, VertexAccessEdge) {
  Tree<TestState *> tree;

  tree.AddEdge(nodes[0], nodes[1], 1.2);
  tree.AddEdge(nodes[0], nodes[2], 1.5);
  tree.AddEdge(nodes[0], nodes[3], 1.8);

  std::vector<int64_t> nc = {1, 2, 3};

  auto nbs = tree.FindVertex(0)->GetNeighbours();
  std::vector<int64_t> nids;
  for (auto &nb : nbs) nids.push_back(nb->vertex_id);
  ASSERT_TRUE(nids.size() == 3) << "Tree should have 3 neighbors";
  ASSERT_TRUE(nids == nc) << "Tree should have 3 neighbors";

  auto edge_cost1 = tree.FindVertex(0)->FindEdge(1)->cost;
  auto edge_cost2 = tree.FindVertex(0)->FindEdge(2)->cost;
  auto edge_cost3 = tree.FindVertex(0)->FindEdge(3)->cost;

  ASSERT_TRUE(edge_cost1 == 1.2) << "Edge cost to vertex 1 should be 1.2";
  ASSERT_TRUE(edge_cost2 == 1.5) << "Edge cost to vertex 2 should be 1.5";
  ASSERT_TRUE(edge_cost3 == 1.8) << "Edge cost to vertex 3 should be 1.8";

  bool check_neighbour = tree.FindVertex(0)->CheckNeighbour(1) &&
                         tree.FindVertex(0)->CheckNeighbour(2) &&
                         tree.FindVertex(0)->CheckNeighbour(3);
  ASSERT_TRUE(check_neighbour) << "Vertex 0 and 1,2,3 should be neighbours";
}

// A tree has these functions of Graph only through the using-declarations
// of tree.hpp: each call below stops compiling if its declaration goes.
TEST(TreeFromGraphTest, TheReadingAndRemovingFunctionsOfGraphAreCalledOnATree) {
  Tree<TestState, double> tree;
  tree.reserve(8);
  tree.AddRoot(TestState(0));
  tree.AddEdge(TestState(0), TestState(1), 1.0);
  tree.AddEdge(TestState(0), TestState(2), 2.0);
  tree.AddEdge(TestState(1), TestState(3), 3.0);
  const Tree<TestState, double>& read = tree;

  EXPECT_EQ(tree.size(), 4u);

  std::size_t counted = 0;
  for (auto it = read.vertex_cbegin(); it != read.vertex_cend(); ++it) {
    ++counted;
  }
  EXPECT_EQ(counted, 4u);

  std::size_t ranged = 0;
  for (const auto& vertex : read.vertices()) {
    EXPECT_TRUE(read.HasVertex(vertex.vertex_id));
    ++ranged;
  }
  EXPECT_EQ(ranged, 4u);

  EXPECT_EQ(read.GetVertexSafe(1).vertex_id, 1);
  EXPECT_THROW(read.GetVertexSafe(99), ElementNotFoundError);

  // vertex 1: an edge from the root and an edge to vertex 3
  EXPECT_EQ(read.GetOutDegree(0), 2u);
  EXPECT_EQ(read.GetOutDegree(1), 1u);
  EXPECT_EQ(read.GetVertexDegree(1), 2u);

  // by id, by state, and by what converts to a state
  EXPECT_EQ(read.GetNeighbors(0).size(), 2u);
  EXPECT_EQ(read.GetNeighbors(TestState(1)).size(), 1u);
  const TestState first(1);
  EXPECT_EQ(read.GetNeighbors(std::cref(first)).size(), 1u);
  EXPECT_TRUE(read.GetNeighbors(3).empty());

  EXPECT_NO_THROW(read.ValidateEdgeWeight(1.0));
  EXPECT_THROW(read.ValidateEdgeWeight(-1.0), InvalidArgumentError);

  tree.RemoveVertices({TestState(2), TestState(3)});
  EXPECT_EQ(tree.size(), 2u);
  EXPECT_FALSE(tree.HasVertex(2));
  EXPECT_FALSE(tree.HasVertex(3));
  EXPECT_TRUE(tree.HasEdge(TestState(0), TestState(1)));
}

TEST(TreeEdgeDirectionTest, RemoveUndirectedEdgeTakesTheEdgeInItsDirectionOnly) {
  Tree<TestState, double> tree;
  tree.AddEdge(TestState(0), TestState(1), 1.0);
  EXPECT_EQ(tree.RemoveUndirectedEdge(TestState(1), TestState(0)), 0u);
  EXPECT_TRUE(tree.HasEdge(TestState(0), TestState(1)));
  EXPECT_EQ(tree.RemoveUndirectedEdge(TestState(0), TestState(1)), 1u);
  EXPECT_FALSE(tree.HasEdge(TestState(0), TestState(1)));

  // No edge joins a vertex that is not there
  EXPECT_EQ(tree.RemoveUndirectedEdge(TestState(0), TestState(8)), 0u);
  EXPECT_EQ(tree.RemoveUndirectedEdge(TestState(8), TestState(0)), 0u);
  EXPECT_EQ(tree.RemoveUndirectedEdge(TestState(8), TestState(9)), 0u);
}

TEST(TreeRootStateTest, AddRootKeepsTheStateOfAVertexThatIsThere) {
  struct Named {
    int64_t id;
    int name;
  };
  Tree<Named, double> tree;
  tree.AddRoot(Named{0, 10});
  tree.AddEdge(Named{0, 10}, Named{1, 11}, 1.0);
  // Vertex 1 is left without a parent, and the tree without a root
  tree.RemoveVertex(0);
  const auto root = tree.AddRoot(Named{1, 99});
  ASSERT_NE(root, tree.vertex_end());
  EXPECT_EQ(root->state.name, 11);
}

// The vertices below a removed edge stay in the tree, detached
TEST(TreeDetachedBranchTest, RemoveSubtreeOfTheRootLeavesADetachedBranch) {
  Tree<TestState, double> tree;
  tree.AddEdge(TestState(1), TestState(2), 1.0);
  tree.AddEdge(TestState(2), TestState(3), 1.0);
  tree.AddEdge(TestState(3), TestState(4), 1.0);
  tree.RemoveEdge(TestState(2), TestState(3));
  tree.RemoveSubtree(1);
  EXPECT_EQ(tree.GetVertexCount(), 2u);
  EXPECT_TRUE(tree.HasEdge(TestState(3), TestState(4)));
}

TEST(TreeDetachedBranchTest, AnEdgeIntoADetachedBranchLeavesTheRoot) {
  Tree<TestState, double> tree;
  tree.AddEdge(TestState(1), TestState(2), 1.0);
  tree.AddEdge(TestState(2), TestState(3), 1.0);
  tree.RemoveEdge(TestState(2), TestState(3));
  tree.AddEdge(TestState(9), TestState(3), 1.0);
  ASSERT_NE(tree.GetRootVertex(), tree.vertex_end());
  EXPECT_EQ(tree.GetRootVertex()->vertex_id, 1);
}

// A vertex with the id of a root that was removed is not the root
TEST(TreeDetachedBranchTest, AConstTreeForgetsARootThatWasRemoved) {
  Tree<TestState, double> tree;
  tree.AddEdge(TestState(1), TestState(2), 1.0);
  tree.RemoveVertex(1);
  tree.AddEdge(TestState(2), TestState(1), 1.0);
  const Tree<TestState, double>& read = tree;
  EXPECT_EQ(tree.GetRootVertex(), tree.vertex_end());
  EXPECT_EQ(read.GetRootVertex(), read.vertex_end());
}

TEST(TreeSelfMoveTest, ATreeMovedToItselfKeepsItsVerticesAndRoot) {
  Tree<TestState, double> tree;
  tree.AddEdge(TestState(1), TestState(2), 1.0);
  Tree<TestState, double>& same = tree;
  tree = std::move(same);
  EXPECT_EQ(tree.GetVertexCount(), 2u);
  ASSERT_NE(tree.GetRootVertex(), tree.vertex_end());
  EXPECT_EQ(tree.GetRootVertex()->vertex_id, 1);
}

// Only a change made in the edge lists of the vertices closes a cycle. A
// function that walks the edges has to end all the same.
struct TreeCycleTest : testing::Test {
  // 1 -> 2 -> 1, apart from the root 3
  TreeCycleTest() {
    tree.AddRoot(TestState(3));
    tree.AddEdge(TestState(1), TestState(2), 1.0);
    auto* first = tree.GetVertex(1);
    auto* second = tree.GetVertex(2);
    second->edges_to.emplace_back(second, first, 1.0);
    first->vertices_from.push_back(second);
  }

  Tree<TestState, double> tree;
};

TEST_F(TreeCycleTest, AnEdgeOutOfTheCycleIsRefused) {
  EXPECT_THROW(tree.AddEdge(TestState(1), TestState(3), 1.0),
               StructureViolationError);
  EXPECT_FALSE(tree.HasEdge(TestState(1), TestState(3)));
}

TEST_F(TreeCycleTest, ASubtreeCountsEachVertexOnce) {
  EXPECT_EQ(tree.GetSubtreeSize(1), 2u);
}

TEST_F(TreeCycleTest, RemoveSubtreeTakesTheCycle) {
  tree.RemoveSubtree(1);
  EXPECT_EQ(tree.GetVertexCount(), 1u);
  EXPECT_TRUE(tree.HasVertex(3));
}

}  // namespace

TEST(TreeDetachedBranchTest, AddRootTakesATopThatHasChildren) {
  Tree<TestState, double> tree;
  tree.AddEdge(TestState(1), TestState(2), 1.0);
  tree.RemoveVertex(1);
  // The tree has no root now, and this edge makes none
  tree.AddEdge(TestState(5), TestState(6), 1.0);
  ASSERT_EQ(tree.GetRootVertex(), tree.vertex_end());
  EXPECT_EQ(tree.GetChildren(5).size(), 1u);
  ASSERT_NE(tree.AddRoot(TestState(5)), tree.vertex_end());
  ASSERT_NE(tree.GetRootVertex(), tree.vertex_end());
  EXPECT_EQ(tree.GetRootVertex()->vertex_id, 5);
}

TEST(TreeDetachedBranchTest, ALoneVertexWithoutARootIsALeafAndNoValidTree) {
  Tree<TestState, double> tree;
  tree.AddEdge(TestState(1), TestState(2), 1.0);
  tree.RemoveVertex(1);
  EXPECT_EQ(tree.GetLeafNodes().size(), 1u);
  EXPECT_FALSE(tree.IsValidTree());
}

TEST(LargeTreeTest, EveryChildIsListedAndEveryVertexOfASubtreeIsRemoved) {
  const int count = 70000;
  Tree<TestState, double> tree;
  tree.AddRoot(TestState(0));
  for (int id = 1; id <= count; ++id) {
    tree.AddEdge(TestState(0), TestState(id), 1.0);
  }
  EXPECT_EQ(tree.GetChildren(0).size(), static_cast<std::size_t>(count));
  tree.RemoveSubtree(0);
  EXPECT_EQ(tree.GetVertexCount(), 0u);
}

namespace {

// A chain of more vertices than 16 bits count. The root is vertex 50000, and
// vertex 0 lies 20000 edges below it.
struct LongChainTest : testing::Test {
  static const int count = 70000;
  static TestState At(int level) { return TestState((level + 50000) % count); }
  static int64_t IdAt(int level) { return At(level).id_; }

  LongChainTest() {
    for (int level = 0; level + 1 < count; ++level) {
      tree.AddEdge(At(level), At(level + 1), 1.0);
    }
  }

  Tree<TestState, double> tree;
};

}  // namespace

TEST_F(LongChainTest, ItIsMeasuredInFull) {
  EXPECT_EQ(tree.GetVertexCount(), static_cast<std::size_t>(count));
  EXPECT_EQ(tree.GetTreeHeight(), count - 1);
  EXPECT_EQ(tree.GetVertexDepth(0), 20000);
  EXPECT_EQ(tree.GetVertexDepth(IdAt(count - 1)), count - 1);
  EXPECT_EQ(tree.GetSubtreeSize(0), 50000u);
  EXPECT_TRUE(tree.IsConnected());
  EXPECT_TRUE(tree.IsValidTree());
}

TEST_F(LongChainTest, ADetachedVertexIsNoticed) {
  ASSERT_TRUE(tree.RemoveEdge(At(count - 2), At(count - 1)));
  EXPECT_FALSE(tree.IsConnected());
  EXPECT_FALSE(tree.IsValidTree());
  EXPECT_EQ(tree.GetVertexDepth(IdAt(count - 1)), -1);
}

TEST_F(LongChainTest, ACopyHasItsRoot) {
  const Tree<TestState, double> copy(tree);
  Tree<TestState, double> assigned;
  assigned = tree;
  const Tree<TestState, double>* const trees[] = {&copy, &assigned};
  for (const auto* same : trees) {
    EXPECT_EQ(same->GetVertexCount(), static_cast<std::size_t>(count));
    ASSERT_NE(same->GetRootVertex(), same->vertex_end());
    EXPECT_EQ(same->GetRootVertex()->vertex_id, IdAt(0));
    EXPECT_TRUE(same->IsValidTree());
  }
}

// The leaf is the only child of its parent
TEST_F(LongChainTest, RemoveSubtreeOfTheLeafTakesTheEdgeAboveIt) {
  tree.RemoveSubtree(IdAt(count - 1));
  EXPECT_EQ(tree.GetVertexCount(), static_cast<std::size_t>(count - 1));
  EXPECT_EQ(tree.GetEdgeCount(), static_cast<std::size_t>(count - 2));
}

TEST_F(LongChainTest, RemoveSubtreeTakesEveryVertexBelow) {
  tree.RemoveSubtree(IdAt(1));
  EXPECT_EQ(tree.GetVertexCount(), 1u);
  EXPECT_EQ(tree.GetEdgeCount(), 0u);
  EXPECT_TRUE(tree.IsValidTree());
}

// The end of a detached branch gets an edge to the root, which moves the
// root to the top of the branch, 29999 edges above
TEST_F(LongChainTest, TheRootMovesToTheTopOfALongBranch) {
  ASSERT_TRUE(tree.RemoveEdge(At(39999), At(40000)));
  tree.AddEdge(At(count - 1), At(0), 1.0);
  ASSERT_NE(tree.GetRootVertex(), tree.vertex_end());
  EXPECT_EQ(tree.GetRootVertex()->vertex_id, IdAt(40000));
  EXPECT_EQ(tree.GetTreeHeight(), count - 1);
  EXPECT_TRUE(tree.IsValidTree());
}

// Each function that adds an edge does with the root and with an edge that
// is there what AddEdge() does
TEST(TreeAddEdgeFormsTest, EachMovesTheRootAndGivesAnEdgeItsNewCost) {
  using TestTree = Tree<TestState, double>;
  const std::vector<std::function<void(TestTree&, int, int, double)>> forms = {
      [](TestTree& tree, int from, int to, double cost) {
        tree.AddEdge(TestState(from), TestState(to), cost);
      },
      [](TestTree& tree, int from, int to, double cost) {
        tree.AddEdges({std::make_tuple(TestState(from), TestState(to), cost)});
      },
      [](TestTree& tree, int from, int to, double cost) {
        EXPECT_TRUE(
            tree.AddEdgeWithResult(TestState(from), TestState(to), cost));
      },
      [](TestTree& tree, int from, int to, double cost) {
        tree.AddUndirectedEdge(TestState(from), TestState(to), cost);
      },
      [](TestTree& tree, int from, int to, double cost) {
        EXPECT_TRUE(tree.AddUndirectedEdgeWithResult(TestState(from),
                                                     TestState(to), cost));
      }};
  for (std::size_t i = 0; i < forms.size(); ++i) {
    SCOPED_TRACE(i);
    // The root is 0, and 1 -> 2 a detached branch
    TestTree tree;
    tree.AddEdge(TestState(0), TestState(1), 1.0);
    tree.AddEdge(TestState(1), TestState(2), 1.0);
    ASSERT_TRUE(tree.RemoveEdge(TestState(0), TestState(1)));

    forms[i](tree, 2, 0, 5.0);
    ASSERT_NE(tree.GetRootVertex(), tree.vertex_end());
    EXPECT_EQ(tree.GetRootVertex()->vertex_id, 1);
    EXPECT_TRUE(tree.IsValidTree());

    forms[i](tree, 2, 0, 7.0);
    EXPECT_EQ(tree.GetEdgeWeight(TestState(2), TestState(0)), 7.0);
    EXPECT_EQ(tree.GetEdgeCount(), 2u);
  }
}

TEST(TreeRootStateTest, ATreeThatWasClearedTakesARoot) {
  Tree<TestState, double> tree;
  tree.AddEdge(TestState(1), TestState(2), 1.0);
  tree.ClearAll();
  EXPECT_EQ(tree.GetRootVertex(), tree.vertex_end());
  ASSERT_NE(tree.AddRoot(TestState(3)), tree.vertex_end());
  ASSERT_NE(tree.GetRootVertex(), tree.vertex_end());
  EXPECT_EQ(tree.GetRootVertex()->vertex_id, 3);
}

// -1 is an id as any other
TEST(TreeRootStateTest, ARootAndAParentCanHaveTheIdMinusOne) {
  Tree<TestState, double> tree;
  tree.AddEdge(TestState(-1), TestState(4), 1.0);
  const Tree<TestState, double>& read = tree;
  EXPECT_EQ(tree.GetRootVertex()->vertex_id, -1);
  EXPECT_EQ(tree.GetVertexDepth(4), 1);
  EXPECT_EQ(tree.GetTreeHeight(), 1);
  EXPECT_TRUE(tree.IsConnected());
  EXPECT_TRUE(tree.IsValidTree());
  ASSERT_NE(tree.GetParentVertex(4), tree.vertex_end());
  EXPECT_EQ(tree.GetParentVertex(4)->vertex_id, -1);
  ASSERT_NE(read.GetParentVertex(4), read.vertex_end());
  EXPECT_EQ(read.GetParentVertex(4)->vertex_id, -1);
}

TEST(TreeSelfMoveTest, ATreeCopiedToItselfOrSwappedWithItselfKeepsItsRoot) {
  Tree<TestState, double> tree;
  tree.AddEdge(TestState(1), TestState(2), 1.0);
  Tree<TestState, double>& same = tree;
  tree = same;
  EXPECT_EQ(tree.GetVertexCount(), 2u);
  ASSERT_NE(tree.GetRootVertex(), tree.vertex_end());
  EXPECT_EQ(tree.GetRootVertex()->vertex_id, 1);
  tree.swap(same);
  EXPECT_EQ(tree.GetVertexCount(), 2u);
  ASSERT_NE(tree.GetRootVertex(), tree.vertex_end());
  EXPECT_EQ(tree.GetRootVertex()->vertex_id, 1);
}

// Vertex 1 has the id of a root that was removed, and is not the root
TEST(TreeDetachedBranchTest, ATreeMovedToATargetTakesNoRootAlongThatItHasNot) {
  Tree<TestState, double> source;
  source.AddEdge(TestState(1), TestState(2), 1.0);
  source.RemoveVertex(1);
  source.AddEdge(TestState(2), TestState(1), 1.0);
  ASSERT_EQ(source.GetRootVertex(), source.vertex_end());

  Tree<TestState, double> assigned;
  assigned.AddRoot(TestState(9));
  assigned = std::move(source);
  EXPECT_EQ(assigned.GetVertexCount(), 2u);
  EXPECT_EQ(assigned.GetRootVertex(), assigned.vertex_end());
  EXPECT_FALSE(assigned.IsValidTree());
  const Tree<TestState, double> made(std::move(assigned));
  EXPECT_EQ(made.GetVertexCount(), 2u);
  EXPECT_EQ(made.GetRootVertex(), made.vertex_end());
}
