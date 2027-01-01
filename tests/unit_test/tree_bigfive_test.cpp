/*
 * tree_bigfive_test.cpp
 *
 * Created on: Sep 04, 2018 02:15
 * Description: the default, copy and move constructors and the two
 * assignments of Tree, by the root, the vertices and the edges each tree
 * holds afterwards.
 *
 * Copyright (c) 2018 Ruixiang Du (rdu)
 */

#include <stdio.h>
#include <vector>
#include <memory>

#include "gtest/gtest.h"

#include "graph/tree.hpp"

using namespace xmotion;

namespace {

struct TestState {
  TestState(uint64_t id) : id_(id){};

  int64_t id_;
};

struct TreeBigFiveTest : testing::Test {
  std::vector<TestState *> nodes;
  std::vector<std::shared_ptr<TestState>> shared_nodes;

  TreeBigFiveTest() {
    for (int i = 0; i < 9; i++) {
      nodes.push_back(new TestState(i));
      shared_nodes.push_back(std::make_shared<TestState>(i));
    }
  }

  virtual ~TreeBigFiveTest() {
    for (auto &nd : nodes) delete nd;
  }
};

TEST_F(TreeBigFiveTest, DefaultConstructor) {
  // create a tree
  Tree<TestState> tree;

  tree.AddEdge(*(nodes[0]), *(nodes[1]), 1.0);
  tree.AddEdge(*(nodes[0]), *(nodes[3]), 1.5);
  tree.AddEdge(*(nodes[1]), *(nodes[4]), 2.5);
  tree.AddEdge(*(nodes[1]), *(nodes[2]), 1.0);
  tree.AddEdge(*(nodes[2]), *(nodes[5]), 2.0);

  ASSERT_EQ(tree.GetVertexCount(), 6u)
      << "Failed to add vertices to original tree ";
  ASSERT_EQ(tree.GetEdgeCount(), 5u)
      << "Failed to add edges to original tree ";
}

TEST_F(TreeBigFiveTest, CopyConstructor) {
  // create a tree
  Tree<TestState> tree;

  tree.AddEdge(*(nodes[0]), *(nodes[1]), 1.0);
  tree.AddEdge(*(nodes[0]), *(nodes[3]), 1.5);
  tree.AddEdge(*(nodes[1]), *(nodes[4]), 2.5);
  tree.AddEdge(*(nodes[1]), *(nodes[2]), 1.0);
  tree.AddEdge(*(nodes[2]), *(nodes[5]), 2.0);

  ASSERT_EQ(tree.GetVertexCount(), 6u)
      << "Failed to add vertices to original tree ";
  ASSERT_EQ(tree.GetEdgeCount(), 5u)
      << "Failed to add edges to original tree ";

  Tree<TestState> copy_tree(tree);

  ASSERT_EQ(copy_tree.GetVertexCount(), 6u)
      << "Failed to add vertices to copied tree ";
  ASSERT_EQ(copy_tree.GetEdgeCount(), 5u)
      << "Failed to add vertices to copied tree ";

  Tree<TestState> copy_tree2 = copy_tree;

  ASSERT_EQ(copy_tree2.GetVertexCount(), 6u)
      << "Failed to add vertices to copied tree 2 ";
  ASSERT_EQ(copy_tree2.GetEdgeCount(), 5u)
      << "Failed to add vertices to copied tree 2 ";

  // A copy holds the root and the costs
  ASSERT_NE(copy_tree2.GetRootVertex(), copy_tree2.vertex_end());
  EXPECT_EQ(copy_tree2.GetRootVertex()->vertex_id, 0);
  EXPECT_DOUBLE_EQ(copy_tree2.GetEdgeWeight(*(nodes[1]), *(nodes[4])), 2.5);
}

TEST_F(TreeBigFiveTest, AssignmentOperator) {
  // create a tree
  Tree<TestState> tree;

  tree.AddEdge(*(nodes[0]), *(nodes[1]), 1.0);
  tree.AddEdge(*(nodes[0]), *(nodes[3]), 1.5);
  tree.AddEdge(*(nodes[1]), *(nodes[4]), 2.5);
  tree.AddEdge(*(nodes[1]), *(nodes[2]), 1.0);
  tree.AddEdge(*(nodes[2]), *(nodes[5]), 2.0);

  ASSERT_EQ(tree.GetVertexCount(), 6u)
      << "Failed to add vertices to original tree ";
  ASSERT_EQ(tree.GetEdgeCount(), 5u)
      << "Failed to add edges to original tree ";

  Tree<TestState> assign_tree;
  assign_tree = tree;

  ASSERT_EQ(assign_tree.GetVertexCount(), 6u)
      << "Failed to add vertices to assigned tree ";
  ASSERT_EQ(assign_tree.GetEdgeCount(), 5u)
      << "Failed to add vertices to assigned tree ";

  // The target holds the root and the costs
  ASSERT_NE(assign_tree.GetRootVertex(), assign_tree.vertex_end());
  EXPECT_EQ(assign_tree.GetRootVertex()->vertex_id, 0);
  EXPECT_DOUBLE_EQ(assign_tree.GetEdgeWeight(*(nodes[1]), *(nodes[4])), 2.5);
}

Tree<TestState> CreateTree() {
  Tree<TestState> tree;

  tree.AddEdge(TestState(0), TestState(1), 1.0);
  tree.AddEdge(TestState(0), TestState(3), 1.5);
  tree.AddEdge(TestState(1), TestState(4), 2.5);
  tree.AddEdge(TestState(1), TestState(2), 1.0);
  tree.AddEdge(TestState(2), TestState(5), 2.0);

  return tree;
}

TEST_F(TreeBigFiveTest, MoveConstructor) {
  // create a tree
  // std::move: from a temporary the compiler may build the tree in place
  // and never call the move constructor
  Tree<TestState> source = CreateTree();
  Tree<TestState> move_tree(std::move(source));
  EXPECT_EQ(source.GetVertexCount(), 0u);
  EXPECT_EQ(source.GetRootVertex(), source.vertex_end());
  ASSERT_NE(move_tree.GetRootVertex(), move_tree.vertex_end());

  ASSERT_EQ(move_tree.GetVertexCount(), 6u)
      << "Failed to add vertices to moved tree ";
  ASSERT_EQ(move_tree.GetEdgeCount(), 5u)
      << "Failed to add vertices to moved tree ";
}

TEST_F(TreeBigFiveTest, MoveAssignConstructor) {
  // create a tree
  Tree<TestState> move_tree;
  move_tree = CreateTree();

  ASSERT_EQ(move_tree.GetVertexCount(), 6u)
      << "Failed to add vertices to move assigned tree ";
  ASSERT_EQ(move_tree.GetEdgeCount(), 5u)
      << "Failed to add vertices to move assigned tree ";
}

// A move assignment exchanges the vertices and the roots of the two trees
TEST_F(TreeBigFiveTest, MoveAssignmentHandsTheOldVerticesToTheSource) {
  Tree<TestState> target;
  target.AddEdge(TestState(50), TestState(51), 1.0);
  Tree<TestState> source = CreateTree();

  target = std::move(source);
  EXPECT_EQ(target.GetVertexCount(), 6u);
  EXPECT_EQ(source.GetVertexCount(), 2u);
  EXPECT_TRUE(source.HasEdge(TestState(50), TestState(51)));
  ASSERT_NE(source.GetRootVertex(), source.vertex_end());
  EXPECT_EQ(source.GetRootVertex()->vertex_id, 50);
  EXPECT_TRUE(target.IsValidTree());
  EXPECT_TRUE(source.IsValidTree());
}

TEST_F(TreeBigFiveTest, AnEmptyTreeAssignedEmptiesTheTarget) {
  const Tree<TestState> empty;
  Tree<TestState> copied_to = CreateTree();
  copied_to = empty;
  EXPECT_TRUE(copied_to.empty());
  EXPECT_EQ(copied_to.GetRootVertex(), copied_to.vertex_end());

  Tree<TestState> moved_to = CreateTree();
  moved_to = Tree<TestState>();
  EXPECT_TRUE(moved_to.empty());
  EXPECT_EQ(moved_to.GetRootVertex(), moved_to.vertex_end());
}

TEST_F(TreeBigFiveTest, AnEmptyListChangesNothing) {
  Tree<TestState> tree = CreateTree();
  const auto edges = tree.GetEdgeCount();
  tree.AddEdges({});
  EXPECT_EQ(tree.GetVertexCount(), 6u);
  EXPECT_EQ(tree.GetEdgeCount(), edges);
  EXPECT_TRUE(tree.IsValidTree());
}

}  // namespace
