/*
 * test_tree_creation.cpp
 *
 * Description: builds a tree of value states and one of pointer states,
 * and prints their edges and the depth of each vertex.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cstdint>
#include <iostream>
#include <memory>
#include <vector>

#include "graph/tree.hpp"

using namespace xmotion;

struct StateExample {
  explicit StateExample(int64_t id) : id_(id) {}
  int64_t id_;
};

template <typename TreeType>
void Print(const TreeType &tree) {
  for (const auto &vertex : tree.vertices()) {
    std::cout << "vertex " << vertex.vertex_id << " , depth "
              << tree.GetVertexDepth(vertex.vertex_id) << std::endl;
    for (const auto &edge : vertex.edges_to) {
      std::cout << "Edge: src - " << vertex.vertex_id << " , dst - "
                << edge.dst->vertex_id << " , cost - " << edge.cost
                << std::endl;
    }
  }
}

void ValueTypeTreeDemo() {
  Tree<StateExample> tree;
  tree.AddRoot(StateExample(0));
  tree.AddEdge(StateExample(0), StateExample(1), 1.0);
  tree.AddEdge(StateExample(0), StateExample(3), 1.5);
  tree.AddEdge(StateExample(1), StateExample(2), 1.0);
  tree.AddEdge(StateExample(1), StateExample(4), 2.5);
  Print(tree);
}

void PointerTypeTreeDemo() {
  // The tree keeps the pointers, and the states stay with the caller
  std::vector<std::unique_ptr<StateExample>> states;
  for (int64_t i = 0; i < 4; ++i) {
    states.emplace_back(new StateExample(i));
  }

  Tree<StateExample *> tree;
  tree.AddRoot(states[0].get());
  tree.AddEdge(states[0].get(), states[1].get(), 1.0);
  tree.AddEdge(states[0].get(), states[3].get(), 1.5);
  tree.AddEdge(states[1].get(), states[2].get(), 2.0);
  Print(tree);

  tree.RemoveSubtree(states[1]->id_);
  std::cout << "after the subtree of 1 is removed" << std::endl;
  Print(tree);
}

int main() {
  std::cout << "------------- value type tree --------------" << std::endl;
  ValueTypeTreeDemo();
  std::cout << "------------- pointer type tree -------------" << std::endl;
  PointerTypeTreeDemo();
  return 0;
}
