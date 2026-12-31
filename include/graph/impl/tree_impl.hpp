/*
 * tree_impl.hpp
 *
 * Created on: Dec 30, 2018 07:36
 * Description:
 *
 * Copyright (c) 2018 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_IMPL_TREE_IMPL_HPP
#define XMOTION_GRAPH_IMPL_TREE_IMPL_HPP

#include <cstdint>
#include <string>
#include <tuple>
#include <type_traits>
#include <queue>
#include <unordered_set>
#include <utility>
#include <vector>
#include <algorithm>
#include "graph/exceptions.hpp"

namespace xmotion {
template <typename State, typename Transition, typename StateIndexer>
typename Tree<State, Transition, StateIndexer>::vertex_iterator
Tree<State, Transition, StateIndexer>::AddRoot(State state) {
  // A tree has one root. RootVertexPtr() looks the root up, so it also
  // finds none after the root vertex was removed.
  if (RootVertexPtr() != nullptr) return GraphType::vertex_end();

  const int64_t state_id = GraphType::GetStateIndex(state);
  auto root = GraphType::FindVertex(state_id);
  if (root == GraphType::vertex_end()) {
    root = GraphType::ObtainVertexById(state, state_id);
  } else if (!root->vertices_from.empty()) {
    // A vertex of a detached branch that has a parent: a root has none
    return GraphType::vertex_end();
  }
  has_root_ = true;
  root_id_ = root->vertex_id;
  return root;
}

template <typename State, typename Transition, typename StateIndexer>
int32_t Tree<State, Transition, StateIndexer>::GetVertexDepth(
    int64_t state_id) const {
  const Vertex* root = RootVertexPtr();
  const Vertex* current = GraphType::GetVertex(state_id);
  if (current == nullptr || root == nullptr) return -1;

  // A path to the root has fewer edges than the tree has vertices. More
  // steps than that mean the parent links form a cycle, which only a change
  // made in the edge lists of a vertex can create.
  const int64_t vertex_count = static_cast<int64_t>(GraphType::GetVertexCount());
  int32_t depth = 0;
  while (!current->vertices_from.empty()) {
    if (depth >= vertex_count) return -1;
    ++depth;
    current = current->vertices_from.front();
  }
  // The walk ended at a vertex without a parent. It is the root, or the top
  // of a detached branch, which has no path from the root.
  return current == root ? depth : -1;
}

template <typename State, typename Transition, typename StateIndexer>
typename Tree<State, Transition, StateIndexer>::vertex_iterator
Tree<State, Transition, StateIndexer>::GetParentVertex(int64_t state_id) {
  const Vertex* parent = ParentVertexPtr(state_id);
  return parent == nullptr ? GraphType::vertex_end()
                           : GraphType::FindVertex(parent->vertex_id);
}

template <typename State, typename Transition, typename StateIndexer>
typename Tree<State, Transition, StateIndexer>::const_vertex_iterator
Tree<State, Transition, StateIndexer>::GetParentVertex(int64_t state_id) const {
  const Vertex* parent = ParentVertexPtr(state_id);
  return parent == nullptr ? GraphType::vertex_end()
                           : GraphType::FindVertex(parent->vertex_id);
}

template <typename State, typename Transition, typename StateIndexer>
const typename Tree<State, Transition, StateIndexer>::Vertex*
Tree<State, Transition, StateIndexer>::ParentVertexPtr(int64_t state_id) const {
  auto vtx = GraphType::FindVertex(state_id);

  if (vtx == GraphType::vertex_end()) {
    throw ElementNotFoundError("Vertex", state_id);
  }
  if (vtx->vertices_from.size() > 1) {
    throw StructureViolationError("single-parent",
                                  "Vertex with state_id " + std::to_string(state_id) +
                                  " has " + std::to_string(vtx->vertices_from.size()) +
                                  " parents (expected at most 1)");
  }

  // The root has no parent, and neither has the top of a detached branch
  if (&(*vtx) == RootVertexPtr() || vtx->vertices_from.empty()) {
    return nullptr;
  }
  return vtx->vertices_from.front();
}

template <typename State, typename Transition, typename StateIndexer>
void Tree<State, Transition, StateIndexer>::RemoveSubtree(int64_t state_id) {
  auto vtx = GraphType::FindVertex(state_id);
  if (vtx == GraphType::vertex_end()) return;
  Vertex* top = &(*vtx);

  // List the subtree first. Everything that can fail for lack of memory
  // happens here, before the first change.
  std::unordered_set<int64_t> visited;
  std::vector<int64_t> subtree_ids;
  std::queue<Vertex*> queue;
  queue.push(top);
  visited.insert(top->vertex_id);
  while (!queue.empty()) {
    Vertex* node = queue.front();
    queue.pop();
    subtree_ids.push_back(node->vertex_id);
    for (auto& edge : node->edges_to) {
      if (visited.insert(edge.dst->vertex_id).second) {
        queue.push(edge.dst);
      }
    }
  }

  // Take the edge to the subtree out of its parent, then the vertices.
  // The list's own remove_if unlinks a node. std::remove_if would assign
  // the edges that stay, and the assignment of a caller's cost may throw.
  const int64_t top_id = top->vertex_id;
  for (auto* parent_vertex : top->vertices_from) {
    parent_vertex->edges_to.remove_if([top_id](const Edge& edge) {
      return edge.dst->vertex_id == top_id;
    });
  }
  for (auto vertex_id : subtree_ids) {
    GraphType::vertex_map_.erase(vertex_id);
  }
}

template <typename State, typename Transition, typename StateIndexer>
void Tree<State, Transition, StateIndexer>::AddEdge(State sstate, State dstate,
                                                    Transition trans) {
  InsertEdge(sstate, dstate, trans);
}

template <typename State, typename Transition, typename StateIndexer>
void Tree<State, Transition, StateIndexer>::InsertEdge(State& sstate,
                                                       State& dstate,
                                                       Transition& trans) {
  // The root may have been removed since it was set. Forget it before this
  // call adds vertices, so that a new vertex with its id is not taken for it.
  if (RootVertexPtr() == nullptr) has_root_ = false;

  const int64_t src_id = GraphType::GetStateIndex(sstate);
  const int64_t dst_id = GraphType::GetStateIndex(dstate);
  Vertex* src = GraphType::GetVertex(src_id);  // nullptr: the edge adds this vertex
  Vertex* dst = GraphType::GetVertex(dst_id);

  // An edge that exists takes the new cost
  if (Edge* existing = GraphType::FindEdgeById(src_id, dst_id)) {
    existing->cost = trans;
    return;
  }

  // Every check comes before the first change, so a refused edge leaves the
  // tree as it was.
  if (src_id == dst_id) {
    throw StructureViolationError(
        "no-cycle", "An edge from vertex " + std::to_string(src_id) +
                        " to itself would close a cycle");
  }

  // The vertex at the top of src's branch. If dst has no parent and src is
  // below it, the new edge would close a cycle.
  const Vertex* src_top = src;
  if (dst != nullptr) {
    if (!dst->vertices_from.empty()) {
      throw StructureViolationError(
          "single-parent",
          "Vertex " + std::to_string(dst_id) + " already has parent " +
              std::to_string(dst->vertices_from.front()->vertex_id) +
              "; an edge from " + std::to_string(src_id) +
              " would give it a second one");
    }
    // The walk ends at a vertex without a parent. The step count is bounded
    // in case the edge lists of a vertex were changed directly.
    std::size_t steps = 0;
    for (const Vertex* v = src; v != nullptr;
         v = v->vertices_from.empty() ? nullptr : v->vertices_from.front()) {
      if (v == dst || ++steps > GraphType::vertex_map_.size()) {
        throw StructureViolationError(
            "no-cycle", "An edge from vertex " + std::to_string(src_id) +
                            " to vertex " + std::to_string(dst_id) +
                            " would close a cycle");
      }
      src_top = v;
    }
  }

  const bool tree_empty = GraphType::vertex_map_.empty();
  const bool dst_is_root = dst != nullptr && dst == RootVertexPtr();

  // Graph adds the edge and both vertices, or nothing. The root changes
  // only once the edge is in.
  GraphType::AppendEdge(sstate, src_id, dstate, dst_id, trans);

  // The first edge makes its source the root. An edge into the root moves
  // the root to the top of the source's branch, which is the source itself
  // when the edge adds it.
  if (tree_empty || dst_is_root) {
    has_root_ = true;
    root_id_ = (src_top != nullptr) ? src_top->vertex_id : src_id;
  }
}

template <typename State, typename Transition, typename StateIndexer>
void Tree<State, Transition, StateIndexer>::AddEdges(
    const std::vector<std::tuple<State, State, Transition>>& edges) {
  for (const auto& edge : edges) {
    AddEdge(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge));
  }
}

template <typename State, typename Transition, typename StateIndexer>
bool Tree<State, Transition, StateIndexer>::AddEdgeWithResult(
    State from, State to, Transition trans) {
  if (GraphType::FindVertex(from) == GraphType::vertex_end() ||
      GraphType::FindVertex(to) == GraphType::vertex_end()) {
    return false;
  }
  try {
    InsertEdge(from, to, trans);
    return true;
  } catch (const StructureViolationError&) {
    // The edge would break the tree. Any other failure, a lack of memory
    // included, is not a refusal and leaves as the exception it is.
    return false;
  }
}

template <typename State, typename Transition, typename StateIndexer>
bool Tree<State, Transition, StateIndexer>::IsValidTree() const {
  if (GraphType::vertex_map_.empty()) return true;

  // The root has no parent and every other vertex has exactly one
  const Vertex* root = RootVertexPtr();
  for (auto it = this->vertex_begin(); it != this->vertex_end(); ++it) {
    if (&(*it) == root) {
      if (!it->vertices_from.empty()) return false;
    } else {
      if (it->vertices_from.size() != 1) return false;
    }
  }

  // A walk over the edges from the root meets each vertex of a tree once.
  // A second meeting means a cycle, or two edges into one vertex. A vertex
  // the walk never meets is in a detached branch, or in a cycle the root
  // does not reach, whose vertices each have their one parent.
  return LevelsBelowRoot() >= 0 && IsConnected();
}

template <typename State, typename Transition, typename StateIndexer>
int32_t Tree<State, Transition, StateIndexer>::GetTreeHeight() const {
  return LevelsBelowRoot();
}

template <typename State, typename Transition, typename StateIndexer>
int32_t Tree<State, Transition, StateIndexer>::LevelsBelowRoot() const {
  const Vertex* root = RootVertexPtr();
  if (root == nullptr) return 0;

  // Breadth first, on a queue of its own: a chain of any length costs
  // memory, not call stack.
  std::unordered_set<const Vertex*> met;
  std::queue<std::pair<const Vertex*, int32_t>> queue;
  queue.push(std::make_pair(root, int32_t{0}));
  met.insert(root);
  int32_t height = 0;
  while (!queue.empty()) {
    const Vertex* vertex = queue.front().first;
    const int32_t depth = queue.front().second;
    queue.pop();
    height = (std::max)(height, depth);
    for (const auto& edge : vertex->edges_to) {
      if (!met.insert(edge.dst).second) return -1;
      queue.push(std::make_pair(static_cast<const Vertex*>(edge.dst), depth + 1));
    }
  }
  return height;
}

template <typename State, typename Transition, typename StateIndexer>
std::vector<typename Tree<State, Transition, StateIndexer>::const_vertex_iterator>
Tree<State, Transition, StateIndexer>::GetLeafNodes() const {
  std::vector<const_vertex_iterator> leaves;
  
  for (auto it = this->vertex_begin(); it != this->vertex_end(); ++it) {
    if (it->edges_to.empty()) {
      leaves.push_back(it);
    }
  }
  
  return leaves;
}

template <typename State, typename Transition, typename StateIndexer>
std::vector<typename Tree<State, Transition, StateIndexer>::const_vertex_iterator>
Tree<State, Transition, StateIndexer>::GetChildren(int64_t vertex_id) const {
  std::vector<const_vertex_iterator> children;

  auto vtx = this->FindVertex(vertex_id);
  if (vtx != this->vertex_end()) {
    for (const auto& edge : vtx->edges_to) {
      // edge.dst is now Vertex*, convert back to iterator
      children.push_back(GraphType::FindVertex(edge.dst->vertex_id));
    }
  }

  return children;
}

template <typename State, typename Transition, typename StateIndexer>
size_t Tree<State, Transition, StateIndexer>::GetSubtreeSize(int64_t vertex_id) const {
  auto vtx = this->FindVertex(vertex_id);
  if (vtx == this->vertex_end()) return 0;

  size_t count = 1; // Count the root of the subtree
  // Use Vertex* pointers for BFS traversal
  std::queue<const Vertex*> queue;
  queue.push(&(*vtx));

  std::unordered_set<int64_t> visited;
  visited.insert(vtx->vertex_id);

  while (!queue.empty()) {
    const Vertex* node = queue.front();
    queue.pop();

    for (const auto& edge : node->edges_to) {
      if (visited.find(edge.dst->vertex_id) == visited.end()) {
        count++;
        queue.push(edge.dst);
        visited.insert(edge.dst->vertex_id);
      }
    }
  }

  return count;
}

template <typename State, typename Transition, typename StateIndexer>
bool Tree<State, Transition, StateIndexer>::IsConnected() const {
  if (GraphType::vertex_map_.empty()) return true;
  const Vertex* root = RootVertexPtr();
  if (root == nullptr) return false;

  // Count reachable vertices from root
  size_t reachable = GetSubtreeSize(root->vertex_id);
  
  // Check if all vertices are reachable
  return reachable == GraphType::vertex_map_.size();
}
}  // namespace xmotion

#endif  // XMOTION_GRAPH_IMPL_TREE_IMPL_HPP
