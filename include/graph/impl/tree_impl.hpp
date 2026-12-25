/*
 * tree_impl.hpp
 *
 * Created on: Dec 30, 2018 07:36
 * Description:
 *
 * Copyright (c) 2018 Ruixiang Du (rdu)
 */

#ifndef TREE_IMPL_HPP
#define TREE_IMPL_HPP

#include <string>
#include <tuple>
#include <type_traits>
#include <queue>
#include <unordered_set>
#include <vector>
#include <functional>
#include <algorithm>
#include "graph/exceptions.hpp"

namespace xmotion {
template <typename State, typename Transition, typename StateIndexer>
typename Tree<State, Transition, StateIndexer>::vertex_iterator
Tree<State, Transition, StateIndexer>::AddRoot(State state) {
  // only add root vertex if tree is empty
  if (!TreeType::vertex_map_.empty()) return TreeType::vertex_end();
  auto root = TreeType::ObtainVertexFromVertexMap(state);
  has_root_ = true;
  root_id_ = root->vertex_id;
  return root;
}

template <typename State, typename Transition, typename StateIndexer>
int32_t Tree<State, Transition, StateIndexer>::GetVertexDepth(
    int64_t state_id) {
  auto vtx = TreeType::FindVertex(state_id);

  if (vtx == TreeType::vertex_end()) return -1;

  // A path to the root has fewer edges than the tree has vertices. More
  // steps than that mean the parent links form a cycle, which only a change
  // made through a Graph reference can create.
  const int64_t vertex_count = static_cast<int64_t>(TreeType::GetVertexCount());
  int32_t depth = 0;
  const Vertex* current = &(*vtx);
  while (!current->vertices_from.empty()) {
    if (depth >= vertex_count) return -1;
    ++depth;
    current = current->vertices_from.front();
  }
  return depth;
}

template <typename State, typename Transition, typename StateIndexer>
typename Tree<State, Transition, StateIndexer>::vertex_iterator
Tree<State, Transition, StateIndexer>::GetParentVertex(int64_t state_id) {
  auto vtx = TreeType::FindVertex(state_id);

  if (vtx == TreeType::vertex_end()) {
    throw ElementNotFoundError("Vertex", state_id);
  }
  if (vtx->vertices_from.size() > 1) {
    throw StructureViolationError("single-parent",
                                  "Vertex with state_id " + std::to_string(state_id) +
                                  " has " + std::to_string(vtx->vertices_from.size()) +
                                  " parents (expected at most 1)");
  }

  if (&(*vtx) == RootVertexPtr())
    return TreeType::vertex_end();
  else {
    // vertices_from now stores Vertex*, convert back to iterator
    Vertex* parent_ptr = vtx->vertices_from.front();
    return TreeType::FindVertex(parent_ptr->vertex_id);
  }
}

template <typename State, typename Transition, typename StateIndexer>
void Tree<State, Transition, StateIndexer>::RemoveSubtree(int64_t state_id) {
  auto vtx = TreeType::FindVertex(state_id);

  // remove if specified vertex exists
  if (vtx != TreeType::vertex_end()) {
    Vertex* vtx_ptr = &(*vtx);

    // remove from other vertices that connect to the vertex to be deleted
    // vertices_from now stores Vertex* pointers
    for (auto* parent_vertex : vtx->vertices_from) {
      auto vtx_id = vtx_ptr->vertex_id;
      parent_vertex->edges_to.erase(
          std::remove_if(parent_vertex->edges_to.begin(), parent_vertex->edges_to.end(),
                         [vtx_id](const Edge& edge) { return edge.dst->vertex_id == vtx_id; }),
          parent_vertex->edges_to.end());
    }

    // remove all subsequent vertices
    // iterate through all vertices of the subtree using local visited tracking
    // for thread safety (instead of using deprecated vertex is_checked field)
    std::unordered_set<int64_t> visited;
    std::vector<int64_t> child_vertex_ids;
    std::queue<Vertex*> queue;

    queue.push(vtx_ptr);
    visited.insert(vtx_ptr->vertex_id);

    while (!queue.empty()) {
      auto* node = queue.front();
      child_vertex_ids.push_back(node->vertex_id);

      for (auto& edge : node->edges_to) {
        if (visited.find(edge.dst->vertex_id) == visited.end()) {
          queue.push(edge.dst);
          visited.insert(edge.dst->vertex_id);
        }
      }
      queue.pop();
    }

    for (auto vertex_id : child_vertex_ids) {
      // remove from vertex map - unique_ptr handles cleanup automatically
      TreeType::vertex_map_.erase(vertex_id);
    }
  }
}

template <typename State, typename Transition, typename StateIndexer>
void Tree<State, Transition, StateIndexer>::AddEdge(State sstate, State dstate,
                                                    Transition trans) {
  // The root may have been removed since it was set. Forget it before this
  // call adds vertices, so that a new vertex with its id is not taken for it.
  if (RootVertexPtr() == nullptr) has_root_ = false;

  const int64_t src_id = TreeType::GetStateIndex(sstate);
  const int64_t dst_id = TreeType::GetStateIndex(dstate);
  Vertex* src = GetVertex(src_id);  // nullptr: the edge adds this vertex
  Vertex* dst = GetVertex(dst_id);

  // update transition if edge already exists
  if (src != nullptr && dst != nullptr) {
    auto it = src->FindEdge(dstate);
    if (it != src->edge_end()) {
      it->cost = trans;
      return;
    }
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
    // in case the structure was changed through the Graph base class.
    std::size_t steps = 0;
    for (const Vertex* v = src; v != nullptr;
         v = v->vertices_from.empty() ? nullptr : v->vertices_from.front()) {
      if (v == dst || ++steps > TreeType::vertex_map_.size()) {
        throw StructureViolationError(
            "no-cycle", "An edge from vertex " + std::to_string(src_id) +
                            " to vertex " + std::to_string(dst_id) +
                            " would close a cycle");
      }
      src_top = v;
    }
  }

  const bool tree_empty = TreeType::vertex_map_.empty();
  const bool dst_is_root = dst != nullptr && dst == RootVertexPtr();

  auto src_vertex_it = TreeType::ObtainVertexFromVertexMap(sstate);
  auto dst_vertex_it = TreeType::ObtainVertexFromVertexMap(dstate);

  // The first edge makes its source the root. An edge into the root moves
  // the root to the top of the source's branch, which is the source itself
  // when the edge adds it.
  if (tree_empty || dst_is_root) {
    has_root_ = true;
    root_id_ = (src_top != nullptr) ? src_top->vertex_id
                                    : src_vertex_it->vertex_id;
  }

  // Use stable Vertex* pointers instead of iterators
  Vertex* src_vertex_ptr = &(*src_vertex_it);
  Vertex* dst_vertex_ptr = &(*dst_vertex_it);

  dst_vertex_ptr->vertices_from.push_back(src_vertex_ptr);
  src_vertex_ptr->edges_to.emplace_back(src_vertex_ptr, dst_vertex_ptr, trans);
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
  if (TreeType::FindVertex(from) == TreeType::vertex_end() ||
      TreeType::FindVertex(to) == TreeType::vertex_end()) {
    return false;
  }
  try {
    AddEdge(from, to, trans);
    return true;
  } catch (...) {
    return false;
  }
}

template <typename State, typename Transition, typename StateIndexer>
void Tree<State, Transition, StateIndexer>::ClearAll() noexcept {
  TreeType::vertex_map_.clear();  // unique_ptr handles cleanup automatically
}

template <typename State, typename Transition, typename StateIndexer>
bool Tree<State, Transition, StateIndexer>::HasEdge(State from, State to) const {
  auto src_vertex = TreeType::FindVertex(from);
  if (src_vertex == TreeType::vertex_end()) return false;
  
  auto edge = src_vertex->FindEdge(to);
  return edge != src_vertex->edge_end();
}

template <typename State, typename Transition, typename StateIndexer>
Transition Tree<State, Transition, StateIndexer>::GetEdgeWeight(State from, State to) const {
  auto src_vertex = TreeType::FindVertex(from);
  if (src_vertex == TreeType::vertex_end()) return Transition{};
  
  auto edge = src_vertex->FindEdge(to);
  if (edge != src_vertex->edge_end()) {
    return edge->cost;
  }
  return Transition{};
}

template <typename State, typename Transition, typename StateIndexer>
size_t Tree<State, Transition, StateIndexer>::GetEdgeCount() const noexcept {
  size_t count = 0;
  for (auto it = TreeType::vertex_begin(); it != TreeType::vertex_end(); ++it) {
    count += it->edges_to.size();
  }
  return count;
}

template <typename State, typename Transition, typename StateIndexer>
typename Tree<State, Transition, StateIndexer>::Vertex*
Tree<State, Transition, StateIndexer>::GetVertex(int64_t vertex_id) {
  auto iter = TreeType::vertex_map_.find(vertex_id);
  if (iter != TreeType::vertex_map_.end()) {
    return iter->second.get();
  }
  return nullptr;
}

template <typename State, typename Transition, typename StateIndexer>
const typename Tree<State, Transition, StateIndexer>::Vertex*
Tree<State, Transition, StateIndexer>::GetVertex(int64_t vertex_id) const {
  auto iter = TreeType::vertex_map_.find(vertex_id);
  if (iter != TreeType::vertex_map_.end()) {
    return iter->second.get();
  }
  return nullptr;
}

template <typename State, typename Transition, typename StateIndexer>
bool Tree<State, Transition, StateIndexer>::IsValidTree() const {
  if (TreeType::vertex_map_.empty()) return true;

  // Check that all vertices (except root) have exactly one parent
  const Vertex* root = RootVertexPtr();
  for (auto it = this->vertex_begin(); it != this->vertex_end(); ++it) {
    if (&(*it) == root) {
      if (!it->vertices_from.empty()) return false; // Root should have no parents
    } else {
      if (it->vertices_from.size() != 1) return false; // Non-root should have exactly one parent
    }
  }

  // Check for cycles using DFS with Vertex* pointers
  std::unordered_set<int64_t> visited;
  std::unordered_set<int64_t> rec_stack;

  std::function<bool(const Vertex*)> has_cycle = [&](const Vertex* v) -> bool {
    visited.insert(v->vertex_id);
    rec_stack.insert(v->vertex_id);

    for (const auto& edge : v->edges_to) {
      if (rec_stack.find(edge.dst->vertex_id) != rec_stack.end()) {
        return true; // Found a cycle
      }
      if (visited.find(edge.dst->vertex_id) == visited.end()) {
        if (has_cycle(edge.dst)) return true;
      }
    }

    rec_stack.erase(v->vertex_id);
    return false;
  };

  if (root != nullptr && has_cycle(root)) {
    return false;
  }

  return true;
}

template <typename State, typename Transition, typename StateIndexer>
int32_t Tree<State, Transition, StateIndexer>::GetTreeHeight() const {
  const Vertex* root = RootVertexPtr();
  if (root == nullptr) return 0;

  // Use Vertex* pointers for recursion
  std::function<int32_t(const Vertex*)> get_height = [&](const Vertex* v) -> int32_t {
    if (v->edges_to.empty()) return 0; // Leaf node

    int32_t max_height = 0;
    for (const auto& edge : v->edges_to) {
      max_height = std::max(max_height, get_height(edge.dst));
    }
    return max_height + 1;
  };

  return get_height(root);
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
      children.push_back(TreeType::FindVertex(edge.dst->vertex_id));
    }
  }

  return children;
}

template <typename State, typename Transition, typename StateIndexer>
size_t Tree<State, Transition, StateIndexer>::GetSubtreeSize(int64_t vertex_id) const {
  auto vtx = this->FindVertex(vertex_id);
  if (vtx == this->vertex_end()) return 0;

  size_t size = 1; // Count the root of the subtree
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
        size++;
        queue.push(edge.dst);
        visited.insert(edge.dst->vertex_id);
      }
    }
  }

  return size;
}

template <typename State, typename Transition, typename StateIndexer>
bool Tree<State, Transition, StateIndexer>::IsConnected() const {
  if (TreeType::vertex_map_.empty()) return true;
  const Vertex* root = RootVertexPtr();
  if (root == nullptr) return false;

  // Count reachable vertices from root
  size_t reachable = GetSubtreeSize(root->vertex_id);
  
  // Check if all vertices are reachable
  return reachable == TreeType::vertex_map_.size();
}
}  // namespace xmotion

#endif /* TREE_IMPL_HPP */
