/*
 * graph_impl.hpp
 *
 * Created on: Sep 04, 2018 01:56
 * Description:
 *
 * Copyright (c) 2018 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_IMPL_GRAPH_IMPL_HPP
#define XMOTION_GRAPH_IMPL_GRAPH_IMPL_HPP

#include <type_traits>
#include <memory>

namespace xmotion {

/*---------------------------------------------------------------------------------*/
/*                         Iterator Implementations                               */
/*---------------------------------------------------------------------------------*/

// const_vertex_iterator implementations
template <typename State, typename Transition, typename StateIndexer>
const typename Graph<State, Transition, StateIndexer>::Vertex*
Graph<State, Transition, StateIndexer>::const_vertex_iterator::operator->() const {
  return iter_->second.get();
}

template <typename State, typename Transition, typename StateIndexer>
const typename Graph<State, Transition, StateIndexer>::Vertex&
Graph<State, Transition, StateIndexer>::const_vertex_iterator::operator*() const {
  return *(iter_->second.get());
}

// vertex_iterator implementations
template <typename State, typename Transition, typename StateIndexer>
typename Graph<State, Transition, StateIndexer>::Vertex*
Graph<State, Transition, StateIndexer>::vertex_iterator::operator->() const {
  return iter_->second.get();
}

template <typename State, typename Transition, typename StateIndexer>
typename Graph<State, Transition, StateIndexer>::Vertex&
Graph<State, Transition, StateIndexer>::vertex_iterator::operator*() const {
  return *(iter_->second.get());
}

template <typename State, typename Transition, typename StateIndexer>
size_t Graph<State, Transition, StateIndexer>::vertex_iterator::Hash::operator()(
    const vertex_iterator& iter) const {
  return std::hash<int64_t>()(iter->vertex_id);
}

template <typename State, typename Transition, typename StateIndexer>
bool Graph<State, Transition, StateIndexer>::vertex_iterator::Equal::operator()(
    const vertex_iterator& a, const vertex_iterator& b) const {
  return a->vertex_id == b->vertex_id;
}

/*---------------------------------------------------------------------------------*/
/*                         Graph Class Implementations                            */
/*---------------------------------------------------------------------------------*/
template <typename State, typename Transition, typename StateIndexer>
Graph<State, Transition, StateIndexer>::Graph(
    const Graph<State, Transition, StateIndexer> &other) {
  ReserveForMore(other.vertex_map_.size());
  // Every vertex comes first, so that an edge finds both of its own
  for (auto& pair : other.vertex_map_) {
    State state = pair.second->state;
    ObtainVertexById(state, pair.first);
  }
  // No edge is looked for: `other` holds none twice
  for (auto& pair : other.vertex_map_) {
    Vertex* const src = vertex_map_.at(pair.first).get();
    for (auto& edge : pair.second->edges_to) {
      LinkVertices(src, vertex_map_.at(edge.dst->vertex_id).get(), edge.cost);
    }
  }
}

template <typename State, typename Transition, typename StateIndexer>
Graph<State, Transition, StateIndexer>::Graph(
    Graph<State, Transition, StateIndexer> &&other) noexcept {
  vertex_map_ = std::move(other.vertex_map_);
}

template <typename State, typename Transition, typename StateIndexer>
Graph<State, Transition, StateIndexer>
    &Graph<State, Transition, StateIndexer>::operator=(
        const Graph<State, Transition, StateIndexer> &other) {
  if (this != &other) {
    Graph<State, Transition, StateIndexer> temp(other);
    this->swap(temp);
  }
  return *this;
}

template <typename State, typename Transition, typename StateIndexer>
Graph<State, Transition, StateIndexer>
    &Graph<State, Transition, StateIndexer>::operator=(
        Graph<State, Transition, StateIndexer> &&other) noexcept {
  std::swap(vertex_map_, other.vertex_map_);
  return *this;
}

template <typename State, typename Transition, typename StateIndexer>
void Graph<State, Transition, StateIndexer>::swap(Graph& other) noexcept {
  vertex_map_.swap(other.vertex_map_);
}

template <typename State, typename Transition, typename StateIndexer>
Graph<State, Transition, StateIndexer>::~Graph() {
  // unique_ptr automatically handles cleanup - no manual delete needed
};

template <typename State, typename Transition, typename StateIndexer>
typename Graph<State, Transition, StateIndexer>::vertex_iterator
Graph<State, Transition, StateIndexer>::AddVertex(State state) {
  const int64_t state_id = GetStateIndex(state);
  return ObtainVertexById(state, state_id);
}

template <typename State, typename Transition, typename StateIndexer>
void Graph<State, Transition, StateIndexer>::RemoveVertex(int64_t state_id) {
  auto it = vertex_map_.find(state_id);

  // remove if specified vertex exists
  if (it != vertex_map_.end()) {
    Vertex* vtx_ptr = it->second.get();

    // remove upstream connections
    // e.g. other vertices that connect to the vertex to be deleted
    for (auto* incoming_vertex : vtx_ptr->vertices_from) {
      // Remove edges from incoming_vertex that point to vtx_ptr
      auto vtx_id = vtx_ptr->vertex_id;
      incoming_vertex->edges_to.remove_if([vtx_id](const Edge& edge) {
        return edge.dst->vertex_id == vtx_id;
      });
    }

    // remove downstream connections
    // e.g. other vertices that are connected by the vertex to be deleted
    for (auto& edge : vtx_ptr->edges_to) {
      Vertex* target_vertex = edge.dst;
      // Remove vtx_ptr from target's incoming list
      target_vertex->vertices_from.remove(vtx_ptr);
    }

    // remove from vertex map - unique_ptr handles cleanup automatically
    vertex_map_.erase(it);
  }
}

template <typename State, typename Transition, typename StateIndexer>
void Graph<State, Transition, StateIndexer>::AddEdge(State sstate, State dstate,
                                                     Transition trans) {
  const int64_t src_id = GetStateIndex(sstate);
  const int64_t dst_id = GetStateIndex(dstate);
  InsertEdge(sstate, src_id, dstate, dst_id, trans);
}

template <typename State, typename Transition, typename StateIndexer>
bool Graph<State, Transition, StateIndexer>::InsertEdge(
    State& sstate, int64_t src_id, State& dstate, int64_t dst_id,
    Transition& trans) {
  // An edge that exists takes the new cost
  if (Edge* existing = FindEdgeById(src_id, dst_id)) {
    existing->cost = trans;
    return false;
  }
  AppendEdge(sstate, src_id, dstate, dst_id, trans);
  return true;
}

template <typename State, typename Transition, typename StateIndexer>
void Graph<State, Transition, StateIndexer>::AppendEdge(
    State& sstate, int64_t src_id, State& dstate, int64_t dst_id,
    Transition& trans) {
  const bool src_is_new = vertex_map_.find(src_id) == vertex_map_.end();
  const bool dst_is_new =
      src_id != dst_id && vertex_map_.find(dst_id) == vertex_map_.end();

  // Whatever fails from here on, the vertices and the edge this call added
  // are taken out again before the exception leaves.
  try {
    // A Vertex* stays valid when the map rehashes; an iterator does not
    Vertex* src = &(*ObtainVertexById(sstate, src_id));
    Vertex* dst = &(*ObtainVertexById(dstate, dst_id));
    LinkVertices(src, dst, trans);
  } catch (...) {
    if (dst_is_new) vertex_map_.erase(dst_id);
    if (src_is_new) vertex_map_.erase(src_id);
    throw;
  }
}

template <typename State, typename Transition, typename StateIndexer>
void Graph<State, Transition, StateIndexer>::LinkVertices(Vertex* src,
                                                          Vertex* dst,
                                                          Transition& trans) {
  static_assert(storage_checks::IsAlignedWhenAllocated<Transition>::value,
                "xmotion::Graph: a Transition aligned more strictly than "
                "std::max_align_t needs aligned allocation, which C++17 "
                "has: without it the object would be stored misaligned. "
                "Define XMOTION_GRAPH_ALLOCATION_IS_ALIGNED if the "
                "program's own operator new aligns for it");
  src->edges_to.emplace_back(src, dst, trans);
  try {
    dst->vertices_from.push_back(src);
  } catch (...) {
    src->edges_to.pop_back();
    throw;
  }
}

template <typename State, typename Transition, typename StateIndexer>
typename Graph<State, Transition, StateIndexer>::Edge*
Graph<State, Transition, StateIndexer>::FindEdgeById(int64_t src_id,
                                                      int64_t dst_id) noexcept {
  auto src = vertex_map_.find(src_id);
  if (src == vertex_map_.end()) return nullptr;
  // No edge leads to an absent vertex. Without this test, adding a vertex
  // below one of many edges would scan them all.
  if (vertex_map_.find(dst_id) == vertex_map_.end()) return nullptr;
  for (auto& edge : src->second->edges_to) {
    if (edge.dst->vertex_id == dst_id) return &edge;
  }
  return nullptr;
}

template <typename State, typename Transition, typename StateIndexer>
bool Graph<State, Transition, StateIndexer>::RemoveEdgeById(
    int64_t src_id, int64_t dst_id) noexcept {
  auto src = vertex_map_.find(src_id);
  if (src == vertex_map_.end()) return false;
  // As in FindEdgeById()
  if (vertex_map_.find(dst_id) == vertex_map_.end()) return false;
  Vertex* src_vertex = src->second.get();
  for (auto it = src_vertex->edges_to.begin(); it != src_vertex->edges_to.end();
       ++it) {
    if (it->dst->vertex_id == dst_id) {
      Vertex* dst_vertex = it->dst;
      src_vertex->edges_to.erase(it);
      dst_vertex->vertices_from.remove(src_vertex);
      return true;
    }
  }
  return false;
}

template <typename State, typename Transition, typename StateIndexer>
bool Graph<State, Transition, StateIndexer>::RemoveEdge(State sstate,
                                                        State dstate) {
  return RemoveEdgeById(GetStateIndex(sstate), GetStateIndex(dstate));
}

template <typename State, typename Transition, typename StateIndexer>
void Graph<State, Transition, StateIndexer>::AddUndirectedEdge(
    State sstate, State dstate, Transition trans) {
  const int64_t src_id = GetStateIndex(sstate);
  const int64_t dst_id = GetStateIndex(dstate);
  InsertUndirectedEdge(sstate, src_id, dstate, dst_id, trans);
}

template <typename State, typename Transition, typename StateIndexer>
bool Graph<State, Transition, StateIndexer>::InsertUndirectedEdge(
    State& sstate, int64_t src_id, State& dstate, int64_t dst_id,
    Transition& trans) {
  // Each direction is looked for once, before a vertex is added: after that
  // an edge to a new vertex would be looked for in the whole list of a
  // vertex with many edges
  Edge* const forward = FindEdgeById(src_id, dst_id);
  Edge* const backward = FindEdgeById(dst_id, src_id);

  // An edge that is missing is added before an edge that exists takes its
  // new cost. If the second step fails, the first is an added edge, which
  // can be taken out again; a cost that was overwritten could not be put
  // back.
  if (forward != nullptr) {
    if (backward == nullptr) AppendEdge(dstate, dst_id, sstate, src_id, trans);
    try {
      forward->cost = trans;
      if (backward != nullptr) backward->cost = trans;
    } catch (...) {
      if (backward == nullptr) RemoveEdgeById(dst_id, src_id);
      throw;
    }
    return false;
  }

  // The first of the two edges adds the vertices that are missing and
  // moves their states into them. The second finds both vertices and reads
  // no state.
  const bool src_is_new = vertex_map_.find(src_id) == vertex_map_.end();
  const bool dst_is_new =
      src_id != dst_id && vertex_map_.find(dst_id) == vertex_map_.end();
  AppendEdge(sstate, src_id, dstate, dst_id, trans);
  try {
    if (backward != nullptr) {
      backward->cost = trans;
    } else if (src_id != dst_id) {
      // An edge from a vertex to itself is one edge, not a pair
      AppendEdge(dstate, dst_id, sstate, src_id, trans);
    }
  } catch (...) {
    RemoveEdgeById(src_id, dst_id);
    if (dst_is_new) vertex_map_.erase(dst_id);
    if (src_is_new) vertex_map_.erase(src_id);
    throw;
  }
  return backward == nullptr;
}

template <typename State, typename Transition, typename StateIndexer>
std::size_t Graph<State, Transition, StateIndexer>::RemoveUndirectedEdge(
    State sstate, State dstate) {
  const int64_t src_id = GetStateIndex(sstate);
  const int64_t dst_id = GetStateIndex(dstate);
  // An edge from a vertex to itself is one edge, not a pair
  if (src_id == dst_id) return RemoveEdgeById(src_id, dst_id) ? 1 : 0;

  const std::size_t forward = RemoveEdgeById(src_id, dst_id) ? 1 : 0;
  const std::size_t backward = RemoveEdgeById(dst_id, src_id) ? 1 : 0;
  return forward + backward;
}

template <typename State, typename Transition, typename StateIndexer>
std::vector<typename Graph<State, Transition, StateIndexer>::edge_iterator>
Graph<State, Transition, StateIndexer>::GetAllEdges() {
  std::vector<edge_iterator> edges;
  for (auto &vertex_pair : vertex_map_) {
    Vertex& vertex = *vertex_pair.second;
    for (auto it = vertex.edge_begin(); it != vertex.edge_end(); ++it)
      edges.push_back(it);
  }
  return edges;
}

template <typename State, typename Transition, typename StateIndexer>
std::vector<
    typename Graph<State, Transition, StateIndexer>::const_edge_iterator>
Graph<State, Transition, StateIndexer>::GetAllEdges() const {
  std::vector<const_edge_iterator> edges;
  for (const auto &vertex_pair : vertex_map_) {
    // The vertex as const, so that its edge iterators are const ones
    const Vertex& vertex = *vertex_pair.second;
    for (auto it = vertex.edge_begin(); it != vertex.edge_end(); ++it)
      edges.push_back(it);
  }
  return edges;
}

template <typename State, typename Transition, typename StateIndexer>
void Graph<State, Transition, StateIndexer>::ClearAll() noexcept {
  vertex_map_.clear();  // unique_ptr automatically handles cleanup
}

template <typename State, typename Transition, typename StateIndexer>
typename Graph<State, Transition, StateIndexer>::vertex_iterator
Graph<State, Transition, StateIndexer>::ObtainVertexFromVertexMap(State state) {
  const int64_t state_id = GetStateIndex(state);
  return ObtainVertexById(state, state_id);
}

template <typename State, typename Transition, typename StateIndexer>
typename Graph<State, Transition, StateIndexer>::vertex_iterator
Graph<State, Transition, StateIndexer>::ObtainVertexById(State& state,
                                                         int64_t state_id) {
  auto it = vertex_map_.find(state_id);

  if (it == vertex_map_.end()) {
    static_assert(storage_checks::IsAlignedWhenAllocated<State>::value,
                  "xmotion::Graph: a State aligned more strictly than "
                  "std::max_align_t needs aligned allocation, which C++17 "
                  "has: without it the object would be stored misaligned. "
                  "Define XMOTION_GRAPH_ALLOCATION_IS_ALIGNED if the "
                  "program's own operator new aligns for it");
    // A vertex holds an indexer too
    static_assert(storage_checks::IsAlignedWhenAllocated<StateIndexer>::value,
                  "xmotion::Graph: a StateIndexer aligned more strictly than "
                  "std::max_align_t needs aligned allocation, which C++17 "
                  "has: without it the object would be stored misaligned. "
                  "Define XMOTION_GRAPH_ALLOCATION_IS_ALIGNED if the "
                  "program's own operator new aligns for it");
    // Exception-safe vertex creation using unique_ptr with move semantics
    std::unique_ptr<Vertex> new_vertex(new Vertex(std::move(state), state_id));
    auto result = vertex_map_.insert(std::make_pair(state_id, std::move(new_vertex)));
    return vertex_iterator(result.first);
  }

  return vertex_iterator(it);
}

/*---------------------------------------------------------------------------------*/
/*                     API Polish - Convenience Methods Implementation            */
/*---------------------------------------------------------------------------------*/

// Vertex Information Access Methods
template <typename State, typename Transition, typename StateIndexer>
bool Graph<State, Transition, StateIndexer>::HasVertex(int64_t vertex_id) const {
  return vertex_map_.find(vertex_id) != vertex_map_.end();
}

template <typename State, typename Transition, typename StateIndexer>
size_t Graph<State, Transition, StateIndexer>::GetVertexDegree(int64_t vertex_id) const {
  return GetInDegree(vertex_id) + GetOutDegree(vertex_id);
}

template <typename State, typename Transition, typename StateIndexer>
size_t Graph<State, Transition, StateIndexer>::GetInDegree(int64_t vertex_id) const {
  auto it = FindVertex(vertex_id);
  if (it != vertex_end()) {
    return it->vertices_from.size();
  }
  return 0;
}

template <typename State, typename Transition, typename StateIndexer>
size_t Graph<State, Transition, StateIndexer>::GetOutDegree(int64_t vertex_id) const {
  auto it = FindVertex(vertex_id);
  if (it != vertex_end()) {
    return it->edges_to.size();
  }
  return 0;
}

template <typename State, typename Transition, typename StateIndexer>
std::vector<State> Graph<State, Transition, StateIndexer>::GetNeighbors(int64_t vertex_id) const {
  std::vector<State> neighbors;
  auto it = FindVertex(vertex_id);
  if (it != vertex_end()) {
    for (const auto& edge : it->edges_to) {
      neighbors.push_back(edge.dst->state);
    }
  }
  return neighbors;
}

// Edge Query Methods
template <typename State, typename Transition, typename StateIndexer>
bool Graph<State, Transition, StateIndexer>::HasEdge(State from, State to) const {
  auto from_it = FindVertex(from);
  if (from_it == vertex_end()) {
    return false;
  }
  
  int64_t to_id = GetStateIndex(to);
  for (const auto& edge : from_it->edges_to) {
    if (edge.dst->vertex_id == to_id) {
      return true;
    }
  }
  return false;
}

template <typename State, typename Transition, typename StateIndexer>
Transition Graph<State, Transition, StateIndexer>::GetEdgeWeight(State from, State to) const {
  const int64_t from_id = GetStateIndex(from);
  const int64_t to_id = GetStateIndex(to);
  const auto from_it = vertex_map_.find(from_id);
  if (from_it != vertex_map_.end()) {
    for (const auto& edge : from_it->second->edges_to) {
      if (edge.dst->vertex_id == to_id) {
        return edge.cost;
      }
    }
  }
  // A cost of Transition{} here would read as an edge of cost 0
  throw ElementNotFoundError(
      "Edge", "from vertex " + std::to_string(from_id) + " to vertex " +
                  std::to_string(to_id));
}

template <typename State, typename Transition, typename StateIndexer>
size_t Graph<State, Transition, StateIndexer>::GetEdgeCount() const noexcept {
  size_t count = 0;
  for (const auto& pair : vertex_map_) {
    count += pair.second->edges_to.size();
  }
  return count;
}

// Safe Vertex Access Methods
template <typename State, typename Transition, typename StateIndexer>
typename Graph<State, Transition, StateIndexer>::Vertex* 
Graph<State, Transition, StateIndexer>::GetVertex(int64_t vertex_id) {
  auto it = vertex_map_.find(vertex_id);
  if (it != vertex_map_.end()) {
    return it->second.get();
  }
  return nullptr;
}

template <typename State, typename Transition, typename StateIndexer>
const typename Graph<State, Transition, StateIndexer>::Vertex* 
Graph<State, Transition, StateIndexer>::GetVertex(int64_t vertex_id) const {
  auto it = vertex_map_.find(vertex_id);
  if (it != vertex_map_.end()) {
    return it->second.get();
  }
  return nullptr;
}

// Batch Operations
template <typename State, typename Transition, typename StateIndexer>
void Graph<State, Transition, StateIndexer>::ReserveForMore(std::size_t added) {
  const std::size_t size = vertex_map_.size();
  const std::size_t needed = size + added;
  // reserve() may make the table smaller, and undo a call of the caller's
  if (static_cast<float>(needed) <=
      static_cast<float>(vertex_map_.bucket_count()) *
          vertex_map_.max_load_factor()) {
    return;
  }
  // At least twice the size, so that many small batches rehash seldom
  vertex_map_.reserve(needed < 2 * size ? 2 * size : needed);
}

template <typename State, typename Transition, typename StateIndexer>
void Graph<State, Transition, StateIndexer>::AddVertices(const std::vector<State>& states) {
  ReserveForMore(states.size());
  for (const auto& state : states) {
    AddVertex(state);
  }
}

template <typename State, typename Transition, typename StateIndexer>
void Graph<State, Transition, StateIndexer>::AddEdges(
    const std::vector<std::tuple<State, State, Transition>>& edges) {
  // Each edge may add both of its vertices
  ReserveForMore(edges.size() * 2);
  for (const auto& edge : edges) {
    AddEdge(std::get<0>(edge), std::get<1>(edge), std::get<2>(edge));
  }
}

template <typename State, typename Transition, typename StateIndexer>
void Graph<State, Transition, StateIndexer>::RemoveVertices(const std::vector<State>& states) {
  for (const auto& state : states) {
    RemoveVertex(state);
  }
}

/*---------------------------------------------------------------------------------*/
/*                 Standardized Return Types Implementation                        */
/*---------------------------------------------------------------------------------*/

// Consistent Add Operations
template <typename State, typename Transition, typename StateIndexer>
std::pair<typename Graph<State, Transition, StateIndexer>::vertex_iterator, bool>
Graph<State, Transition, StateIndexer>::AddVertexWithResult(State state) {
  int64_t state_id = GetStateIndex(state);
  auto it = vertex_map_.find(state_id);
  
  if (it == vertex_map_.end()) {
    // Vertex doesn't exist, add it
    auto vertex_it = AddVertex(state);
    return std::make_pair(vertex_it, true);
  } else {
    // Vertex already exists
    return std::make_pair(vertex_iterator(it), false);
  }
}

template <typename State, typename Transition, typename StateIndexer>
bool Graph<State, Transition, StateIndexer>::AddEdgeWithResult(State from, State to, Transition trans) {
  // As std::map::insert_or_assign: AddEdge() does the work, and the result
  // says whether the edge was new
  const int64_t from_id = GetStateIndex(from);
  const int64_t to_id = GetStateIndex(to);
  return InsertEdge(from, from_id, to, to_id, trans);
}

template <typename State, typename Transition, typename StateIndexer>
bool Graph<State, Transition, StateIndexer>::AddUndirectedEdgeWithResult(State from, State to, Transition trans) {
  const int64_t from_id = GetStateIndex(from);
  const int64_t to_id = GetStateIndex(to);
  // New only if the graph held neither direction
  return InsertUndirectedEdge(from, from_id, to, to_id, trans);
}

// Consistent Remove Operations
template <typename State, typename Transition, typename StateIndexer>
bool Graph<State, Transition, StateIndexer>::RemoveVertexWithResult(int64_t vertex_id) {
  auto it = vertex_map_.find(vertex_id);
  
  if (it == vertex_map_.end()) {
    return false; // Vertex doesn't exist
  }
  
  // Vertex exists, remove it using existing method
  RemoveVertex(vertex_id);
  return true;
}

}  // namespace xmotion

#endif  // XMOTION_GRAPH_IMPL_GRAPH_IMPL_HPP
