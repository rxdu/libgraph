/*
 * vertex.hpp
 *
 * Created on: Dec 9, 2015
 * Description: Vertex class for graph
 *
 * Copyright (c) 2015-2021 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_VERTEX_HPP
#define XMOTION_GRAPH_VERTEX_HPP

#include "graph/edge.hpp"
#include "graph/impl/default_indexer.hpp"
#include <cstdint>
#include <list>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace xmotion {

// Forward declaration
template <typename State, typename Transition, typename StateIndexer>
class Graph;

/// Vertex class template - now independent from Graph
///
/// STABILITY NOTE: Vertex uses raw Vertex pointers (Vertex*) for reverse adjacency
/// (vertices_from) instead of iterators. This is intentional for stability:
/// std::unordered_map iterators are invalidated on rehash, but pointers to values
/// stored via unique_ptr remain stable. This ensures the graph remains valid
/// even when vertices are added.
template <typename State, typename Transition, typename StateIndexer>
struct Vertex {
  using EdgeType = Edge<State, Transition, StateIndexer>;
  using VertexType = Vertex<State, Transition, StateIndexer>;

  using EdgeListType = std::list<EdgeType>;
  using edge_iterator = typename EdgeListType::iterator;
  using const_edge_iterator = typename EdgeListType::const_iterator;

  /// List of vertices that have edges pointing TO this vertex (reverse adjacency)
  /// Uses stable Vertex* pointers instead of iterators for rehash safety
  using IncomingVertexList = std::list<VertexType*>;

  /** @name Big Five
   *  Constructor and destructor
   */
  ///@{
  Vertex(State s, int64_t id) : state(s), vertex_id(id) {}
  ~Vertex() = default;

  // Do not allow copy or assign
  Vertex() = delete;
  Vertex(const Vertex& other) = delete;
  Vertex& operator=(const Vertex& other) = delete;
  Vertex(Vertex&& other) = delete;
  Vertex& operator=(Vertex&& other) = delete;
  ///@}

  // Generic attributes
  State state;
  const int64_t vertex_id;
  StateIndexer GetStateIndex;

  // Edges connecting to other vertices
  EdgeListType edges_to;

  // Vertices that contain edges connecting to current vertex (reverse adjacency)
  // Uses stable Vertex* pointers instead of iterators for rehash safety
  IncomingVertexList vertices_from;

  /** @name Edge access
   *  Edge iterators to access edges in the vertex
   */
  ///@{
  edge_iterator edge_begin() noexcept { return edges_to.begin(); }
  edge_iterator edge_end() noexcept { return edges_to.end(); }
  const_edge_iterator edge_begin() const noexcept { return edges_to.cbegin(); }
  const_edge_iterator edge_end() const noexcept { return edges_to.cend(); }
  ///@}

  /** @name Edge Operations
   *  Modify or query edge information of the vertex
   */
  ///@{
  /// Returns true if two vertices have the same id
  bool operator==(const Vertex& other) const;

  /// Returns the id of current vertex
  int64_t GetVertexID() const noexcept { return vertex_id; }

  /// The state of this vertex. With edge_begin(), edge_end() and the
  /// accessors of Edge, this is the interface through which a vertex that
  /// is const gives no way to change the graph. A change to the state must
  /// leave its vertex id as it is: the graph stores the vertex under it.
  State& GetState() noexcept { return state; }
  const State& GetState() const noexcept { return state; }

  /// True if this vertex has an edge to the vertex with the given state or
  /// vertex id
  template <typename T>
  bool CheckNeighbour(T state_or_vertex_id) const;

  /// Find the edge connecting to a vertex with given state or id
  edge_iterator FindEdge(int64_t dst_id);
  const_edge_iterator FindEdge(int64_t dst_id) const;
  
  template <class T = State,
            typename std::enable_if<!std::is_integral<T>::value>::type* = nullptr>
  edge_iterator FindEdge(T state);
  
  template <class T = State,
            typename std::enable_if<!std::is_integral<T>::value>::type* = nullptr>
  const_edge_iterator FindEdge(T state) const;

  /// Return all neighbors of this vertex (vertices connected by outgoing edges)
  /// Returns stable Vertex* pointers instead of iterators for rehash safety.
  /// A const vertex gives pointers to const vertices.
  std::vector<VertexType*> GetNeighbours();
  std::vector<const VertexType*> GetNeighbours() const;
  ///@}
};

}  // namespace xmotion

// Include implementation after all declarations
#include "graph/impl/vertex_impl.hpp"

#endif  // XMOTION_GRAPH_VERTEX_HPP
