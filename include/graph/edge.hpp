/*
 * edge.hpp
 *
 * Created on: Dec 9, 2015
 * Description: Edge class for graph
 *
 * Copyright (c) 2015-2021 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_EDGE_HPP
#define XMOTION_GRAPH_EDGE_HPP

#include <utility>

namespace xmotion {

// Forward declarations
template <typename State, typename Transition, typename StateIndexer>
class Graph;

template <typename State, typename Transition, typename StateIndexer>
struct Vertex;

/// Edge class template - now independent from Graph
///
/// STABILITY NOTE: Edge uses raw Vertex pointers (Vertex*) instead of iterators.
/// This is intentional for stability: std::unordered_map iterators are invalidated
/// on rehash, but pointers to values stored via unique_ptr remain stable.
/// This ensures edges remain valid even when vertices are added to the graph.
template <typename State, typename Transition, typename StateIndexer>
struct Edge {
  using VertexType = Vertex<State, Transition, StateIndexer>;

  Edge(VertexType* source, VertexType* destination, Transition c)
      : src(source), dst(destination), cost(c) {}

  /// Source vertex pointer (stable across graph modifications)
  VertexType* src;
  /// Destination vertex pointer (stable across graph modifications)
  VertexType* dst;
  Transition cost;

  /** @name Accessors
   *  The interface to an edge. Through them an edge that is const gives no
   *  way to change the graph: its vertices are const too. The members above
   *  are public as well, and dst of a const edge still points to a vertex
   *  that can be changed.
   */
  ///@{
  VertexType* GetSource() noexcept { return src; }
  const VertexType* GetSource() const noexcept { return src; }
  VertexType* GetDestination() noexcept { return dst; }
  const VertexType* GetDestination() const noexcept { return dst; }
  const Transition& GetCost() const noexcept { return cost; }
  void SetCost(Transition new_cost) { cost = std::move(new_cost); }
  ///@}

  /// True if both edges have the same source vertex, the same destination
  /// vertex and an equal cost. A vertex of a copied graph is another vertex.
  bool operator==(const Edge& other) const;
};

}  // namespace xmotion

// Include implementation after all declarations
#include "graph/impl/edge_impl.hpp"

#endif  // XMOTION_GRAPH_EDGE_HPP
