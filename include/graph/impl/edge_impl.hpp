/*
 * edge_impl.hpp
 *
 * Created on: Sep 04, 2018 01:37
 * Description: Implementation for independent Edge class
 *
 * Copyright (c) 2018 Ruixiang Du (rdu)
 */

#ifndef XMOTION_GRAPH_IMPL_EDGE_IMPL_HPP
#define XMOTION_GRAPH_IMPL_EDGE_IMPL_HPP

#include <iostream>

namespace xmotion {

template <typename State, typename Transition, typename StateIndexer>
bool Edge<State, Transition, StateIndexer>::operator==(
    const Edge<State, Transition, StateIndexer>& other) const {
  if (src == other.src && dst == other.dst && cost == other.cost) return true;
  return false;
}

template <typename State, typename Transition, typename StateIndexer>
void Edge<State, Transition, StateIndexer>::PrintEdge() const {
  std::cout << "Edge_t: src - " << src->GetVertexID() << " , dst - "
            << dst->GetVertexID() << " , cost - " << cost << std::endl;
}

}  // namespace xmotion

#endif  // XMOTION_GRAPH_IMPL_EDGE_IMPL_HPP
