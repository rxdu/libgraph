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


namespace xmotion {

template <typename State, typename Transition, typename StateIndexer>
bool Edge<State, Transition, StateIndexer>::operator==(
    const Edge<State, Transition, StateIndexer>& other) const {
  if (src == other.src && dst == other.dst && cost == other.cost) return true;
  return false;
}

}  // namespace xmotion

#endif  // XMOTION_GRAPH_IMPL_EDGE_IMPL_HPP
