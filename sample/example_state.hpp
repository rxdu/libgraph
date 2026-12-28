/*
 * example_state.hpp
 *
 * Created on: Apr 15, 2016
 * Description: a state with an id, which graph_type_demo.cpp holds by
 * value, by pointer and by std::shared_ptr.
 *
 * Copyright (c) 2017 Ruixiang Du (rdu)
 */

#ifndef EXAMPLE_STATE_HPP
#define EXAMPLE_STATE_HPP

#include <cstdint>

namespace xmotion {

struct ExampleState {
  ExampleState(int64_t state_id) : id(state_id) {}

  int64_t id;
  
  // For compatibility with DefaultIndexer
  int64_t GetId() const { return id; }
};

}  // namespace xmotion

#endif /* EXAMPLE_STATE_HPP */
