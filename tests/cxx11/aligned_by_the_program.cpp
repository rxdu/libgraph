/*
 * aligned_by_the_program.cpp
 *
 * Description: A program whose own operator new aligns every block to 64
 *   bytes, built as C++11 with XMOTION_GRAPH_ALLOCATION_IS_ALIGNED defined.
 *   Without the definition the library refuses the state of this file as
 *   C++11, because the compiler's own operator new would store it
 *   misaligned. With it the library takes the program's word, and this
 *   program checks that the objects are where their type allows.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>

#include "graph/attributes.hpp"
#include "graph/graph.hpp"
#include "graph/search/dijkstra.hpp"

namespace {
const std::size_t kAlignment = 64;
}

// Room for the block, for the shift to an aligned address, and for the
// pointer that std::free() needs, kept just below the block
void* operator new(std::size_t size) {
  void* const raw = std::malloc(size + kAlignment + sizeof(void*));
  if (raw == nullptr) throw std::bad_alloc();
  std::uintptr_t address =
      reinterpret_cast<std::uintptr_t>(raw) + sizeof(void*);
  address = (address + kAlignment - 1) / kAlignment * kAlignment;
  void** const block = reinterpret_cast<void**>(address);
  block[-1] = raw;
  return block;
}

void operator delete(void* block) noexcept {
  if (block != nullptr) std::free(static_cast<void**>(block)[-1]);
}

// The form a compiler calls from C++14 on, where it knows the size
void operator delete(void* block, std::size_t /*size*/) noexcept {
  operator delete(block);
}

namespace {

struct alignas(64) Pose {
  int64_t id;
  double x;
};

template <typename T>
bool IsAtAnAddressOfItsType(const T& object) {
  return reinterpret_cast<std::uintptr_t>(&object) % alignof(T) == 0;
}

}  // namespace

int main() {
  int misaligned = 0;

  xmotion::Graph<Pose> graph;
  for (int64_t id = 0; id < 40; ++id) {
    graph.AddEdge(Pose{id, 1.0 * id}, Pose{id + 1, 1.0 * id + 1.0}, 1.0);
  }
  for (auto vertex = graph.vertex_begin(); vertex != graph.vertex_end();
       ++vertex) {
    if (!IsAtAnAddressOfItsType(vertex->state)) ++misaligned;
  }

  const auto path =
      xmotion::Dijkstra::Search(graph, Pose{0, 0.0}, Pose{40, 40.0});
  for (const Pose& pose : path) {
    if (!IsAtAnAddressOfItsType(pose)) ++misaligned;
  }

  xmotion::AttributeMap attributes;
  attributes.SetAttribute("pose", Pose{7, 0.5});
  if (!IsAtAnAddressOfItsType(attributes.GetAttribute<Pose>("pose"))) {
    ++misaligned;
  }

  std::printf("vertices %zu, path %zu, misaligned objects %d\n",
              static_cast<std::size_t>(graph.GetVertexCount()), path.size(),
              misaligned);
  return (path.size() == 41 && misaligned == 0) ? 0 : 1;
}
