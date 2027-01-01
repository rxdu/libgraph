/*
 * over_aligned_test.cpp
 *
 * Description: Objects of a type aligned more strictly than
 *   std::max_align_t, stored by the library. These tests compile as C++17,
 *   where allocated memory is aligned for every type: each object the
 *   library stores is at an address its type allows. As C++11 and C++14
 *   the same uses do not compile, which tests/compile_fail holds.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <cstddef>
#include <cstdint>

#include "gtest/gtest.h"

#include "graph/attributes.hpp"
#include "graph/graph.hpp"
#include "graph/impl/dynamic_priority_queue.hpp"
#include "graph/impl/storage_checks.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/search/search_context.hpp"

using namespace xmotion;

namespace {

struct alignas(64) WidePose {
  int64_t id;
  double x;
};

struct alignas(64) WideCost {
  double value;

  WideCost() : value(0.0) {}
  WideCost(double cost) : value(cost) {}
  bool operator<(const WideCost& other) const { return value < other.value; }
  bool operator>(const WideCost& other) const { return value > other.value; }
  bool operator==(const WideCost& other) const { return value == other.value; }
  WideCost operator+(const WideCost& other) const {
    return WideCost(value + other.value);
  }
};

struct LowerXFirst {
  bool operator()(const WidePose& a, const WidePose& b) const {
    return a.x < b.x;
  }
};

template <typename T>
bool IsAtAnAddressOfItsType(const T& object) {
  return reinterpret_cast<std::uintptr_t>(&object) % alignof(T) == 0;
}

}  // namespace

namespace xmotion {
template <>
struct CostTraits<WideCost> {
  static WideCost infinity() { return WideCost(1e300); }
};
}  // namespace xmotion

TEST(OverAlignedTest, TheTypesOfThisFileAreAlignedBeyondMaxAlign) {
  ASSERT_GT(alignof(WidePose), alignof(std::max_align_t));
  ASSERT_GT(alignof(WideCost), alignof(std::max_align_t));
  // These tests compile as C++17, where the library stores such a type
  EXPECT_TRUE(storage_checks::IsAlignedWhenAllocated<WidePose>::value);
  EXPECT_TRUE(storage_checks::IsAlignedWhenAllocated<double>::value);
}

TEST(OverAlignedTest, StatesAndEdgeCostsAreStoredAligned) {
  Graph<WidePose, WideCost> graph;
  for (int64_t id = 0; id < 40; ++id) {
    graph.AddEdge(WidePose{id, 1.0 * id}, WidePose{id + 1, 1.0 * id + 1.0},
                  WideCost(1.0));
  }

  std::size_t edges = 0;
  for (auto vertex = graph.vertex_begin(); vertex != graph.vertex_end();
       ++vertex) {
    EXPECT_TRUE(IsAtAnAddressOfItsType(vertex->state));
    for (auto edge = vertex->edge_begin(); edge != vertex->edge_end(); ++edge) {
      EXPECT_TRUE(IsAtAnAddressOfItsType(edge->cost));
      ++edges;
    }
  }
  EXPECT_EQ(edges, 40u);
}

TEST(OverAlignedTest, ASearchOverSuchStatesAndCostsGivesThePath) {
  Graph<WidePose, WideCost> graph;
  for (int64_t id = 0; id < 40; ++id) {
    graph.AddEdge(WidePose{id, 1.0 * id}, WidePose{id + 1, 1.0 * id + 1.0},
                  WideCost(1.0));
  }
  SearchContext<WidePose, WideCost> context;

  const auto result = Dijkstra::SearchWithResult(
      graph, context, WidePose{0, 0.0}, WidePose{40, 40.0});

  ASSERT_TRUE(result.found);
  EXPECT_EQ(result.path.size(), 41u);
  EXPECT_EQ(result.total_cost.value, 40.0);
  for (const WidePose& pose : result.path) {
    EXPECT_TRUE(IsAtAnAddressOfItsType(pose));
  }
  for (int64_t id = 0; id <= 40; ++id) {
    EXPECT_TRUE(IsAtAnAddressOfItsType(context.GetSearchInfo(id)));
  }
}

TEST(OverAlignedTest, AttributeValuesAreStoredAligned) {
  AttributeMap attributes;
  for (int i = 0; i < 40; ++i) {
    attributes.SetAttribute("pose" + std::to_string(i), WidePose{i, 0.5});
  }
  for (int i = 0; i < 40; ++i) {
    const WidePose& pose =
        attributes.GetAttribute<WidePose>("pose" + std::to_string(i));
    EXPECT_TRUE(IsAtAnAddressOfItsType(pose));
    EXPECT_EQ(pose.id, i);
  }
}

// The queue gives its elements by value, so no address of one can be read
// here. The build with the undefined-behaviour sanitizer reports an element
// the queue reads at an address its type does not allow.
TEST(OverAlignedTest, AQueueOfSuchElementsGivesThemInOrder) {
  DynamicPriorityQueue<WidePose, LowerXFirst> queue(4);
  for (int64_t id = 0; id < 40; ++id) {
    queue.Push(WidePose{id, 100.0 - 1.0 * id});
  }
  for (int64_t id = 39; id >= 0; --id) {
    EXPECT_EQ(queue.Pop().id, id);
  }
}
