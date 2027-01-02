/*
 * cost_growth_test.cpp
 *
 * The cost of an operation grows as the docs say. Each test times one
 * operation on a small and on a large graph, where the docs give both the
 * same cost, and asks that the large one is not many times as slow. The best
 * of several runs counts, and a comparison that fails is made again.
 *
 * Copyright (c) 2026 Ruixiang Du (rdu)
 */

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

#include "graph/exceptions.hpp"
#include "graph/graph.hpp"
#include "graph/impl/dynamic_priority_queue.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/search_context.hpp"
#include "graph/tree.hpp"

using namespace xmotion;

namespace {

struct Node {
  int64_t id;
};

const int64_t kSmall = 100;
const int64_t kLarge = 20000;
const int64_t kCalls = 100;
const double kMostTimesAsSlow = 12.0;

template <typename Run>
double SecondsOf(Run run) {
  const auto start = std::chrono::steady_clock::now();
  run();
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
      .count();
}

// `seconds(n)` sets up a graph of size n and returns the time of the
// operation alone, divided by whatever the docs let the time grow with
void ExpectNoGrowth(const std::function<double(int64_t)>& seconds,
                    int64_t small = kSmall, int64_t large = kLarge) {
  double times = 0.0;
  for (int attempt = 0; attempt < 5; ++attempt) {
    double at_small = (std::numeric_limits<double>::max)();
    double at_large = (std::numeric_limits<double>::max)();
    for (int run = 0; run < 3; ++run) {
      at_small = (std::min)(at_small, seconds(small));
      at_large = (std::min)(at_large, seconds(large));
    }
    times = at_large / (std::max)(at_small, 1e-9);
    if (times < kMostTimesAsSlow) return;
  }
  ADD_FAILURE() << "the large one takes " << times << " times as long";
}

// Vertex 0 with an edge to each of 1 to n
template <typename G>
G Star(int64_t n) {
  G graph;
  for (int64_t id = 1; id <= n; ++id) graph.AddEdge(Node{0}, Node{id}, 1.0);
  return graph;
}

// 0 -> 1 -> ... -> n
Tree<Node> Chain(int64_t n) {
  Tree<Node> tree;
  for (int64_t id = 0; id < n; ++id) {
    tree.AddEdge(Node{id}, Node{id + 1}, 1.0);
  }
  return tree;
}

// 250 vertices, each with an edge to each of the next `degree` ones
Graph<Node> Ring(int64_t degree) {
  const int64_t count = 250;
  Graph<Node> graph;
  for (int64_t from = 0; from < count; ++from) {
    for (int64_t step = 1; step <= degree; ++step) {
      graph.AddEdge(Node{from}, Node{(from + step) % count}, 1.0);
    }
  }
  return graph;
}

template <typename G>
class WideVertexTest : public ::testing::Test {};
using GraphAndTree = ::testing::Types<Graph<Node>, Tree<Node>>;
TYPED_TEST_SUITE(WideVertexTest, GraphAndTree);

TYPED_TEST(WideVertexTest, AnEdgeToANewVertex) {
  ExpectNoGrowth([](int64_t n) {
    auto graph = Star<TypeParam>(n);
    return SecondsOf([&] {
      for (int64_t i = 1; i <= kCalls; ++i) {
        graph.AddEdge(Node{0}, Node{n + i}, 1.0);
      }
    });
  });
}

TYPED_TEST(WideVertexTest, RemovingAnEdgeToAnAbsentVertex) {
  ExpectNoGrowth([](int64_t n) {
    auto graph = Star<TypeParam>(n);
    return SecondsOf([&] {
      for (int64_t i = 1; i <= kCalls; ++i) {
        graph.RemoveEdge(Node{0}, Node{n + i});
      }
    });
  });
}

TYPED_TEST(WideVertexTest, ClearAllTakesTheSameForEachVertex) {
  ExpectNoGrowth([](int64_t n) {
    auto graph = Star<TypeParam>(n);
    return SecondsOf([&] { graph.ClearAll(); }) / static_cast<double>(n);
  });
}

// A copy looks for no edge in the list of its vertex: the graph it reads
// holds none twice
TYPED_TEST(WideVertexTest, ACopyTakesTheSameForEachEdge) {
  ExpectNoGrowth([](int64_t n) {
    const auto graph = Star<TypeParam>(n);
    std::size_t edges = 0;
    const double seconds = SecondsOf([&] {
      const TypeParam copy(graph);
      edges = copy.GetEdgeCount();
    });
    EXPECT_EQ(edges, static_cast<std::size_t>(n));
    return seconds / static_cast<double>(n);
  });
  ExpectNoGrowth([](int64_t n) {
    const auto graph = Star<TypeParam>(n);
    TypeParam assigned;
    const double seconds = SecondsOf([&] { assigned = graph; });
    EXPECT_EQ(assigned.GetEdgeCount(), static_cast<std::size_t>(n));
    return seconds / static_cast<double>(n);
  });
}

TEST(WideVertexTest, AnUndirectedEdgeToANewVertexInEitherOrder) {
  ExpectNoGrowth([](int64_t n) {
    auto graph = Star<Graph<Node>>(n);
    return SecondsOf([&] {
      for (int64_t i = 1; i <= kCalls; ++i) {
        graph.AddUndirectedEdge(Node{0}, Node{n + i}, 1.0);
      }
    });
  });
  ExpectNoGrowth([](int64_t n) {
    auto graph = Star<Graph<Node>>(n);
    return SecondsOf([&] {
      for (int64_t i = 1; i <= kCalls; ++i) {
        graph.AddUndirectedEdge(Node{n + i}, Node{0}, 1.0);
      }
    });
  });
}

TEST(WideVertexTest, RemovingAnUndirectedEdgeToAnAbsentVertex) {
  ExpectNoGrowth([](int64_t n) {
    auto graph = Star<Graph<Node>>(n);
    return SecondsOf([&] {
      for (int64_t i = 1; i <= kCalls; ++i) {
        graph.RemoveUndirectedEdge(Node{0}, Node{n + i});
      }
    });
  });
}

// Time in proportion to V + E log D: the logarithm is within the bound
TEST(WideVertexTest, ValidateStructureTakesAboutTheSameForEachEdge) {
  ExpectNoGrowth([](int64_t n) {
    const auto graph = Star<Graph<Node>>(n);
    return SecondsOf([&] { graph.ValidateStructure(); }) /
           static_cast<double>(n);
  });
}

TEST(DenseGraphTest, GetEdgeCountTakesTheSameForAnyNumberOfEdges) {
  std::size_t edges = 0;
  ExpectNoGrowth(
      [&edges](int64_t degree) {
        const auto graph = Ring(degree);
        return SecondsOf([&] {
          for (int64_t i = 0; i < kCalls; ++i) edges += graph.GetEdgeCount();
        });
      },
      1, 249);
  EXPECT_GT(edges, 0u);
}

// Each of n vertices has an edge back to vertex 0, which was reached before
// and has n edges of its own
TEST(WideVertexTest, BfsTakesTheSameForEachEdgeToAVertexItHasReached) {
  ExpectNoGrowth(
      [](int64_t n) {
        auto graph = Star<Graph<Node>>(n);
        for (int64_t id = 1; id <= n; ++id) {
          graph.AddEdge(Node{id}, Node{0}, 1.0);
        }
        SearchContext<Node> context;
        return SecondsOf([&] {
                 BFS::TraverseAll(graph, context, Node{0});
               }) /
               static_cast<double>(n);
      },
      10, 10000);
}

TEST(LongBranchTest, AnEdgeThatIsThereIsGivenItsCostWithoutAWalk) {
  ExpectNoGrowth([](int64_t n) {
    auto tree = Chain(n);
    return SecondsOf([&] {
      for (int64_t i = 0; i < kCalls; ++i) {
        tree.AddEdge(Node{n - 1}, Node{n}, 2.0);
      }
    });
  });
}

TEST(LongBranchTest, ASecondParentIsRefusedWithoutAWalk) {
  ExpectNoGrowth(
      [](int64_t n) {
        auto tree = Chain(n);
        return SecondsOf([&] {
          for (int64_t i = 0; i < 20; ++i) {
            EXPECT_THROW(tree.AddEdge(Node{n}, Node{1}, 2.0),
                         StructureViolationError);
          }
        });
      },
      10, 100000);
}

TEST(LargeContextTest, ResetTakesTheTimeOfTheLastSearch) {
  ExpectNoGrowth([](int64_t n) {
    SearchContext<Node> context;
    for (int64_t id = 0; id < n; ++id) context.GetSearchInfo(id);
    context.Reset();
    return SecondsOf([&] {
      for (int64_t i = 0; i < kCalls; ++i) {
        context.GetSearchInfo(1);
        context.Reset();
      }
    });
  });
}

struct Itself {
  int64_t operator()(int64_t value) const { return value; }
};

TEST(QueueCostTest, ContainsTakesTheSameForAnyLength) {
  std::size_t held = 0;
  ExpectNoGrowth([&held](int64_t n) {
    DynamicPriorityQueue<int64_t, std::less<int64_t>, Itself> queue;
    for (int64_t i = 0; i < n; ++i) queue.Push(i);
    return SecondsOf([&] {
      for (int64_t i = 0; i < kCalls; ++i) held += queue.Contains(i) ? 1 : 0;
    });
  });
  EXPECT_GT(held, 0u);
}

}  // namespace
