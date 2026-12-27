/*
 * search_allocation_test.cpp
 *
 * Counts the allocations of a search on a context that an earlier search
 * has filled. A real-time caller reuses a context so that a search does not
 * allocate for each vertex it meets; docs/adr/0012 has the decision.
 *
 * Also makes one chosen allocation fail, to see what a function leaves
 * behind when it runs out of memory.
 *
 * Both come from a replaced global operator new, so these tests are a
 * program of their own and not part of utests.
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdlib>
#include <new>
#include <vector>

#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/search/search_context.hpp"
#include "graph/tree.hpp"

namespace {
// The tests run on one thread
std::uint64_t allocation_count = 0;
// The allocation with this number fails. Zero: none does.
std::uint64_t failing_allocation = 0;
}  // namespace

// Every form of operator new and operator delete for an ordinary alignment
// is replaced, so that memory from one of these is never freed by a form
// the program did not replace. A sanitizer supplies forms of its own.
namespace {
void* CountedAllocation(std::size_t size) noexcept {
  ++allocation_count;
  if (allocation_count == failing_allocation) return nullptr;
  return std::malloc(size != 0 ? size : 1);
}
}  // namespace

void* operator new(std::size_t size) {
  void* memory = CountedAllocation(size);
  if (memory == nullptr) throw std::bad_alloc();
  return memory;
}
void* operator new[](std::size_t size) {
  void* memory = CountedAllocation(size);
  if (memory == nullptr) throw std::bad_alloc();
  return memory;
}
void* operator new(std::size_t size, const std::nothrow_t&) noexcept {
  return CountedAllocation(size);
}
void* operator new[](std::size_t size, const std::nothrow_t&) noexcept {
  return CountedAllocation(size);
}
void operator delete(void* memory) noexcept { std::free(memory); }
void operator delete[](void* memory) noexcept { std::free(memory); }
void operator delete(void* memory, std::size_t) noexcept { std::free(memory); }
void operator delete[](void* memory, std::size_t) noexcept { std::free(memory); }
void operator delete(void* memory, const std::nothrow_t&) noexcept {
  std::free(memory);
}
void operator delete[](void* memory, const std::nothrow_t&) noexcept {
  std::free(memory);
}

using namespace xmotion;

namespace {

struct Cell {
  int64_t id;
};

using GridGraph = Graph<Cell, double>;
using GridContext = SearchContext<Cell>;
using GridDijkstra = DijkstraStrategy<Cell, double, DefaultIndexer<Cell>>;
using GridSearch =
    SearchAlgorithm<GridDijkstra, Cell, double, DefaultIndexer<Cell>>;

// A width x width grid, 4-connected, with edge costs from 1 to 5
GridGraph MakeGrid(int width) {
  GridGraph grid;
  std::uint32_t seed = 12345;
  for (int y = 0; y < width; ++y) {
    for (int x = 0; x < width; ++x) {
      const int64_t id = int64_t(y) * width + x;
      seed = seed * 1664525u + 1013904223u;
      const double right = 1.0 + (seed >> 16) % 5;
      seed = seed * 1664525u + 1013904223u;
      const double down = 1.0 + (seed >> 16) % 5;
      if (x + 1 < width) grid.AddUndirectedEdge(Cell{id}, Cell{id + 1}, right);
      if (y + 1 < width) grid.AddUndirectedEdge(Cell{id}, Cell{id + width}, down);
    }
  }
  return grid;
}

double NoHeuristic(Cell, Cell) { return 0.0; }

template <typename Run>
std::uint64_t AllocationsOf(Run run) {
  const std::uint64_t before = allocation_count;
  run();
  return allocation_count - before;
}

// What a search may still allocate on a reused context: the growth of the
// open list's two arrays, and the path it returns. Both grow by doubling,
// so the count grows with the logarithm of the search's size. The searches
// below run on a grid of 10,000 vertices; through v3.5.0 each allocated
// about once for each vertex it pushed.
const std::uint64_t kAllocationLimit = 40;

class ReusedContextTest : public ::testing::Test {
 protected:
  static constexpr int kWidth = 100;

  ReusedContextTest() : grid_(MakeGrid(kWidth)) {
    // The first search makes the context's entry for every vertex
    Dijkstra::Search(grid_, context_, start_, goal_);
  }

  GridGraph grid_;
  GridContext context_;
  const Cell start_{0};
  const Cell goal_{int64_t(kWidth) * kWidth - 1};
};

constexpr int ReusedContextTest::kWidth;

TEST_F(ReusedContextTest, DijkstraDoesNotAllocateForEachVertex) {
  std::size_t length = 0;
  const std::uint64_t allocations = AllocationsOf([&] {
    length = Dijkstra::Search(grid_, context_, start_, goal_).size();
  });
  EXPECT_GE(length, static_cast<std::size_t>(2 * kWidth - 1));
  // The goal is the far corner, so the search expands most of the grid
  EXPECT_GE(context_.GetNodesExpanded(), static_cast<std::size_t>(kWidth * kWidth / 2));
  EXPECT_LE(allocations, kAllocationLimit);
}

TEST_F(ReusedContextTest, AStarDoesNotAllocateForEachVertex) {
  std::size_t length = 0;
  const std::uint64_t allocations = AllocationsOf([&] {
    length = AStar::Search(grid_, context_, start_, goal_, NoHeuristic).size();
  });
  EXPECT_GE(length, static_cast<std::size_t>(2 * kWidth - 1));
  EXPECT_LE(allocations, kAllocationLimit);
}

TEST_F(ReusedContextTest, ASearchWithAResultDoesNotAllocateForEachVertex) {
  const auto start = grid_.FindVertex(start_.id);
  const auto goal = grid_.FindVertex(goal_.id);
  bool found = false;
  const std::uint64_t allocations = AllocationsOf([&] {
    found = GridSearch::SearchWithResult(&grid_, context_, start, goal,
                                         GridDijkstra())
                .found;
  });
  EXPECT_TRUE(found);
  EXPECT_LE(allocations, kAllocationLimit);
}

TEST_F(ReusedContextTest, ASearchWithLimitsDoesNotAllocateForEachVertex) {
  const auto start = grid_.FindVertex(start_.id);
  const auto goal = grid_.FindVertex(goal_.id);
  bool found = false;
  const std::uint64_t allocations = AllocationsOf([&] {
    found = GridSearch::SearchWithLimits(&grid_, context_, start, goal,
                                         GridDijkstra(),
                                         SearchLimits::MaxExpansions(1000000))
                .found;
  });
  EXPECT_TRUE(found);
  EXPECT_LE(allocations, kAllocationLimit);
}

// A search that runs its open list empty pushes and pops every vertex
TEST_F(ReusedContextTest, ASearchOfTheWholeGraphDoesNotAllocateForEachVertex) {
  const std::uint64_t allocations = AllocationsOf(
      [&] { Dijkstra::SearchAll(grid_, context_, start_); });
  EXPECT_EQ(context_.GetNodesExpanded(), static_cast<std::size_t>(kWidth * kWidth));
  EXPECT_LE(allocations, kAllocationLimit);
}

// Runs `call` with its n-th allocation failing, for n = 1, 2, ... until the
// call allocates fewer than n times and so succeeds. `make` builds a new
// subject for each run, and `unchanged` says whether a subject is as `make`
// built it. Returns how many runs ended in std::bad_alloc.
template <typename Subject, typename Make, typename Call, typename Unchanged>
int FailEachAllocationOf(Make make, Call call, Unchanged unchanged) {
  int failures = 0;
  for (std::uint64_t n = 1; n <= 1000; ++n) {
    Subject subject = make();
    bool threw = false;
    failing_allocation = allocation_count + n;
    try {
      call(subject);
    } catch (const std::bad_alloc&) {
      threw = true;
    }
    failing_allocation = 0;
    if (!threw) return failures;
    ++failures;
    EXPECT_TRUE(unchanged(subject))
        << "changed by the call whose allocation " << n << " failed";
  }
  ADD_FAILURE() << "the call still allocates after 1000 failed allocations";
  return failures;
}

using CellTree = Tree<Cell, double>;

// 1 -> 2 -> {3, 4}, 1 -> 5
CellTree MakeSmallTree() {
  CellTree tree;
  tree.AddEdge(Cell{1}, Cell{2}, 1.0);
  tree.AddEdge(Cell{2}, Cell{3}, 1.0);
  tree.AddEdge(Cell{2}, Cell{4}, 1.0);
  tree.AddEdge(Cell{1}, Cell{5}, 1.0);
  return tree;
}

bool IsTheSmallTree(const CellTree& tree) {
  return tree.GetVertexCount() == 5u && tree.GetEdgeCount() == 4u &&
         tree.HasEdge(Cell{1}, Cell{2}) && tree.HasEdge(Cell{2}, Cell{3}) &&
         tree.HasEdge(Cell{2}, Cell{4}) && tree.HasEdge(Cell{1}, Cell{5}) &&
         tree.IsValidTree() && tree.IsConnected();
}

// RemoveSubtree() lists the subtree, which allocates, and then removes it.
// If the listing fails, nothing is removed.
TEST(AllocationFailureTest, RemoveSubtreeChangesNothingWhenItRunsOutOfMemory) {
  const int failures = FailEachAllocationOf<CellTree>(
      MakeSmallTree, [](CellTree& tree) { tree.RemoveSubtree(2); },
      IsTheSmallTree);
  EXPECT_GT(failures, 0) << "RemoveSubtree() allocated nothing, so the test "
                            "made nothing fail";

  CellTree tree = MakeSmallTree();
  tree.RemoveSubtree(2);
  EXPECT_EQ(tree.GetVertexCount(), 2u);
  EXPECT_TRUE(tree.HasEdge(Cell{1}, Cell{5}));
  EXPECT_TRUE(tree.IsValidTree());
}

}  // namespace
