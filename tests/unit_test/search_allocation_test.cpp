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
#include <map>
#include <new>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "graph/attributes.hpp"
#include "graph/graph.hpp"
#include "graph/impl/dynamic_priority_queue.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"
#include "graph/search/search_context.hpp"
#include "graph/tree.hpp"

namespace {
// The tests run on one thread
std::uint64_t allocation_count = 0;
// The allocation with this number fails. Zero: none does.
std::uint64_t failing_allocation = 0;
// Blocks allocated and not freed
std::int64_t blocks_held = 0;
}  // namespace

// Every form of operator new and operator delete for an ordinary alignment
// is replaced, so that memory from one of these is never freed by a form
// the program did not replace. A sanitizer supplies forms of its own.
namespace {
void* CountedAllocation(std::size_t size) noexcept {
  ++allocation_count;
  if (allocation_count == failing_allocation) return nullptr;
  void* memory = std::malloc(size != 0 ? size : 1);
  if (memory != nullptr) ++blocks_held;
  return memory;
}
void CountedRelease(void* memory) noexcept {
  if (memory != nullptr) --blocks_held;
  std::free(memory);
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
void operator delete(void* memory) noexcept { CountedRelease(memory); }
void operator delete[](void* memory) noexcept { CountedRelease(memory); }
void operator delete(void* memory, std::size_t) noexcept { CountedRelease(memory); }
void operator delete[](void* memory, std::size_t) noexcept { CountedRelease(memory); }
void operator delete(void* memory, const std::nothrow_t&) noexcept {
  CountedRelease(memory);
}
void operator delete[](void* memory, const std::nothrow_t&) noexcept {
  CountedRelease(memory);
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

// What a search may still allocate on a reused context: the open list's two
// arrays and their growth, and the path it returns. Both grow by doubling,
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

// The open list starts with room for 127 vertices, in two arrays. A search
// whose open list never holds more of them allocates these two and, without
// a path to return, nothing else.
TEST(OpenListAllocationTest, ASmallOpenListDoesNotGrow) {
  GridGraph graph;
  for (int64_t id = 1; id <= 100; ++id) graph.AddEdge(Cell{0}, Cell{id}, 1.0);
  GridContext context;
  Dijkstra::SearchAll(graph, context, Cell{0});
  EXPECT_EQ(AllocationsOf([&] { Dijkstra::SearchAll(graph, context, Cell{0}); }),
            2u);
  EXPECT_EQ(context.GetNodesExpanded(), 101u);
}

// Dijkstra and AStar make the same lists for a search with several goals.
// The list of goals has its size from the start, so it takes one allocation.
TEST_F(ReusedContextTest, AStarAllocatesAsDijkstraForItsGoals) {
  std::vector<Cell> goals;
  for (int64_t id = 0; id < 100; ++id) goals.push_back(Cell{goal_.id - id});
  Dijkstra::SearchMultiGoal(grid_, context_, start_, goals);
  const std::uint64_t dijkstra = AllocationsOf(
      [&] { Dijkstra::SearchMultiGoal(grid_, context_, start_, goals); });
  const std::uint64_t astar = AllocationsOf([&] {
    AStar::SearchMultiGoal(grid_, context_, start_, goals, NoHeuristic);
  });
  EXPECT_EQ(astar, dijkstra);
  EXPECT_LE(astar, kAllocationLimit + goals.size());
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

// Every vertex of a graph with its edges, their costs and the vertices
// that have an edge to it, in the order of the ids.
std::string Describe(const GridGraph& graph) {
  std::map<int64_t, std::string> lines;
  for (auto it = graph.vertex_begin(); it != graph.vertex_end(); ++it) {
    std::map<int64_t, double> out;
    for (const auto& edge : it->edges_to) out[edge.dst->vertex_id] = edge.cost;
    std::multiset<int64_t> in;
    for (const auto* from : it->vertices_from) in.insert(from->vertex_id);
    std::ostringstream line;
    line << it->vertex_id << " ->";
    for (const auto& edge : out) line << " " << edge.first << ":" << edge.second;
    line << " <-";
    for (int64_t from : in) line << " " << from;
    lines[it->vertex_id] = line.str();
  }
  std::string all;
  for (const auto& line : lines) all += line.second + "\n";
  return all;
}

// Runs FailEachAllocationOf on a graph and expects it to be as `make` built
// it after each failed call. Expects that at least one call failed.
template <typename Make, typename Call>
void ExpectUnchangedWhenOutOfMemory(Make make, Call call) {
  const std::string before = Describe(make());
  const int failures = FailEachAllocationOf<GridGraph>(
      make, call,
      [&before](const GridGraph& graph) { return Describe(graph) == before; });
  EXPECT_GT(failures, 0) << "the call allocated nothing, so nothing failed";
}

GridGraph NoVertices() { return GridGraph(); }

GridGraph TwoVertices() {
  GridGraph graph;
  graph.AddVertex(Cell{1});
  graph.AddVertex(Cell{2});
  return graph;
}

// 1 -> 2 at cost 7, and 3 -> 1, so that 1 has an edge in and an edge out
GridGraph OneDirection() {
  GridGraph graph;
  graph.AddEdge(Cell{1}, Cell{2}, 7.0);
  graph.AddEdge(Cell{3}, Cell{1}, 4.0);
  return graph;
}

TEST(AllocationFailureTest, AddVertexChangesNothingWhenItRunsOutOfMemory) {
  ExpectUnchangedWhenOutOfMemory(
      NoVertices, [](GridGraph& graph) { graph.AddVertex(Cell{1}); });
}

// An edge is a list node in its source and an entry in its destination, and
// the call may add both vertices first. Whichever step fails, none stays.
TEST(AllocationFailureTest, AddEdgeChangesNothingWhenItRunsOutOfMemory) {
  ExpectUnchangedWhenOutOfMemory(
      NoVertices, [](GridGraph& graph) { graph.AddEdge(Cell{1}, Cell{2}, 1.0); });
  ExpectUnchangedWhenOutOfMemory(TwoVertices, [](GridGraph& graph) {
    graph.AddEdge(Cell{1}, Cell{2}, 1.0);
  });
  ExpectUnchangedWhenOutOfMemory(OneDirection, [](GridGraph& graph) {
    graph.AddEdge(Cell{2}, Cell{9}, 1.0);
  });
  ExpectUnchangedWhenOutOfMemory(
      NoVertices, [](GridGraph& graph) { graph.AddEdge(Cell{1}, Cell{1}, 1.0); });
}

// An undirected edge is two edges. If the second cannot be added, the first
// is taken out again, and an edge that was there before the call stays with
// the cost it had.
TEST(AllocationFailureTest, AddUndirectedEdgeChangesNothingWhenItRunsOutOfMemory) {
  ExpectUnchangedWhenOutOfMemory(NoVertices, [](GridGraph& graph) {
    graph.AddUndirectedEdge(Cell{1}, Cell{2}, 1.0);
  });
  ExpectUnchangedWhenOutOfMemory(TwoVertices, [](GridGraph& graph) {
    graph.AddUndirectedEdge(Cell{1}, Cell{2}, 1.0);
  });
  ExpectUnchangedWhenOutOfMemory(OneDirection, [](GridGraph& graph) {
    graph.AddUndirectedEdge(Cell{1}, Cell{2}, 9.0);
  });
  ExpectUnchangedWhenOutOfMemory(OneDirection, [](GridGraph& graph) {
    graph.AddUndirectedEdge(Cell{2}, Cell{1}, 9.0);
  });
  ExpectUnchangedWhenOutOfMemory(OneDirection, [](GridGraph& graph) {
    graph.AddUndirectedEdge(Cell{1}, Cell{8}, 9.0);
  });
  ExpectUnchangedWhenOutOfMemory(OneDirection, [](GridGraph& graph) {
    graph.AddUndirectedEdge(Cell{8}, Cell{1}, 9.0);
  });
}

// "No memory" is not "the edge was not added because a vertex is missing".
// The forms that return a flag let the exception through.
TEST(AllocationFailureTest, TheFormsThatReturnAFlagDoNotHideALackOfMemory) {
  ExpectUnchangedWhenOutOfMemory(TwoVertices, [](GridGraph& graph) {
    graph.AddEdgeWithResult(Cell{1}, Cell{2}, 1.0);
  });
  ExpectUnchangedWhenOutOfMemory(TwoVertices, [](GridGraph& graph) {
    graph.AddUndirectedEdgeWithResult(Cell{1}, Cell{2}, 1.0);
  });
  ExpectUnchangedWhenOutOfMemory(NoVertices, [](GridGraph& graph) {
    graph.AddVertexWithResult(Cell{1});
  });
}

// A search that runs out of memory leaves a context that the next search can
// use: Reset() must reach every entry the failed search made. The context
// reserves nothing, so that the list of its entries has to grow.
TEST(AllocationFailureTest, AContextIsUsableAfterASearchRanOutOfMemory) {
  // 0 -> 1 -> 2 at cost 1 each, and 0 -> 2 at cost 10
  GridGraph graph;
  graph.AddEdge(Cell{0}, Cell{1}, 1.0);
  graph.AddEdge(Cell{1}, Cell{2}, 1.0);
  graph.AddEdge(Cell{0}, Cell{2}, 10.0);

  const auto shortest = [&graph](GridContext& context) {
    const std::vector<Cell> path =
        Dijkstra::Search(graph, context, Cell{0}, Cell{2});
    return path.size() == 3u && path[1].id == 1;
  };
  const int failures = FailEachAllocationOf<GridContext>(
      [] { return GridContext(0); },
      [&graph](GridContext& context) {
        Dijkstra::Search(graph, context, Cell{0}, Cell{2});
      },
      [&shortest](GridContext& context) {
        // twice: the first search after the failure must not spoil the next
        return shortest(context) && shortest(context);
      });
  EXPECT_GT(failures, 3);
}

struct QueueItem {
  int64_t id;
  double priority;
};
struct QueueItemLess {
  bool operator()(const QueueItem& a, const QueueItem& b) const {
    return a.priority < b.priority;
  }
};
using ItemQueue = DynamicPriorityQueue<QueueItem, QueueItemLess>;

// Pushes ids first..last at falling priorities and pops everything. True if
// the queue then gave every element it holds, in order of priority.
bool PushesAndPopsInOrder(ItemQueue& queue, int64_t first, int64_t last) {
  for (int64_t id = first; id <= last; ++id) {
    queue.Push(QueueItem{id, static_cast<double>(1000 - id)});
  }
  const std::size_t held = queue.size();
  double previous = -1.0;
  std::size_t popped = 0;
  while (!queue.Empty()) {
    const QueueItem item = queue.Pop();
    if (item.priority < previous) return false;
    previous = item.priority;
    ++popped;
  }
  return popped == held;
}

// A Push that cannot grow the queue leaves a queue that still works. The
// queue has two arrays of one length; if only one of them grew, a later
// Push wrote past the other, which the ASan job reports.
TEST(AllocationFailureTest, AQueueIsUsableAfterAPushRanOutOfMemory) {
  const int failures = FailEachAllocationOf<ItemQueue>(
      [] {
        ItemQueue queue(4);
        for (int64_t id = 1; id <= 3; ++id) {
          queue.Push(QueueItem{id, static_cast<double>(1000 - id)});
        }
        return queue;
      },
      [](ItemQueue& queue) { queue.Push(QueueItem{4, 996.0}); },
      [](ItemQueue& queue) {
        return queue.size() == 3u && PushesAndPopsInOrder(queue, 4, 60);
      });
  EXPECT_GT(failures, 1);
}

// A copy assignment that runs out of memory leaves the target as it was.
TEST(AllocationFailureTest, AQueueIsUnchangedByACopyAssignmentThatRanOutOfMemory) {
  ItemQueue source(4);
  for (int64_t id = 1; id <= 500; ++id) {
    source.Push(QueueItem{id, static_cast<double>(id)});
  }
  const int failures = FailEachAllocationOf<ItemQueue>(
      [] {
        ItemQueue queue(0);
        queue.Push(QueueItem{7, 7.0});
        return queue;
      },
      [&source](ItemQueue& queue) { queue = source; },
      [](ItemQueue& queue) {
        return queue.size() == 1u && queue.Contains(QueueItem{7, 0.0}) &&
               queue.Pop().id == 7 && queue.Empty();
      });
  EXPECT_GT(failures, 1);
}

// A SetAttribute that runs out of memory adds no name without a value: a
// copy of the map would then read through a null pointer. The name is long
// so that the key allocates too.
TEST(AllocationFailureTest, AnAttributeMapHoldsNoNameWithoutAValueWhenOutOfMemory) {
  const std::string name(64, 'n');
  const int failures = FailEachAllocationOf<AttributeMap>(
      [] {
        AttributeMap attributes;
        attributes.SetAttribute("kept", 5);
        return attributes;
      },
      [&name](AttributeMap& attributes) {
        attributes.SetAttribute(name, std::string(64, 'v'));
      },
      [&name](AttributeMap& attributes) {
        if (attributes.HasAttribute(name)) return false;
        const AttributeMap copy(attributes);
        return copy.GetAttribute<int>("kept") == 5 &&
               copy.GetAttributeKeys().size() == 1u;
      });
  EXPECT_GT(failures, 1);
}

// The same for a named value, which SetAttribute() copies
TEST(AllocationFailureTest, AFailedCopyOfAnAttributeLeavesNoNameBehind) {
  const std::string name(64, 'n');
  const std::string value(64, 'v');
  const int failures = FailEachAllocationOf<AttributeMap>(
      [] { return AttributeMap(); },
      [&name, &value](AttributeMap& attributes) {
        attributes.SetAttribute(name, value);
      },
      [&name](AttributeMap& attributes) {
        return !attributes.HasAttribute(name) &&
               attributes.AttributeCount() == 0u;
      });
  EXPECT_GT(failures, 1);
}

// A name that has a value keeps it when the new one cannot be made, whether
// that one is a named value or a temporary
TEST(AllocationFailureTest, AnAttributeKeepsItsValueWhenTheNewOneCannotBeMade) {
  const auto make = [] {
    AttributeMap attributes;
    attributes.SetAttribute("k", 5);
    return attributes;
  };
  const auto unchanged = [](AttributeMap& attributes) {
    return attributes.HasAttribute("k") &&
           attributes.GetAttribute<int>("k") == 5;
  };
  const std::string value(64, 'v');
  EXPECT_GT(FailEachAllocationOf<AttributeMap>(
                make,
                [&value](AttributeMap& attributes) {
                  attributes.SetAttribute("k", value);
                },
                unchanged),
            1);
  EXPECT_GT(FailEachAllocationOf<AttributeMap>(
                make,
                [](AttributeMap& attributes) {
                  attributes.SetAttribute("k", std::string(64, 'v'));
                },
                unchanged),
            1);
}

TEST(AllocationFailureTest, AGraphIsUnchangedByACopyAssignmentThatRanOutOfMemory) {
  GridGraph source;
  source.AddEdge(Cell{7}, Cell{8}, 1.0);
  source.AddEdge(Cell{8}, Cell{9}, 2.0);
  ExpectUnchangedWhenOutOfMemory(
      [] {
        GridGraph graph;
        graph.AddEdge(Cell{1}, Cell{2}, 5.0);
        return graph;
      },
      [&source](GridGraph& graph) { graph = source; });
}

// A value of another type under the name of a cost goes to the attribute
// map, and the cost field is then unset. If the map cannot take the value,
// the cost is as it was.
TEST(AllocationFailureTest, ACostIsKeptWhenAnAttributeOfItsNameRunsOutOfMemory) {
  using Info = SearchContext<Cell>::SearchVertexInfo;
  const int failures = FailEachAllocationOf<Info>(
      [] {
        Info info;
        info.SetGCost(2.5);
        return info;
      },
      [](Info& info) { info.SetAttribute("g_cost", std::string(64, 's')); },
      [](Info& info) {
        return info.GetGCost() == 2.5 &&
               info.GetAttribute<double>("g_cost") == 2.5 &&
               info.GetAttributeOr<std::string>("g_cost", "none") == "none";
      });
  EXPECT_GT(failures, 1);
}

// Reset() empties the attribute map of an info and keeps it, so an attribute
// set again needs fewer allocations than the first one did
TEST(ReusedInfoTest, ResetKeepsTheAttributeMapAllocated) {
  SearchContext<Cell>::SearchVertexInfo info;
  const std::uint64_t first =
      AllocationsOf([&] { info.SetAttribute("note", 7); });
  info.Reset();
  EXPECT_FALSE(info.HasAttribute("note"));
  const std::uint64_t again =
      AllocationsOf([&] { info.SetAttribute("note", 7); });
  EXPECT_LT(again, first);
}

TEST(ReusedInfoTest, ResetKeepsTheMapOfTheContextAttributesAllocated) {
  GridContext context;
  context.SetContextAttribute("k", 1);
  const std::uint64_t before_a_second = allocation_count;
  context.SetContextAttribute("l", 1);
  const std::uint64_t for_one = allocation_count - before_a_second;
  context.Reset();
  const std::uint64_t before = allocation_count;
  context.SetContextAttribute("k", 1);
  EXPECT_EQ(allocation_count - before, for_one);
}

TEST(ValidateStructureTest, ItFreesItsMemoryBeforeItReturns) {
  const GridGraph grid = MakeGrid(10);
  const std::int64_t before = blocks_held;
  grid.ValidateStructure();
  EXPECT_EQ(blocks_held, before);
}

// The first vertex after a Clear() costs its entry only: the list of the
// vertices a search has met keeps its room
TEST(ReserveTest, AClearedContextKeepsTheRoomOfItsList) {
  GridContext context;
  context.GetSearchInfo(1);
  context.Clear();
  const std::uint64_t before = allocation_count;
  context.GetSearchInfo(1);
  EXPECT_EQ(allocation_count - before, 1u);
}

// A second search of the same graph allocates no more for a long chain than
// for a short one
TEST(ReserveTest, ASecondSearchOfAnyLengthAllocatesTheSame) {
  const auto second_search = [](int64_t length) {
    GridGraph chain;
    for (int64_t id = 0; id < length; ++id) {
      chain.AddEdge(Cell{id}, Cell{id + 1}, 1.0);
    }
    GridContext context;
    Dijkstra::SearchAll(chain, context, Cell{0});
    return AllocationsOf(
        [&] { Dijkstra::SearchAll(chain, context, Cell{0}); });
  };
  EXPECT_EQ(second_search(150000), second_search(10));
}

// The answer is known without a search, and without the context of one
TEST(ReachableTest, BfsAsksNoSearchForAVertexAndItself) {
  Graph<Cell> graph;
  graph.AddEdge(Cell{1}, Cell{2}, 1.0);
  const std::uint64_t before = allocation_count;
  const bool reachable = BFS::IsReachable(&graph, int64_t{1}, int64_t{1});
  EXPECT_EQ(allocation_count - before, 0u);
  EXPECT_TRUE(reachable);
}

// Clear() keeps the arrays of the heap, so a push allocates its map node only
TEST(ReserveTest, AClearedQueueKeepsItsMemory) {
  const std::uint64_t count = 70000;
  DynamicPriorityQueue<int64_t> queue;
  for (std::uint64_t i = 0; i < count; ++i) {
    queue.Push(static_cast<int64_t>(i));
  }
  queue.Clear();
  const std::uint64_t before = allocation_count;
  for (std::uint64_t i = 0; i < count; ++i) {
    queue.Push(static_cast<int64_t>(i));
  }
  EXPECT_EQ(allocation_count - before, count);
}

// The heap doubles its length as it fills up again. It uses all the memory it
// kept before it asks for more, also where that is no power of two.
TEST(ReserveTest, AClearedQueueFillsTheCapacityItWasMadeWith) {
  for (const std::size_t capacity : {3u, 100u, 127u, 129u, 1000u}) {
    ItemQueue queue(capacity);
    // Slot 0 holds no element
    const std::uint64_t count = capacity - 1;
    for (int cycle = 0; cycle < 3; ++cycle) {
      const std::uint64_t before = allocation_count;
      for (std::uint64_t i = 0; i < count; ++i) {
        queue.Push(QueueItem{static_cast<int64_t>(i), static_cast<double>(i)});
      }
      // The map node of each element, and in the first cycle also the
      // buckets of the map
      if (cycle > 0) {
        EXPECT_EQ(allocation_count - before, count)
            << "capacity " << capacity << ", cycle " << cycle;
      }
      queue.Clear();
    }
  }
}

// The copy of the attributes can fail; the fields are copied after it
TEST(AllocationFailureTest, AVertexInfoIsUnchangedByACopyAssignmentThatRanOutOfMemory) {
  using Info = SearchContext<Cell>::SearchVertexInfo;
  Info source;
  source.SetGCost(9.0);
  source.SetParent(3);
  source.SetAttribute("note", std::string(64, 's'));
  const int failures = FailEachAllocationOf<Info>(
      [] {
        Info info;
        info.SetGCost(2.5);
        info.SetChecked(true);
        info.SetAttribute("mine", 7);
        return info;
      },
      [&source](Info& info) { info = source; },
      [](Info& info) {
        return info.GetGCost() == 2.5 && info.GetChecked() &&
               !info.HasParent() && info.GetAttribute<int>("mine") == 7 &&
               !info.HasAttribute("note");
      });
  EXPECT_GT(failures, 0);
}

// Reserve(n) keeps the table from rehashing and the list of touched
// entries from growing, so n new vertices cost one allocation each: the
// entry of the vertex.
TEST(ReserveTest, AReservedContextAllocatesOnlyTheEntryOfEachNewVertex) {
  const std::uint64_t count = 5000;
  GridContext context;
  context.Reserve(count);
  const std::uint64_t before = allocation_count;
  for (std::uint64_t id = 0; id < count; ++id) {
    context.GetSearchInfo(static_cast<int64_t>(id));
  }
  EXPECT_EQ(allocation_count - before, count);
}

// Warming a context as docs/guides/real_time_planning.md says: the first
// search then allocates no more than a second one, and adds no entry
TEST(ReserveTest, AWarmedContextSavesTheFirstSearchItsEntries) {
  const int width = 100;
  const GridGraph grid = MakeGrid(width);
  const Cell start{0};
  const Cell goal{int64_t(width) * width - 1};
  const auto expect_no_entry = [&](const char* name, auto search) {
    SCOPED_TRACE(name);
    GridContext context;
    context.Reserve(grid.GetVertexCount());
    for (auto it = grid.vertex_begin(); it != grid.vertex_end(); ++it) {
      context.GetSearchInfo(it);
    }
    context.Reset();
    const auto run = [&] { EXPECT_FALSE(search(context).empty()); };
    const std::uint64_t first = AllocationsOf(run);
    EXPECT_EQ(context.Size(), grid.GetVertexCount());
    EXPECT_EQ(AllocationsOf(run), first);
  };
  expect_no_entry("Dijkstra", [&](GridContext& context) {
    return Dijkstra::Search(grid, context, start, goal);
  });
  expect_no_entry("AStar", [&](GridContext& context) {
    return AStar::Search(grid, context, start, goal, NoHeuristic);
  });
  expect_no_entry("BFS", [&](GridContext& context) {
    return BFS::Search(grid, context, start, goal);
  });
  expect_no_entry("DFS", [&](GridContext& context) {
    return DFS::Search(grid, context, start, goal);
  });
}

// A context made without a size has room for 1000 vertices, as the comment
// of its constructor says, and for no more in its list of touched entries:
// the next vertex makes that list grow.
TEST(ReserveTest, ADefaultContextHasRoomForAThousandVertices) {
  const std::uint64_t count = 1000;
  GridContext context;
  const std::uint64_t before = allocation_count;
  for (std::uint64_t id = 0; id < count; ++id) {
    context.GetSearchInfo(static_cast<int64_t>(id));
  }
  EXPECT_EQ(allocation_count - before, count);

  const std::uint64_t before_the_next = allocation_count;
  context.GetSearchInfo(static_cast<int64_t>(count));
  EXPECT_GT(allocation_count - before_the_next, 1u);
}

// Two searches that meet half of the vertices each leave an entry for every
// vertex and a list with room for half of them. A search that meets them all
// then makes the list grow, unless Reserve() made the room.
TEST(ReserveTest, AWarmContextHasRoomForALargerSearchAfterReserve) {
  const int half = 5000;
  GridGraph graph;
  for (int id = 0; id + 1 < 2 * half; ++id) {
    if (id + 1 != half) graph.AddEdge(Cell{id}, Cell{id + 1}, 1.0);
  }
  GridContext warm;
  GridContext reserved;
  for (GridContext* context : {&warm, &reserved}) {
    Dijkstra::SearchAll(graph, *context, Cell{0});
    Dijkstra::SearchAll(graph, *context, Cell{half});
  }
  graph.AddEdge(Cell{half - 1}, Cell{half}, 1.0);
  reserved.Reserve(2 * half);
  const auto search = [&graph](GridContext& context) {
    return AllocationsOf(
        [&] { Dijkstra::SearchAll(graph, context, Cell{0}); });
  };
  const std::uint64_t first = search(warm);
  const std::uint64_t again = search(warm);
  EXPECT_GT(first, again);
  EXPECT_EQ(search(reserved), again);
}

// A graph that has the room adds each vertex without another allocation
TEST(ReserveTest, AReservedGraphAllocatesTheSameForEachVertex) {
  const int count = 70000;  // more than 16 bits can hold
  GridGraph graph;
  graph.reserve(count);
  graph.AddVertex(Cell{0});
  const std::uint64_t for_one =
      AllocationsOf([&] { graph.AddVertex(Cell{1}); });
  const std::uint64_t for_the_rest = AllocationsOf([&] {
    for (int id = 2; id < count; ++id) graph.AddVertex(Cell{id});
  });
  EXPECT_EQ(for_the_rest, for_one * (count - 2));
}

// A queue made without a capacity has the capacity of 100 its constructor
// names. Over 150 pushes it grows as a queue made with that number does:
// more often than one made for 200, and less often than one made for 50.
TEST(ReserveTest, ADefaultQueueHasTheCapacityItsConstructorNames) {
  const auto allocations_of_pushes = [](ItemQueue& queue) {
    const std::uint64_t before = allocation_count;
    for (int64_t id = 1; id <= 150; ++id) {
      queue.Push(QueueItem{id, static_cast<double>(id)});
    }
    return allocation_count - before;
  };
  ItemQueue by_default;
  ItemQueue with_capacity(100);
  ItemQueue larger(200);
  ItemQueue smaller(50);
  const std::uint64_t of_default = allocations_of_pushes(by_default);
  EXPECT_EQ(of_default, allocations_of_pushes(with_capacity));
  EXPECT_GT(of_default, allocations_of_pushes(larger));
  EXPECT_LT(of_default, allocations_of_pushes(smaller));
}

// docs/design/priority_queue.md: a queue made from a vector has the capacity
// of twice its length, so it grows as one made with that number does
TEST(ReserveTest, AQueueMadeFromAVectorHasTwiceItsLength) {
  std::vector<QueueItem> items;
  for (int64_t id = 1; id <= 100; ++id) {
    items.push_back(QueueItem{id, static_cast<double>(id)});
  }
  ItemQueue from_vector(items);
  ItemQueue same(200);
  ItemQueue larger(400);
  ItemQueue smaller(120);
  for (const QueueItem& item : items) {
    same.Push(item);
    larger.Push(item);
    smaller.Push(item);
  }
  const auto allocations_of_pushes = [](ItemQueue& queue) {
    const std::uint64_t before = allocation_count;
    for (int64_t id = 101; id <= 250; ++id) {
      queue.Push(QueueItem{id, static_cast<double>(id)});
    }
    return allocation_count - before;
  };
  const std::uint64_t of_vector = allocations_of_pushes(from_vector);
  EXPECT_EQ(of_vector, allocations_of_pushes(same));
  EXPECT_GT(of_vector, allocations_of_pushes(larger));
  EXPECT_LT(of_vector, allocations_of_pushes(smaller));
}

// Each constructor that takes a capacity makes the room for it
TEST(ReserveTest, EveryConstructorOfAQueueTakesItsCapacity) {
  const auto allocations_of_pushes = [](ItemQueue& queue) {
    const std::uint64_t before = allocation_count;
    for (int64_t id = 1; id <= 150; ++id) {
      queue.Push(QueueItem{id, static_cast<double>(id)});
    }
    return allocation_count - before;
  };
  ItemQueue plain(200);
  ItemQueue with_comparator(200, QueueItemLess());
  ItemQueue with_indexer(200, QueueItemLess(), DefaultIndexer<QueueItem>());
  const std::uint64_t expected = allocations_of_pushes(plain);
  EXPECT_EQ(allocations_of_pushes(with_comparator), expected);
  EXPECT_EQ(allocations_of_pushes(with_indexer), expected);
}

// Graph::reserve(n) keeps the vertex table from rehashing while n vertices
// are added. One vertex added to a table with room costs `each`
// allocations; with a rehash among them the n vertices would cost more.
TEST(ReserveTest, AReservedGraphDoesNotRehashWhileItFills) {
  const std::uint64_t count = 5000;
  GridGraph graph;
  graph.reserve(count);
  std::uint64_t before = allocation_count;
  graph.AddVertex(Cell{0});
  const std::uint64_t each = allocation_count - before;
  ASSERT_GT(each, 0u);

  before = allocation_count;
  for (std::uint64_t id = 1; id < count; ++id) {
    graph.AddVertex(Cell{static_cast<int64_t>(id)});
  }
  EXPECT_EQ(allocation_count - before, each * (count - 1));
}

TEST(ReserveTest, AGraphThatHoldsVerticesMakesRoomForMore) {
  const int count = 5000;
  GridGraph graph;
  graph.AddVertex(Cell{0});
  graph.reserve(count);
  const std::uint64_t each =
      AllocationsOf([&] { graph.AddVertex(Cell{1}); });
  const std::uint64_t for_the_rest = AllocationsOf([&] {
    for (int id = 2; id < count; ++id) graph.AddVertex(Cell{id});
  });
  EXPECT_EQ(for_the_rest, each * (count - 2));
}

// docs/design/architecture.md: ClearAll() does not make the table smaller, so
// the graph fills again without a rehash
TEST(ReserveTest, AClearedGraphKeepsItsTable) {
  const int count = 5000;
  GridGraph graph;
  for (int id = 0; id < count; ++id) graph.AddVertex(Cell{id});
  graph.ClearAll();
  const std::uint64_t each =
      AllocationsOf([&] { graph.AddVertex(Cell{0}); });
  const std::uint64_t for_the_rest = AllocationsOf([&] {
    for (int id = 1; id < count; ++id) graph.AddVertex(Cell{id});
  });
  EXPECT_EQ(for_the_rest, each * (count - 1));
}

// A copy assignment that runs out of memory leaves the target as it was
TEST(AllocationFailureTest, AnAttributeMapIsUnchangedByACopyAssignmentThatRanOutOfMemory) {
  AttributeMap source;
  for (int i = 0; i < 8; ++i) {
    source.SetAttribute(std::string(64, static_cast<char>('a' + i)), i);
  }
  const int failures = FailEachAllocationOf<AttributeMap>(
      [] {
        AttributeMap attributes;
        attributes.SetAttribute("kept", 5);
        return attributes;
      },
      [&source](AttributeMap& attributes) { attributes = source; },
      [](AttributeMap& attributes) {
        const AttributeMap copy(attributes);
        return copy.AttributeCount() == 1u &&
               copy.GetAttribute<int>("kept") == 5;
      });
  EXPECT_GT(failures, 1);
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

// 1 -> 2 and a detached vertex 5, which an edge can attach
CellTree MakeTreeWithADetachedVertex() {
  CellTree tree;
  tree.AddEdge(Cell{1}, Cell{2}, 1.0);
  tree.AddEdge(Cell{2}, Cell{5}, 1.0);
  tree.RemoveEdge(Cell{2}, Cell{5});
  return tree;
}

TEST(AllocationFailureTest, TreeAddEdgeChangesNothingWhenItRunsOutOfMemory) {
  const std::string before = Describe(MakeSmallTree().AsGraph());
  const auto unchanged = [&before](const CellTree& tree) {
    return Describe(tree.AsGraph()) == before && IsTheSmallTree(tree);
  };
  EXPECT_GT(FailEachAllocationOf<CellTree>(
                MakeSmallTree,
                [](CellTree& tree) { tree.AddEdge(Cell{5}, Cell{6}, 1.0); },
                unchanged),
            0);

  // The form that returns a flag refuses an edge that breaks the tree and
  // lets a lack of memory through
  const std::string detached = Describe(MakeTreeWithADetachedVertex().AsGraph());
  EXPECT_GT(FailEachAllocationOf<CellTree>(
                MakeTreeWithADetachedVertex,
                [](CellTree& tree) {
                  tree.AddEdgeWithResult(Cell{1}, Cell{5}, 1.0);
                },
                [&detached](const CellTree& tree) {
                  return Describe(tree.AsGraph()) == detached;
                }),
            0);
  CellTree tree = MakeTreeWithADetachedVertex();
  EXPECT_FALSE(tree.AddEdgeWithResult(Cell{5}, Cell{2}, 1.0));  // second parent
  EXPECT_TRUE(tree.AddEdgeWithResult(Cell{1}, Cell{5}, 1.0));
}

}  // namespace
