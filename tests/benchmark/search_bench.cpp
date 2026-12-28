/*
 * search_bench.cpp
 *
 * Measures one search on a W x W grid with random edge costs, corner to
 * corner: the time, the number of allocations and the bytes allocated.
 * It replaces the global operator new to count, so it is a program of its
 * own and not part of utests. CTest does not run it.
 *
 * Build it optimised and run it on an idle machine:
 *
 *   g++ -std=c++11 -O2 -Iinclude tests/benchmark/search_bench.cpp -o search_bench
 *   ./search_bench [W = 150] [rounds = 31]
 *
 * Each time is the median and the minimum over the rounds. The allocation
 * figures are those of the last round and do not vary between rounds.
 */

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <vector>

#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dijkstra.hpp"

static std::uint64_t g_allocs = 0;
static std::uint64_t g_bytes = 0;
void* operator new(std::size_t n) {
  ++g_allocs;
  g_bytes += n;
  void* p = std::malloc(n);
  if (!p) throw std::bad_alloc();
  return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

using namespace xmotion;

namespace {

struct Cell {
  int64_t id;
};

}  // namespace

static int W = 150;
double Manhattan(Cell a, Cell b) {
  return std::abs(a.id % W - b.id % W) + std::abs(a.id / W - b.id / W);
}

template <typename F>
void Measure(const char* name, int rounds, F run) {
  std::vector<double> ms;
  std::uint64_t allocs = 0, bytes = 0;
  for (int i = 0; i < rounds; ++i) {
    std::uint64_t before = g_allocs, bytes_before = g_bytes;
    auto t0 = std::chrono::steady_clock::now();
    run();
    auto t1 = std::chrono::steady_clock::now();
    allocs = g_allocs - before;
    bytes = g_bytes - bytes_before;
    ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
  }
  std::sort(ms.begin(), ms.end());
  std::printf("%-34s median %7.2f ms  min %7.2f ms  allocations %7llu  bytes %9llu\n", name,
              ms[ms.size() / 2], ms.front(),
              static_cast<unsigned long long>(allocs),
              static_cast<unsigned long long>(bytes));
}

int main(int argc, char** argv) {
  if (argc > 1) W = std::atoi(argv[1]);
  int rounds = argc > 2 ? std::atoi(argv[2]) : 31;
  Graph<Cell, double> grid;
  std::uint32_t seed = 12345;
  for (int y = 0; y < W; ++y) {
    for (int x = 0; x < W; ++x) {
      int64_t id = int64_t(y) * W + x;
      seed = seed * 1664525u + 1013904223u;
      double w1 = 1.0 + (seed >> 16) % 5;
      seed = seed * 1664525u + 1013904223u;
      double w2 = 1.0 + (seed >> 16) % 5;
      if (x + 1 < W) grid.AddUndirectedEdge(Cell{id}, Cell{id + 1}, w1);
      if (y + 1 < W) grid.AddUndirectedEdge(Cell{id}, Cell{id + W}, w2);
    }
  }
  const Cell start{0}, goal{int64_t(W) * W - 1};
  std::size_t length = 0;

  Measure("Dijkstra, new context", rounds, [&] {
    SearchContext<Cell> context;
    length = Dijkstra::Search(grid, context, start, goal).size();
  });
  SearchContext<Cell> reused;
  Dijkstra::Search(grid, reused, start, goal);
  Measure("Dijkstra, reused context", rounds, [&] {
    length = Dijkstra::Search(grid, reused, start, goal).size();
  });
  Measure("A*, new context", rounds, [&] {
    SearchContext<Cell> context;
    length = AStar::Search(grid, context, start, goal, Manhattan).size();
  });
  Measure("BFS, new context", rounds, [&] {
    SearchContext<Cell> context;
    length = BFS::Search(grid, context, start, goal).size();
  });
  // A timeout that does not pass: what the questions of a search with limits
  // cost
  const SearchLimits a_minute = SearchLimits::Timeout(60000);
  Measure("Dijkstra, with a timeout", rounds, [&] {
    SearchContext<Cell> context;
    length = Dijkstra::SearchWithLimits(grid, context, start, goal, a_minute)
                 .path.size();
  });
  Measure("A*, with a timeout", rounds, [&] {
    SearchContext<Cell> context;
    length = AStar::SearchWithLimits(grid, context, start, goal, Manhattan,
                                     a_minute)
                 .path.size();
  });
  Measure("BFS, with a timeout", rounds, [&] {
    SearchContext<Cell> context;
    length =
        BFS::SearchWithLimits(grid, context, start, goal, a_minute).path.size();
  });
  std::printf("vertices %d, last path length %zu, sizeof(SearchVertexInfo) %zu\n", W * W, length, sizeof(SearchContext<Cell>::SearchVertexInfo));
  return 0;
}
