#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
#include "graph/graph.hpp"
#include "graph/search/astar.hpp"
#include "graph/search/bfs.hpp"
#include "graph/search/dfs.hpp"
#include "graph/search/dijkstra.hpp"
using namespace xmotion;
struct Cell { int64_t id; };
using G = Graph<Cell, double>;
using Ctx = SearchContext<Cell>;
static int W = 150;
inline double Manhattan(Cell a, Cell b) {
  return std::abs(double(a.id % W - b.id % W)) + std::abs(double(a.id / W - b.id / W));
}
inline void Grid(G& g, int w) {
  std::uint32_t s = 12345;
  for (int y = 0; y < w; ++y) for (int x = 0; x < w; ++x) {
    int64_t id = int64_t(y) * w + x;
    s = s * 1664525u + 1013904223u; double a = 1.0 + (s >> 16) % 5;
    s = s * 1664525u + 1013904223u; double b = 1.0 + (s >> 16) % 5;
    if (x + 1 < w) g.AddUndirectedEdge(Cell{id}, Cell{id + 1}, a);
    if (y + 1 < w) g.AddUndirectedEdge(Cell{id}, Cell{id + w}, b);
  }
}
// warms a context for every vertex of the graph through the public API
inline void Warm(const G& g, Ctx& c) {
  c.Reserve(g.GetVertexCount());
  for (auto it = g.vertex_begin(); it != g.vertex_end(); ++it) c.GetSearchInfo(it->vertex_id);
  c.Reset();
}
using Clock = std::chrono::steady_clock;
inline double Us(Clock::time_point a, Clock::time_point b) { return std::chrono::duration<double, std::micro>(b - a).count(); }
