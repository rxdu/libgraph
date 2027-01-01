#include <set>
#include <unordered_map>
#include "proto.hpp"
static void Survey() {
  std::printf("largest bucket of libstdc++'s table, 300x300 cells, by how the id is made\n"); struct Sch { const char* n; int64_t (*f)(int64_t, int64_t); };
  Sch ss[] = {{"y*width+x", [](int64_t x, int64_t y) { return y * 300 + x; }}, {"(x<<32)|y", [](int64_t x, int64_t y) { return (x << 32) | y; }}, {"(x<<16)|y", [](int64_t x, int64_t y) { return (x << 16) | y; }}, {"x*10000+y", [](int64_t x, int64_t y) { return x * 10000 + y; }}, {"x*1000000+y", [](int64_t x, int64_t y) { return x * 1000000 + y; }}, {"Cantor pairing", [](int64_t x, int64_t y) { return (x + y) * (x + y + 1) / 2 + y; }}, {"(x<<32)|y, x and y in steps of 50", [](int64_t x, int64_t y) { return ((x * 50) << 32) | (y * 50); }}};
  for (auto& s : ss) { std::unordered_map<int64_t, int> m; for (int y = 0; y < 300; ++y) for (int x = 0; x < 300; ++x) m[s.f(x, y)]; std::size_t big = 0; double walk = 0; for (std::size_t b = 0; b < m.bucket_count(); ++b) { std::size_t k = m.bucket_size(b); big = std::max(big, k); walk += k * (k + 1) / 2.0; } std::printf("  %-36s buckets %7zu  largest %4zu  mean steps per find %.2f\n", s.n, m.bucket_count(), big, walk / m.size()); }
}
int main(int argc, char** argv) {
  if (argc < 2) { Survey(); return 0; }
  for (int w : {30, 60, 100}) { std::unordered_map<int64_t, int> probe; for (int i = 0; i < w * w; ++i) probe[i]; const int64_t B = probe.bucket_count();
    for (int64_t m : {int64_t(1), B}) { G g; for (int y = 0; y < w; ++y) for (int x = 0; x < w; ++x) { int64_t i = int64_t(y) * w + x; if (x + 1 < w) g.AddUndirectedEdge(Cell{i * m}, Cell{(i + 1) * m}, 1.0 + (i * 7) % 5); if (y + 1 < w) g.AddUndirectedEdge(Cell{i * m}, Cell{(i + w) * m}, 1.0 + (i * 11) % 5); }
      Ctx c(1); for (auto it = g.vertex_begin(); it != g.vertex_end(); ++it) c.GetSearchInfo(it->vertex_id); c.Reset(); Flat f(g); P2 p(f); double best = 1e18, fb = 1e18, over = 0; for (int r = 0; r < 3; ++r) { auto a = Clock::now(); auto q = Dijkstra::Search(g, c, Cell{0}, Cell{(int64_t(w) * w - 1) * m}); auto b = Clock::now(); best = std::min(best, Us(a, b)); a = Clock::now(); p.Search(f, Cell{0}, Cell{(int64_t(w) * w - 1) * m}, Never()); b = Clock::now(); fb = std::min(fb, Us(a, b)); a = Clock::now(); auto l = Dijkstra::SearchWithLimits(g, c, Cell{0}, Cell{(int64_t(w) * w - 1) * m}, SearchLimits::Timeout(1)); b = Clock::now(); if (l.limit_reached) over = std::max(over, Us(a, b) - 1000); }
      std::printf("%6d vertices, ids in steps of %6lld: 4.0.0 %10.0f us (past a 1 ms timeout by %6.0f us)   prototype 2 %6.0f us\n", w * w, (long long)m, best, over, fb); } }
}
