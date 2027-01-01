#include <new>
#include "common.hpp"
static std::uint64_t allocs = 0;
void* operator new(std::size_t n) { ++allocs; void* p = std::malloc(n ? n : 1); if (!p) throw std::bad_alloc(); return p; }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
struct Q { std::vector<double> u; void Print(const char* n) { std::sort(u.begin(), u.end());
  std::printf("  %-52s n %4zu  median %9.1f  largest %9.1f us\n", n, u.size(), u[u.size() / 2], u.back()); } };
int main(int argc, char** argv) {
  const int w = std::atoi(argv[1]), rounds = std::atoi(argv[2]); W = w;
  G g; Grid(g, w); const Cell s{0}, t{int64_t(w) * w - 1};
  Ctx c; std::uint64_t n0 = allocs; auto a = Clock::now(); Warm(g, c); auto b = Clock::now();
  std::printf("%d vertices: warming %.2f ms, %llu allocations, Size() %zu\n", w * w, Us(a, b) / 1000, (unsigned long long)(allocs - n0), c.Size());
  auto count = [&](const char* name, auto f) { std::uint64_t x = allocs; f(); std::uint64_t first = allocs - x; x = allocs; f(); std::printf("  %-10s allocations: first search %llu, second %llu, Size() %zu\n", name, (unsigned long long)first, (unsigned long long)(allocs - x), c.Size()); };
  count("Dijkstra", [&] { Dijkstra::Search(g, c, s, t); });
  count("AStar", [&] { AStar::Search(g, c, s, t, Manhattan); });
  Q full, reset, with4, without4; int hit = 0;
  for (int r = 0; r < rounds; ++r) {
    a = Clock::now(); { auto x = Dijkstra::SearchWithLimits(g, c, s, t, SearchLimits::Timeout(5000)); if (!x.found) return 1; } b = Clock::now(); full.u.push_back(Us(a, b));
    a = Clock::now(); c.Reset(); b = Clock::now(); reset.u.push_back(Us(a, b));
    a = Clock::now(); { auto x = Dijkstra::SearchWithLimits(g, c, s, t, SearchLimits::Timeout(1)); b = Clock::now(); hit += x.limit_reached; } with4.u.push_back(Us(a, b) - 1000);
    { auto x = Dijkstra::Search(g, c, s, t); }
    a = Clock::now(); { auto x = Dijkstra::SearchWithLimits(g, c, s, t, SearchLimits::Timeout(1)); b = Clock::now(); hit += x.limit_reached; } without4.u.push_back(Us(a, b) - 1000);
  }
  std::printf("  limit hit %d of %d\n", hit, 2 * rounds);
  full.Print("full search, corner to corner"); reset.Print("Reset() after it"); with4.Print("past a 1 ms timeout, Reset() called after use"); without4.Print("past a 1 ms timeout, no Reset() by the program");
}
