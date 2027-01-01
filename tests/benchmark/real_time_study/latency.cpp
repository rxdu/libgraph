#include <malloc.h>
#include <new>
#include <sys/resource.h>
#include "proto.hpp"
static char* arena = nullptr; static std::size_t used = 0; static bool use_arena = false; static long na = 0; const std::size_t kArena = 64 << 20;
void* operator new(std::size_t n) { ++na; if (use_arena) { n = (n + 15) & ~std::size_t(15); if (used + n > kArena) std::abort(); void* p = arena + used; used += n; return p; } void* p = std::malloc(n ? n : 1); if (!p) throw std::bad_alloc(); return p; }
inline bool In(void* p) { return p >= arena && p < arena + kArena; }
void operator delete(void* p) noexcept { if (!In(p)) std::free(p); }
void operator delete(void* p, std::size_t) noexcept { if (!In(p)) std::free(p); }
struct S { const char* name; std::vector<double> us; long faults = 0, sw = 0, allocs = 0; };
static rusage RU() { rusage r; getrusage(RUSAGE_THREAD, &r); return r; }
int main(int argc, char** argv) {
  W = std::atoi(argv[1]); int R = std::atoi(argv[2]);
  arena = static_cast<char*>(std::malloc(kArena)); for (std::size_t i = 0; i < kArena; i += 4096) arena[i] = 1;
  G g; Grid(g, W); Cell s{0}, t{int64_t(W) * W - 1}; Ctx warm; Warm(g, warm); Ctx c1; Warm(g, c1); P1 p1(g.GetVertexCount()); Flat f(g); P2 p2(f);
  Dijkstra::Search(g, warm, s, t); p1.Search(g, c1, s, t); p2.Search(f, s, t, Never()); double want = Dijkstra::SearchWithResult(g, warm, s, t).total_cost;
  if (p1.cost != want || p2.cost != want) { std::printf("MISMATCH %f %f %f\n", want, p1.cost, p2.cost); return 1; }
  std::printf("grid %dx%d, cost %.0f, path %zu (p1 %zu p2 %zu)\n", W, W, want, p2.path.size(), p1.path.size(), p2.path.size());
  std::vector<S> v(6); const char* nm[] = {"busy loop, no library", "4.0.0, new context each call", "4.0.0, warm context", "4.0.0, warm, allocator = arena", "prototype 1: buffers reused", "prototype 2: flat graph"};
  for (int i = 0; i < 6; ++i) { v[i].name = nm[i]; v[i].us.reserve(R); }
  volatile double sink = 0; long spin = 1000000; { auto a = Clock::now(); for (long i = 0; i < spin; ++i) sink = sink + 1; auto b = Clock::now(); auto x = Clock::now(); Dijkstra::Search(g, warm, s, t); auto y = Clock::now(); spin = long(spin * Us(x, y) / Us(a, b)); }
  for (int r = 0; r < R; ++r) for (int k = 0; k < 6; ++k) {
    rusage u0 = RU(); long n0 = na; auto a = Clock::now();
    if (k == 0) for (long i = 0; i < spin; ++i) sink = sink + 1;
    else if (k == 1) { Ctx c; auto p = Dijkstra::Search(g, c, s, t); sink = p.size(); }
    else if (k == 2) { auto p = Dijkstra::Search(g, warm, s, t); sink = p.size(); }
    else if (k == 3) { use_arena = true; used = 0; { auto p = Dijkstra::Search(g, warm, s, t); sink = p.size(); } use_arena = false; }
    else if (k == 4) p1.Search(g, c1, s, t); else p2.Search(f, s, t, Never());
    auto b = Clock::now(); rusage u1 = RU(); v[k].us.push_back(Us(a, b)); v[k].faults += u1.ru_minflt - u0.ru_minflt; v[k].sw += u1.ru_nivcsw - u0.ru_nivcsw; v[k].allocs = na - n0; }
  std::printf("%-32s %8s %8s %8s %8s %8s %9s %7s %7s\n", "us", "min", "median", "p99", "p99.9", "max", "faults/c", "switch", "allocs");
  for (auto& x : v) { auto& u = x.us; std::sort(u.begin(), u.end()); auto q = [&](double p) { return u[std::min(u.size() - 1, std::size_t(p * u.size()))]; };
    std::printf("%-32s %8.0f %8.0f %8.0f %8.0f %8.0f %9.1f %7ld %7ld\n", x.name, u[0], q(.5), q(.99), q(.999), u.back(), double(x.faults) / R, x.sw, x.allocs); }
}
