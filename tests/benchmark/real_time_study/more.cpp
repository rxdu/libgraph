#include <atomic>
#include <cstring>
#include <sys/resource.h>
#include <thread>
#include "proto.hpp"
struct Q { std::vector<double> u; void Print(const char* n, double faults) { std::sort(u.begin(), u.end()); auto q = [&](double p) { return u[std::min(u.size() - 1, std::size_t(p * u.size()))]; }; std::printf("  %-44s min %7.0f median %7.0f  p99 %7.0f  p99.9 %7.0f max %7.0f us  faults/call %.0f\n", n, u[0], q(.5), q(.99), q(.999), u.back(), faults); } };
template <class F> void Run(const char* n, int R, F f) { Q q; rusage a, b; getrusage(RUSAGE_THREAD, &a); for (int r = 0; r < R; ++r) { auto x = Clock::now(); f(); auto y = Clock::now(); q.u.push_back(Us(x, y)); } getrusage(RUSAGE_THREAD, &b); q.Print(n, double(b.ru_minflt - a.ru_minflt) / R); }
int main(int, char** argv) {
  const std::string mode = argv[1]; W = 150; G g; Grid(g, W); Cell s{0}, t{int64_t(W) * W - 1}; Ctx c; Warm(g, c); P1 p1(g.GetVertexCount()); Flat f(g); P2 p2(f); p2.Search(f, s, t, Never()); Ctx c1; Warm(g, c1); Ctx cd; Warm(g, cd);
  if (mode == "freeze") { for (int w : {150, 300, 1000}) { G h; Grid(h, w); auto a = Clock::now(); Flat x(h); auto b = Clock::now(); P2 y(x); auto d = Clock::now(); Ctx k; auto e = Clock::now(); Warm(h, k); auto z = Clock::now(); std::printf("  %7d vertices: flat copy %8.0f us, its workspace %6.0f us, warming a 4.0.0 context %8.0f us; flat graph %.1f MB + workspace %.1f MB\n", w * w, Us(a, b), Us(b, d), Us(e, z), (x.id.size() * 20.0 + x.to.size() * 12.0) / 1e6, w * w * 48.0 / 1e6); } return 0; }
  if (mode == "solo") { Run("4.0.0 warm Dijkstra, alone", 2500, [&] { auto p = Dijkstra::Search(g, c, s, t); }); Run("prototype 1, alone", 2500, [&] { p1.Search(g, c1, s, t); }); Run("prototype 2, alone", 2500, [&] { p2.Search(f, s, t, Never()); }); return 0; }
  std::atomic<bool> stop{false}; std::vector<std::thread> bg; if (mode == "busy") for (int i = 0; i < 4; ++i) bg.emplace_back([&, i] { unsigned x = i + 1; while (!stop) { x = x * 1664525u + 1013904223u; std::size_t n = 1 << (20 + x % 4); char* m = static_cast<char*>(std::malloc(n)); for (std::size_t k = 0; k < n; k += 4096) m[k] = 1; std::free(m); } });
  Run("4.0.0 warm Dijkstra", 1500, [&] { auto p = Dijkstra::Search(g, c, s, t); }); Run("4.0.0 warm BFS", 1500, [&] { auto p = BFS::Search(g, cd, s, t); }); Run("4.0.0 warm DFS", 800, [&] { auto p = DFS::Search(g, cd, s, t); }); Run("prototype 1", 1500, [&] { p1.Search(g, c1, s, t); }); Run("prototype 2", 1500, [&] { p2.Search(f, s, t, Never()); });
  stop = true; for (auto& b : bg) b.join();
}
