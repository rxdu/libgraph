#include <sys/resource.h>
#include "proto.hpp"
struct Q { std::vector<double> u; void Print(const char* n) { std::sort(u.begin(), u.end()); auto q = [&](double p) { return u[std::min(u.size() - 1, std::size_t(p * u.size()))]; }; std::printf("  %-58s median %8.0f  p99 %8.0f  max %8.0f us\n", n, q(.5), q(.99), u.back()); } };
int main() {
  for (int w : {150, 300, 1000}) { W = w; G g; Grid(g, W); Cell s{0}, t{int64_t(W) * W - 1}; Ctx c; Warm(g, c); int R = w == 1000 ? 12 : 200; Flat f(g); P2 p(f);
    Q reset, full, late1, late0, flat; int hit = 0;
    for (int r = 0; r < R; ++r) { auto a = Clock::now(); { auto x = Dijkstra::Search(g, c, s, t); } auto b = Clock::now(); full.u.push_back(Us(a, b));
      a = Clock::now(); auto x = Dijkstra::SearchWithLimits(g, c, s, t, SearchLimits::Timeout(1)); b = Clock::now(); hit += x.limit_reached; late1.u.push_back(Us(a, b) - 1000);
      a = Clock::now(); x = Dijkstra::SearchWithLimits(g, c, s, t, SearchLimits::Timeout(1)); b = Clock::now(); late0.u.push_back(Us(a, b) - 1000);
      { auto y = Dijkstra::Search(g, c, s, t); } a = Clock::now(); c.Reset(); b = Clock::now(); reset.u.push_back(Us(a, b));
      p.Search(f, s, t, Never()); a = Clock::now(); auto dl = a + std::chrono::microseconds(1000); p.Search(f, s, t, [dl](std::size_t k) { return k % 100 == 0 && Clock::now() >= dl; }); b = Clock::now(); flat.u.push_back(Us(a, b) - 1000); }
    std::printf("%d vertices (limit hit %d of %d)\n", w * w, hit, R); full.Print("full search"); reset.Print("Reset() after a full search"); late1.Print("time past a 1 ms timeout, previous search was full"); late0.Print("time past a 1 ms timeout, previous search was short"); flat.Print("prototype 2, time past 1 ms, previous search was full"); }
}
