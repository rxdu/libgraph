#include <execinfo.h>
#include <malloc.h>
#include <new>
#include <map>
#include "common.hpp"
static bool rec = false; static long na = 0, nf = 0; static std::size_t bytes = 0, biggest = 0;
struct Rec { void* f[12]; int n; std::size_t sz; };
static Rec recs[200000]; static int nrec = 0; static bool want_sites = false;
void* operator new(std::size_t n) {
  void* p = std::malloc(n ? n : 1); if (!p) throw std::bad_alloc();
  if (rec) { rec = false; ++na; bytes += n; biggest = std::max(biggest, n);
    if (want_sites && nrec < 200000) { recs[nrec].n = backtrace(recs[nrec].f, 12); recs[nrec].sz = n; ++nrec; } rec = true; }
  return p; }
void operator delete(void* p) noexcept { if (rec && p) ++nf; std::free(p); }
void operator delete(void* p, std::size_t) noexcept { if (rec && p) ++nf; std::free(p); }
template <class F> void Count(const char* name, F f) {
  na = nf = 0; bytes = biggest = 0; rec = true; f(); rec = false;
  std::printf("%-34s allocs %5ld  frees-in-call %5ld  bytes %9zu  largest %9zu\n", name, na, nf, bytes, biggest);
}
int main(int argc, char** argv) {
  if (argc > 1) W = std::atoi(argv[1]); want_sites = argc > 2;
  G g; Grid(g, W); const Cell s{0}, t{int64_t(W) * W - 1}; 
  std::vector<Cell> goals{t, Cell{int64_t(W) * W - 2}, Cell{int64_t(W) * W - W}};
  SearchLimits lim = SearchLimits::Timeout(600000);
  { Ctx c; long before; (void)before; Count("Dijkstra, cold context", [&]{ Dijkstra::Search(g, c, s, t); }); }
  Ctx c; Warm(g, c);
  std::size_t sz = c.Size();
  { Path<Cell> p; Count("Dijkstra Search, warmed by API", [&]{ p = Dijkstra::Search(g, c, s, t); }); std::printf("   path %zu, entries before/after %zu/%zu\n", p.size(), sz, c.Size()); }
  if (want_sites) { for (int i = 0; i < nrec; ++i) { if (recs[i].n && i >= 0) { std::printf("SITE %zu", recs[i].sz); for (int k = 1; k < recs[i].n; ++k) std::printf(" %p", recs[i].f[k]); std::printf("\n"); } } return 0; }
  PathResult<Cell> r; MultiGoalResult<Cell> m; Path<Cell> p;
  Count("Dijkstra SearchWithResult", [&]{ r = Dijkstra::SearchWithResult(g, c, s, t); });
  Count("Dijkstra SearchWithLimits", [&]{ r = Dijkstra::SearchWithLimits(g, c, s, t, lim); });
  Count("Dijkstra limit hit (no path)", [&]{ r = Dijkstra::SearchWithLimits(g, c, s, t, SearchLimits::MaxExpansions(W*W/2)); });
  Count("Dijkstra SearchMultiGoal, 3 goals", [&]{ m = Dijkstra::SearchMultiGoal(g, c, s, goals); });
  Count("AStar Search", [&]{ p = AStar::Search(g, c, s, t, Manhattan); });
  Count("AStar SearchWithLimits", [&]{ r = AStar::SearchWithLimits(g, c, s, t, Manhattan, lim); });
  Count("AStar SearchMultiGoal, 3 goals", [&]{ m = AStar::SearchMultiGoal(g, c, s, goals, Manhattan); });
  Count("BFS Search", [&]{ p = BFS::Search(g, c, s, t); });
  Count("BFS SearchWithLimits", [&]{ r = BFS::SearchWithLimits(g, c, s, t, lim); });
  Count("BFS SearchMultiGoal, 3 goals", [&]{ m = BFS::SearchMultiGoal(g, c, s, goals); });
  Count("DFS Search", [&]{ p = DFS::Search(g, c, s, t); });
  Count("DFS SearchWithLimits", [&]{ r = DFS::SearchWithLimits(g, c, s, t, lim); });
  Count("Reset after a search", [&]{ c.Reset(); });
  Count("UpdateVertex-like: new edge cost", [&]{ g.AddEdge(Cell{0}, Cell{1}, 2.0); });
  Count("FindEdge + write cost in place", [&]{ auto v = g.FindVertex(Cell{0}); auto e = v->FindEdge(Cell{1}); e->cost = 3.0; });
  G bad; bad.AddEdge(Cell{0}, Cell{1}, -1.0); bad.AddEdge(Cell{1}, Cell{2}, 1.0); Ctx bc; Warm(bad, bc);
  Count("a refused edge cost (throw+catch)", [&]{ try { Dijkstra::Search(bad, bc, Cell{0}, Cell{2}); } catch (const std::exception&) {} });
}
