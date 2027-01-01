#include "proto.hpp"
// A path through H hubs, each with D edges to leaves; the edge along the path is the last of each hub
int main() {
  for (int D : {100, 1000, 10000}) { const int H = 100; G g; int64_t leaf = 1000000; for (int h = 0; h < H; ++h) { for (int k = 0; k < D; ++k) g.AddEdge(Cell{h}, Cell{leaf + k}, 1000.0 + k); g.AddEdge(Cell{h}, Cell{h + 1}, 1.0); }
    Ctx c; Warm(g, c); double a1 = 1e18, a2 = 1e18; for (int r = 0; r < 20; ++r) { Dijkstra::Search(g, c, Cell{0}, Cell{H}); auto a = Clock::now(); auto p = c.ReconstructPath(&g, H); auto b = Clock::now(); double cost; auto q = c.ReconstructPath(&g, H, cost); auto d = Clock::now(); a1 = std::min(a1, Us(a, b)); a2 = std::min(a2, Us(b, d)); }
    std::printf("path of %d hubs, %6d edges each: path only %7.1f us, path with cost %9.1f us\n", H, D, a1, a2); }
}
