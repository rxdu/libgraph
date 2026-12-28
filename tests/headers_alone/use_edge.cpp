// edge.hpp as the only include: an edge holds pointers to its vertices, so
// it needs no more than their declaration
#include "graph/edge.hpp"

namespace {
struct Cell {
  int id;
};
struct Indexer {};
}  // namespace

bool UseEdgeAlone() {
  xmotion::Edge<Cell, double, Indexer> edge(nullptr, nullptr, 2.0);
  xmotion::Edge<Cell, double, Indexer> other(nullptr, nullptr, 3.0);
  edge.SetCost(3.0);
  return edge == other && edge.GetSource() == nullptr;
}
