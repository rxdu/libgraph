// vertex.hpp as the only include: two vertices and an edge between them
#include "graph/vertex.hpp"

namespace {
struct Cell {
  int id;
};
using Indexer = xmotion::DefaultIndexer<Cell>;
}  // namespace

bool UseVertexAlone() {
  xmotion::Vertex<Cell, double, Indexer> a(Cell{1}, 1);
  xmotion::Vertex<Cell, double, Indexer> b(Cell{2}, 2);
  a.edges_to.emplace_back(&a, &b, 1.0);
  b.vertices_from.push_back(&a);
  return a.FindEdge(2) != a.edge_end() && a.CheckNeighbour(2) &&
         a.GetNeighbours().size() == 1;
}
