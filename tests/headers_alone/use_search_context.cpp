// search_context.hpp as the only include: a context is made and used
#include "graph/search/search_context.hpp"

namespace {
struct Cell {
  int id;
};
}  // namespace

std::size_t UseSearchContextAlone() {
  xmotion::SearchContext<Cell> context;
  context.GetSearchInfo(7).SetGCost(1.5);
  context.Reset();
  return context.Size();
}
