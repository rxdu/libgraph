// traversal_support.hpp as the only include: a budget is asked, and the
// context its header brings is made
#include "graph/search/traversal_support.hpp"

namespace {
struct Cell {
  int id;
};
}  // namespace

bool UseTraversalSupportAlone() {
  xmotion::SearchContext<Cell> context;
  const xmotion::traversal::SearchBudget<> budget(
      xmotion::SearchLimits::MaxExpansions(3));
  xmotion::traversal::RequireGraph(&context);
  return budget.Exhausted(context.GetNodesExpanded());
}
