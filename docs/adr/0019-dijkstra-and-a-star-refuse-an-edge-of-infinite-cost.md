# ADR 0019: Dijkstra and A* refuse an edge of infinite cost

- **Status:** Accepted. Superseded in part by Q26 of [ADR 0021](0021-the-release-of-4-takes-the-recommended-answer-to-four-questions.md): an edge whose cost is the largest finite value of its type is still accepted as an edge cost, and the search now throws when it relaxes it
- **Decided:** 2026-12-28, by the project owner, who took the agent's recommendation on the item of `TODO.md` that waited for this decision.
- **Supersedes:** nothing. It adds a third refused value to the answer to Q1 of [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md), which names negative and NaN costs.

## Decision

A search of `Dijkstra` or `AStar` throws `InvalidArgumentError` for a floating-point edge cost of positive infinity, on an edge out of a vertex it expands. The rule is the one for a negative or NaN cost: every build, every entry point, the edge named in the message, also for an edge to a vertex the search has finished with. (Corrected 2026-12-31: not in a build with `-ffinite-math-only`, which `-ffast-math` includes and which can take the tests of NaN and infinity away. See [Edge Costs a Search Refuses](../guides/advanced_features.md#edge-costs-a-search-refuses).)

`cost_checks::IsUsableEdgeCost()` is the one test both strategies ask. `Graph::ValidateEdgeWeight()` and `ValidateAllEdgeWeights()` refused an infinite weight already.

## Context

A vertex the search has not reached holds `CostTraits<T>::infinity()`, and a vertex is reached by a cost smaller than the one it holds. For `double` that value is the largest finite `double`, not the IEEE infinity above it. A path over an edge of infinite cost costs infinity, which is not smaller, so the edge could never be taken.

Until this decision the two kinds of build disagreed. A build with assertions stopped the program at the edge, in `debug::AssertValidEdgeCost()`. A build with `NDEBUG` passed over the edge and could report "no path" between two vertices that an edge joins. The seventh review round showed both with a probe on 2026-12-28.

## Alternatives rejected

- **Leave it to the assertion.** A release build then drops an edge without a word. The caller cannot tell "no path" from "a path the search could not use", which is the defect that Q1 removed for negative and NaN costs.
- **Treat an edge of infinite cost as an edge that is not there.** Some programs write infinity for "blocked". The library has a way to say that, which is to leave the edge out, and `HasEdge()` would still answer `true` for the edge the search ignores. A search that silently reads a cost as "no edge" is a second meaning for a cost.
- **Refuse every edge cost that is not smaller than `CostTraits<T>::infinity()`**, which for `double` adds the largest finite value. The docs already say that a path must cost less than `infinity()`, and a path reaches that value by its sum as well as by one edge. A check of the edge alone would hold part of that rule. `TODO.md` records the whole of it as a separate question: whether a floating-point path cost that reaches `infinity()` should throw, as an integer one does.

## Consequences

- A program that stores positive infinity as an edge cost and searches over it now gets `InvalidArgumentError` where a release build returned a path around the edge, or no path. Such a program removes the edge, or leaves it out.
- An edge whose cost is the largest finite value of its type is not refused. Its path is not found, as the docs state for any path that costs `infinity()`.
- The check adds one test of the cost for each edge out of an expanded vertex. No measurement of its cost was taken: the machine ran other work when the change was made.
- `BFS` and `DFS` read no cost and refuse none, as before. (Corrected 2027-01-01: this holds for finding a path. The functions that return a `total_cost` add up the costs of the path, and refuse a sum that an integer cost type cannot hold.)
- A cost type that is not arithmetic is not checked, as before.

## Verification

- `BadEdgeCostTest`, instantiated as `NegativeNaNAndInfinite`, runs every test of a refused cost with positive and negative infinity. Four of them failed for positive infinity before the change.
- `BadEdgeCostTest.TheCostsAtTheTopOfTheRange` holds the three values at the boundary for `double`: one step below `infinity()` the path is found, at it the edge is accepted and the path is not found, and positive infinity throws. It holds the first and the last for `float`.
- Planted bugs `w102` and `w103` remove each half of `IsUsableEdgeCost()`; `w13` and `w14` make a strategy accept every cost.
