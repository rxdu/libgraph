# ADR 0002: A* requires a consistent heuristic

- **Status:** Accepted
- **Decided:** 2026-12-24, by the project owner

## Decision

A* expands each vertex at most once. It returns a shortest path when the heuristic `h` is consistent:

- `h(a) <= cost(a, b) + h(b)` for every edge from `a` to `b`
- `h(goal) == 0`

The library does not check that the heuristic is consistent. A consistent heuristic is also admissible, which means it never overestimates the remaining cost.

- Corrected on 2026-12-31: this record said that the library does not check the heuristic at all. Since 4.0.0, `AStar` over an arithmetic cost type refuses a value that is negative, NaN or infinite ([ADR 0023](0023-a-heuristic-value-that-is-nan-negative-or-infinite-gets-one-rule-in-every-build.md)).

The code is `ExpandNeighbors` in `include/graph/search/search_algorithm.hpp`, which skips a successor that was expanded before.

## Context

The docs promised the optimal path for any admissible heuristic. The search does not deliver that. A review of the test suite after issue #25 found the difference with this graph:

| Edge | Cost |
|---|---|
| 0 → 1 | 1 |
| 0 → 2 | 1 |
| 1 → 3 | 1 |
| 2 → 3 | 3 |
| 3 → 4 | 10 |

The heuristic to goal 4 is 11 at vertex 1 and 0 elsewhere. It never overestimates: the remaining cost from vertex 1 is 11. It is not consistent: `h(1) = 11` exceeds `cost(1, 3) + h(3) = 1`. A* expands vertex 3 through vertex 2 first, then skips the cheaper route through vertex 1. It returns 0, 2, 3, 4 at cost 14. The shortest path is 0, 1, 3, 4 at cost 12.

## Why this design

- A* that expands each vertex once is the closed-list form given in algorithm references, and those references state its optimality for a consistent heuristic.
- One expansion per vertex keeps `nodes_expanded` at or below the vertex count, which gives `SearchLimits::max_expansions` a fixed meaning.
- The requirement is the same kind as admissibility, which the library cannot check either. A heuristic that overestimates already returns a longer path without a warning.
- Straight-line distance is consistent when every edge costs at least the straight-line distance between its two vertices.

## Alternatives rejected

### Expand a vertex again when a cheaper route reaches it

This form returns a shortest path for any admissible heuristic. It was rejected because a vertex can then be expanded many times, so `nodes_expanded` can exceed the vertex count and an expansion limit no longer bounds the vertices visited. It would also add a branch to the search loop for a case that a consistent heuristic never reaches.

## Consequences

- The docs state the requirement in one place, "Heuristic Requirements" in `docs/design/search_algorithms.md`. The tutorial, the API reference and the Doxygen main page say "consistent" where they said "admissible".
- With an admissible heuristic that is not consistent, A* still returns a valid path from start to goal. The path can cost more than the shortest one.
- Dijkstra is unaffected: it uses no heuristic.

## Verification

- `tests/unit_test/search_reference_test.cpp` checks A* against a Bellman-Ford reference under three consistent heuristics: zero, half the remaining distance, and the exact remaining distance.
- The graph above was run by hand at v3.1.0 and at commit `3fa851d`, with the results stated. It is not in the test suite, because the result for a heuristic that is not consistent is not a contract.
