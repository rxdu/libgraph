# ADR 0009: A vertex's g cost is the cost of the path to it

- **Status:** Accepted. [ADR 0010](0010-total-cost-is-summed-from-the-edges-of-the-path.md) supersedes the sentence that makes `total_cost` the goal's g cost, and the rejection of summing the edge costs. [ADR 0016](0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) supersedes what this record says of `BfsStrategy` and `DfsStrategy`, which 4.0.0 removed with the planted bugs `x1` to `x7`; those ids now name other planted bugs.
- **Decided:** 2026-12-25. The project owner asked for `total_cost` to be fixed at its cause. The agent chose the design below.

## Decision

Every search strategy keeps in a vertex's g cost the cost of the path from the start to that vertex through the vertex's current parent. The start's g cost is zero. When `RelaxVertex` returns true, the successor's g cost is the current vertex's g cost plus the edge cost.

`SearchAlgorithm` reports the goal's g cost as `total_cost`.

A strategy that orders the open list by something other than path cost keeps that key in the f cost and returns it from `GetPriority`:

| Strategy | g cost | f cost, the priority |
|---|---|---|
| `DijkstraStrategy` | path cost | path cost |
| `AStarStrategy` | path cost | path cost plus heuristic |
| `BfsStrategy` | path cost | depth, the number of edges from the start |
| `DfsStrategy` | path cost | timestamp |

`BfsStrategy` and `DfsStrategy` decide whether a vertex has been reached from its open-list flag, not from its g cost.

## Context

`SearchAlgorithm::SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal` copy the goal's g cost into `total_cost`. That is the cost of the path for `DijkstraStrategy` and `AStarStrategy`.

Through v3.4.0, `BfsStrategy` kept the depth in the g cost and `DfsStrategy` kept a timestamp there, because both returned the g cost as the priority. A program run on 2026-12-25 against v3.4.0 printed these values:

| Strategy | Path returned | Cost of its edges | `total_cost` |
|---|---|---|---|
| `DfsStrategy` | `0 2 3 1` | 3 | -5 |
| `BfsStrategy` | `0 1` | 10 | 1 |

The paths were correct. No test read `total_cost` with either strategy.

`BfsStrategy` also took a successor for unreached when its g cost read as `CostTraits<Transition>::infinity()`, the value an unset g cost reads as. `DfsStrategy` did the same for a cost type that is not arithmetic.

## Why this design

- `AStarStrategy` already separates the two roles: the g cost is the path cost and the f cost is the priority. The same split gives the g cost one meaning in every strategy.
- `DijkstraStrategy`, `AStarStrategy` and the loop of `SearchAlgorithm` are unchanged, so the searches the library runs itself cost what they did.
- A caller who reads a vertex's g cost from the `SearchContext` after a search gets a path cost, whichever strategy ran.
- With a real path cost in the g cost, a reached vertex can hold the value an unset one reads as: an edge of that cost is enough. The open-list flag is exact, because `SearchAlgorithm` calls `RelaxVertex` only for a vertex it has not expanded, and such a vertex is either in the open list or unreached.

## Alternatives rejected

- **Sum the edge costs of the returned path in `SearchAlgorithm`.** It adds a pass over the path, with an edge lookup per step, to every result of a Dijkstra or A* search, which already holds the answer. It also leaves a timestamp or a depth in the g cost that a caller can read from the context.
- **Document `total_cost` as undefined for the two strategies.** The functions exist and return a number that looks like a cost. A caller cannot tell from the value that it is not one.
- **A new field for the ordering key.** It adds a member to every `SearchVertexInfo` for two strategies that leave the f cost free.

## Consequences

- After a search with `BfsStrategy` or `DfsStrategy`, a vertex's g cost is a path cost. Its f cost is the depth or the timestamp. A caller who read the depth or the timestamp from the g cost reads the f cost instead.
- `DfsStrategy` now adds costs. A cost type that is not arithmetic needs `operator+` to be used with it, as it already did for the other three strategies.
- Both strategies add the edge costs along every path they follow, and a depth-first path can be much longer than the shortest one. An integer cost type must be able to hold the cost of the longest path the search follows; through v3.4.0 the two strategies never added edge costs for an arithmetic type. Known from the code; no test runs an integer cost type near its limit.
- `tests/unit_test/search_reference_test.cpp` runs both strategies through the three entry points on every generated graph. It compares `total_cost`, and the g cost of each vertex on the path, with the path's cost summed from the reference's arcs. Three tests cover an edge of the largest cost and a cost type that is not arithmetic. Planted bugs `x1` to `x7` put the defects back.
- The two strategies stay deprecated ([ADR 0007](0007-the-unused-search-strategies-are-deprecated.md)). This record does not decide what replaces them.
