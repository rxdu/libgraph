# ADR 0010: `total_cost` is summed from the edges of the returned path

- **Status:** Accepted. [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md) supersedes the remark that `GetEdgeWeight` returns `Transition{}` for a missing edge (Q6): it throws. [ADR 0016](0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) removes `BfsStrategy` and `DfsStrategy`, so of the four strategies this record names, those of `Dijkstra` and `AStar` are left.
- **Decided:** 2026-12-26. The project owner decided that what `total_cost` means is a matter of correctness and may not depend on which field a search uses to track a value, and approved summing the edges of the returned path. The agent chose where the sum is taken and the alternatives below.
- **Supersedes:** the sentence of [ADR 0009](0009-the-g-cost-is-the-cost-of-the-path.md) that makes `total_cost` the goal's g cost, and its rejection of summing the edge costs. The rest of ADR 0009 stands.

## Decision

`PathResult::total_cost` and `MultiGoalResult::total_cost` are the sum of the costs of the edges of `path`. The costs are read from the graph and added from the first edge of the path to the last. An empty path and a path of one vertex cost `Transition{}`.

`SearchContext::ReconstructPath(graph, goal_id, path_cost)` takes the sum in the loop that builds the path from the parent links. `SearchAlgorithm::SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal` pass it the result's `total_cost`. Nothing a strategy keeps in a vertex's g, h or f cost is read.

Only that form of `ReconstructPath` adds costs. A search that returns a path without a cost calls the two-parameter form and needs no `operator+` of the cost type.

If no edge joins two consecutive vertices of the path, `ReconstructPath` throws `DataCorruptionError`.

## Context

ADR 0009 made the goal's g cost the `total_cost` and bound every strategy to keep the path cost there. The four strategies of the library do. `SearchStrategy` is also the base class for a strategy a caller writes, and nothing holds such a strategy to the rule.

A test strategy that keeps the number of edges in the g cost, as `BfsStrategy` did through v3.4.0, showed the result on 2026-12-26: on the first generated graph of `search_reference_test.cpp`, `SearchWithResult` returned a path that costs 724 with a `total_cost` of 1.

A cost that is right only while every strategy follows a rule is not right by definition. The cost of a path has one accepted meaning, the sum of the costs of its edges, and a caller cannot tell from the number that a strategy made it mean something else.

## Why this design

- The path and its cost come out of one loop over the same vertices, so the cost cannot be the cost of anything but the path returned.
- The edges are added from the start to the goal, the order in which `DijkstraStrategy` and `AStarStrategy` add them to the g cost. For those two the value is the one reported before. A program summed the edges of each returned path from the graph and compared with `==`: 175,543 paths of `double`, `int` and a cost type that is not arithmetic agreed before the change and after it.
- The loop already looks up every vertex of the path to read its state. Finding the edge to the next vertex adds a scan of that vertex's edge list and no lookup.

Time of a Dijkstra search through `SearchWithResult` on a reused context, median over the rounds, three runs each, g++ 13.3 with `-O2 -DNDEBUG` on a 14-core machine, 2026-12-26:

| Graph | Vertices on the path | Before | After |
|---|---|---|---|
| Grid, 150 by 150 | 299 | 2.42 to 2.45 ms | 2.44 to 2.45 ms |
| Grid, 400 by 400 | 799 | 30.4 to 30.7 ms | 30.2 to 30.5 ms |
| Chain of 100,000 vertices | 100,000 | 6.28 to 6.47 ms | 6.02 to 6.17 ms |

The chain is the worst case: every vertex the search expands is on the path.

## Alternatives rejected

- **Keep the rule of ADR 0009 as the only guard.** It is correct for the strategies of the library and unenforced for any other.
- **A second pass in `SearchAlgorithm` after the path is built.** It follows the parent links and looks up each vertex again. Implemented and measured: no change on the grids, and 8.66 to 8.71 ms on the chain against 6.20 to 6.34 ms before, about 38% more.
- **One `ReconstructPath` with an optional place for the cost.** Every search would compile the addition, used or not. Implemented and compiled: `DFS::Search` and a `SearchAlgorithm::Search` whose strategy adds no costs stopped compiling for a cost type without `operator+`.
- **Add `Graph::GetEdgeWeight` over the states of the returned path.** It returns `Transition{}` for a missing edge, which would report a broken path as a cheaper one, and it looks up each state again.
- **A path cost kept by `SearchAlgorithm` in a field of its own, updated at each relaxation.** It adds a field to every `SearchVertexInfo` and an addition to every relaxed edge, to compute a value that the finished path determines.

## Consequences

- A strategy can keep any value in a vertex's costs without changing `total_cost`. The rule of ADR 0009 still says what the four strategies of the library keep in the g cost, for a caller who reads it from the context.
- A strategy with a cost model of its own, such as a penalty added in `RelaxVertexImpl`, does not change `total_cost` either. The value it accumulates stays readable in the goal's g cost.
- `SearchContext` gains a public overload of `ReconstructPath` with a third parameter. The two-parameter form is unchanged and checks no edges.
- `SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal` throw `DataCorruptionError` for a path that is not a walk over edges of the graph. Before, they returned it with a cost. This happens when a strategy rewrites a parent link, or when the graph changes during the search. `SearchAlgorithm::Search` returns a path without a cost and does not check.
- A cost type used with the three entry points needs `operator+` and a default constructor, whatever the strategy. The four strategies of the library already need both. `SearchAlgorithm::Search`, `DFS::Search` and the two-parameter `ReconstructPath` need neither more than before; a test compiles them for a cost type without `operator+`.
- `tests/unit_test/search_reference_test.cpp` runs a strategy that keeps no path cost through the three entry points on every generated graph, and one test covers the path without an edge. Planted bugs `y1` to `y6` remove the cost at each entry point and break the sum.
