# ADR 0013: `BFS` and `DFS` offer the result, limit and multi-goal searches

- **Status:** Accepted. [ADR 0014](0014-every-search-loop-asks-one-limit-test.md) supersedes the consequence that `SearchAlgorithm::SearchWithLimits` keeps its own limit test: it now asks `SearchBudget`. [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md) supersedes the sentence that `nodes_expanded` never exceeds `max_expansions`: every search expands its start (Q5). [ADR 0022](0022-every-search-reads-the-clock-by-its-edges-as-well-as-by-its-expansions.md) supersedes the sentence on how often the clock is read.
- **Decided:** 2026-12-27. The project owner decided that `BFS` and `DFS` get the three entry points, on the agent's recommendation. The agent chose their signatures, the rule for a limit, the rule between goals and the alternatives below.
- **Supersedes:** the consequence of [ADR 0007](0007-the-unused-search-strategies-are-deprecated.md) that the next major release removes `BfsStrategy` and `DfsStrategy` with nothing in their place. The rest of ADR 0007 stands.

## Decision

`BFS` and `DFS` each offer `SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal`. Each takes the graph by pointer or by reference, a `SearchContext`, and vertices given by state or by id.

All three run the loop that `Search` runs: the queue of `BFS` and the stack of `DFS`. None uses a strategy or the open list.

**Result.** The path is the one `Search` returns. `total_cost` is the sum of the costs of its edges ([ADR 0010](0010-total-cost-is-summed-from-the-edges-of-the-path.md)). The search leaves no costs in the context ([ADR 0011](0011-bfs-and-dfs-leave-no-costs-in-the-context.md)). `nodes_expanded` is the count `Search` leaves in the context: `BFS` counts each vertex it takes from its queue and the goal when it reaches it, and `DFS` counts each vertex it reaches.

**Limit.** A search asks its limits before it counts an expansion, except for the start. (Retracted 2026-12-28 for `BFS`: it asks before a start that is not a goal; question Q5 of [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md) holds the finding, and the rule that replaced this one.) `nodes_expanded` therefore never exceeds `SearchLimits::max_expansions`. A search that a limit stops returns no path and sets `limit_reached`. The vertex it was about to count stays unreached in the context. For `BFS` that vertex can be the goal: a `BFS` that reaches the goal with no expansion left reports the limit. The clock is read once every 100 expansions, as `SearchAlgorithm` reads it.

**Several goals.** The search stops at the first goal it reaches. For `BFS` no goal has fewer edges from the start; of several that have as few, it is the one reached first, which follows the order in which edges were added. For `DFS` it is the first goal in depth-first order, which is not the nearest in general. An identifier that names no vertex of the graph is skipped. `goal_index` is the position in the caller's list of the first identifier that names the goal reached.

## Context

`SearchAlgorithm::SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal` run in whatever order their strategy gives them. `BfsStrategy` and `DfsStrategy` were the only way to run them breadth-first or depth-first: `BFS` and `DFS` offered `Search`, `TraverseAll` and `IsReachable`, which return a path, a flag or nothing. ADR 0007 deprecated the two strategies without weighing this. Removing them would have removed three working searches in two orders.

## Why this design

- A caller keeps every search the strategies gave, under the class that names the order.
- The loops of `BFS` and `DFS` need no priority, so the three searches work with every cost type that can be added ([ADR 0004](0004-dfs-runs-on-its-own-stack.md)). The strategies need an arithmetic cost type to keep their order.
- Each class has one loop. The goal test and the limit test are template parameters of it. `Search` and `TraverseAll` pass a limit test that is the constant `false`.
- One rule decides a limit for both classes: `traversal::SearchBudget` in `include/graph/search/traversal_support.hpp`. Its clock is a template parameter, so a test sets the time and the timeout is tested without waiting.
- "At most `max_expansions`" holds for every result. A caller that sizes a time budget by the number of expansions can rely on it.

## Measurements

Taken on 2026-12-27 with g++ 13.3 at `-O2`, to check that `Search` is no slower on the shared loop. One search runs corner to corner on a 150 by 150 4-connected grid, 22,500 vertices. Each figure is the range of the median of 31 searches over three runs, taken in turn with the code before the change. The machine was not idle.

| Search | Before | After |
|---|---|---|
| `BFS::Search`, new context (`tests/benchmark/search_bench.cpp`) | 1.67 to 1.71 ms | 1.61 to 1.63 ms |
| `DFS::Search`, reused context (a program written for this measurement and not kept) | 1.18 to 1.23 ms | 1.18 to 1.21 ms |

## Alternatives rejected

- **Drop the three searches in breadth-first and depth-first order, and say so in the changelog.** A major release may remove an interface. This would remove a capability, and its only gain is fewer entry points.
- **Keep the strategies.** ADR 0007 gives the reasons against it. `DfsStrategy` also takes a vertex's edges last added first, the reverse of `DFS`, so the library would keep two depth-first searches that return different paths.
- **Run the new entry points through `SearchAlgorithm` and the strategies, kept as private classes.** The entry points of one class would then return paths in two orders and ask two things of the cost type.
- **Let `BFS` return a goal it reaches with no expansion left.** `nodes_expanded` would be `max_expansions + 1` for that result.
- **Stop counting the goal in `BFS`.** `BFS::Search` counts it, and the reference tests fix that count. The limit rule follows the count; it does not change it.
- **One limit test at run time in a shared loop for `Search` too.** `Search` would test two conditions per vertex that can never be true for it.

## Consequences

- Six entry points are added, each in a pointer and a reference form. Nothing is removed and no existing result changes.
- The next major release can remove `BfsStrategy`, `DfsStrategy`, `MakeBfsStrategy` and `MakeDfsStrategy` without removing a search.
- A caller who moves from a strategy to the class sees these differences:

| | With the strategy, through `SearchAlgorithm` | With `BFS` or `DFS` |
|---|---|---|
| Vertices are given as | iterators | states or ids |
| Cost type | arithmetic, or the order is lost | any type with `operator+` |
| Depth-first edge order | last added first | first added first |
| Breadth-first, two goals with equally few edges | the lower vertex id | the one reached first |
| The goal is counted as expanded | when it leaves the open list | when it is reached |
| Breadth-first, expansions on the way to a goal | as many, or more | as many, or fewer |

- `SearchAlgorithm::SearchWithLimits` keeps its own limit test in its loop. It and `SearchBudget` implement the same rule in two places.
- `tests/unit_test/search_reference_test.cpp` compares the six entry points with a reference on every generated graph: path, cost, expansions, and a limit one below, at and one above the expansions the search needs. `tests/unit_test/traversal_search_test.cpp` covers the cases a generated graph does not produce and runs `SearchBudget` on a clock the test sets. Planted bugs `l1` to `l27` are in the new code.
