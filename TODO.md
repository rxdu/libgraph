# libgraph TODO

What is left to do. Finished work is in the git history and in `CHANGELOG.md`.

## Open Findings

Found while fixing issue #25 (open list returned longer paths).

- [ ] **A search on a reused context still allocates about once per vertex.** `tests/benchmark/search_bench.cpp` counted 26,893 allocations for a Dijkstra search over 22,500 vertices on 2026-12-25 ([ADR 0008](docs/adr/0008-search-fields-are-stored-in-place.md)). Not traced; the open list's position map (`include/graph/impl/dynamic_priority_queue.hpp`, `element_map_`) allocates a node per vertex pushed and is the likely source. A search in a real-time path must not allocate.
- [ ] **Remove the field-like members of `SearchVertexInfo` in the next major release** (`is_checked`, `is_in_openlist`, `parent_id`, `g_cost`, `h_cost`, `f_cost` in `include/graph/search/search_context.hpp`). They take 96 of the 144 bytes of each info, measured with `sizeof` on 2026-12-25, and `GetGCost()` and the other functions replace them.
- [ ] **144 code fragments in the docs are compiled by no check.** A fragment is a code block without a library include; `tests/docs/check_doc_snippets.py` counts them (2026-12-25). A block becomes checked when it includes the headers it needs ([Testing](docs/design/testing.md#documentation-check)).

Found while reviewing the test suite after issue #25. [ADR 0003](docs/adr/0003-tests-compare-results-with-an-independent-reference.md) holds the review's results and [Testing](docs/design/testing.md) the test design that followed.

- [ ] **Decide what replaces the strategies' result, limit and multi-goal searches, before removing the strategies.** `SearchAlgorithm::SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal` (`include/graph/search/search_algorithm.hpp:96`, `:138`, `:184`) run breadth-first or depth-first only when given `BfsStrategy` or `DfsStrategy`. `BFS` and `DFS` offer `Search`, `TraverseAll` and `IsReachable`, which return a path, nothing or a flag; `bfs.hpp` and `dfs.hpp` name no `PathResult`, limit or goal list. [ADR 0007](docs/adr/0007-the-unused-search-strategies-are-deprecated.md) did not weigh this. Verified on 2026-12-25 with a program that called the three functions with each strategy on a four-vertex graph: all six calls compiled and returned a result, and a limit of one expansion set `limit_reached`. The options are to give `BFS` and `DFS` the three entry points, or to drop the three searches in those orders and say so in the changelog. Whichever is chosen goes in an ADR that supersedes 0007.
- [ ] **Remove `DfsStrategy`, `BfsStrategy`, `MakeDfsStrategy` and `MakeBfsStrategy` in the next major release**, with their tests and planted bugs `f3` and `f4`. [ADR 0007](docs/adr/0007-the-unused-search-strategies-are-deprecated.md) deprecates them.
- [ ] **A `Tree` changed through a `Graph` reference is not checked.** `Tree` derives publicly from `Graph`, whose member functions are not virtual, so `static_cast<Graph<...>&>(tree).AddEdge(...)` adds any edge (`include/graph/tree.hpp`, "Tree Invariants"). Known from the language rules; not probed. Closing it needs private inheritance or virtual functions, either of which is an API break.

Found while checking `total_cost` on 2026-12-26 ([ADR 0010](docs/adr/0010-total-cost-is-summed-from-the-edges-of-the-path.md)).

- [ ] **After `BFS::Search`, a vertex's g cost is its depth, and after `DFS::Search` it is unset.** `SearchContext::GetGCost` (`include/graph/search/search_context.hpp:1139`) returns it to a caller. On a path of two edges costing 10 each, the goal's g cost read 2 after `BFS::Search`, the unset value after `DFS::Search` and 20 after `Dijkstra::Search` (program run on 2026-12-26). `BFS` writes the depth at `include/graph/search/bfs.hpp:194`; `DFS` writes no g cost. Neither function reports a `total_cost`. ADR 0009 covers the strategies only, and no doc says what the g cost holds after these two searches.
- [ ] **`BFS::Search`, `BfsStrategy` and `DfsStrategy` do not compile for a cost type that has no constructor from a number.** `Transition{1}` (`include/graph/search/bfs.hpp:91`, `:194`) and `static_cast<Transition>(-timestamp)` (`include/graph/search/dfs.hpp:121`) sit inside `if (std::is_arithmetic<Transition>::value)`, which the compiler checks for every type. Compiled on 2026-12-26 against `main` and v3.4.0 with a cost type of two fields: the three fail, and `Dijkstra::Search`, `AStar::Search` and `DFS::Search` compile. Choosing the branch at compile time, by overload on `std::is_arithmetic`, removes the requirement.

## Planned Features

Optional additions for robot navigation. None is started.

- [ ] **Safety constraints on a search**: a callback that accepts or rejects a vertex or an edge, for forbidden regions and moving obstacles.
- [ ] **Best path so far when a limit stops a search.** `SearchWithLimits` stops at `SearchLimits::max_expansions` or `timeout_ms` and returns an empty path with `limit_reached` set (`include/graph/search/search_algorithm.hpp`).
