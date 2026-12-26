# libgraph TODO

What is left to do. Finished work is in the git history and in `CHANGELOG.md`.

## Open Findings

Found while fixing issue #25 (open list returned longer paths).

- [ ] **A search on a reused context still allocates a few times, so it is not yet fit for a path that must not allocate.** `tests/benchmark/search_bench.cpp` counted 17 allocations for a Dijkstra search over 22,500 vertices on 2026-12-27, and 23 over 360,000 ([ADR 0012](docs/adr/0012-the-open-list-keeps-a-vertex-s-slot-number-in-its-search-info.md) has the breakdown). Six are the growth of the open list's two arrays, which each search makes anew (`include/graph/search/search_algorithm.hpp`, `OpenList openlist(...)` in the three search loops). Eleven are the path: `PathVertexIds` grows a list of ids by doubling, and the path is returned by value (`include/graph/search/search_context.hpp`). Removing the first six needs the arrays to be kept in the context between searches. Removing the rest needs a search that writes the path into storage the caller gives it, which is a new entry point and the owner's decision.
- [ ] **Remove the field-like members of `SearchVertexInfo` in the next major release** (`is_checked`, `is_in_openlist`, `parent_id`, `g_cost`, `h_cost`, `f_cost` in `include/graph/search/search_context.hpp`). They take 96 of the 152 bytes of each info, measured with `sizeof`: the 96 on 2026-12-25 and the 152 on 2026-12-27. `GetGCost()` and the other functions replace them.
- [ ] **144 code fragments in the docs are compiled by no check.** A fragment is a code block without a library include; `tests/docs/check_doc_snippets.py` counts them (2026-12-25). A block becomes checked when it includes the headers it needs ([Testing](docs/design/testing.md#documentation-check)).

Found while reviewing the test suite after issue #25. [ADR 0003](docs/adr/0003-tests-compare-results-with-an-independent-reference.md) holds the review's results and [Testing](docs/design/testing.md) the test design that followed.

- [ ] **Decide what replaces the strategies' result, limit and multi-goal searches, before removing the strategies.** `SearchAlgorithm::SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal` (`include/graph/search/search_algorithm.hpp:96`, `:138`, `:184`) run breadth-first or depth-first only when given `BfsStrategy` or `DfsStrategy`. `BFS` and `DFS` offer `Search`, `TraverseAll` and `IsReachable`, which return a path, nothing or a flag; `bfs.hpp` and `dfs.hpp` name no `PathResult`, limit or goal list. [ADR 0007](docs/adr/0007-the-unused-search-strategies-are-deprecated.md) did not weigh this. Verified on 2026-12-25 with a program that called the three functions with each strategy on a four-vertex graph: all six calls compiled and returned a result, and a limit of one expansion set `limit_reached`. The options are to give `BFS` and `DFS` the three entry points, or to drop the three searches in those orders and say so in the changelog. Whichever is chosen goes in an ADR that supersedes 0007.
- [ ] **Remove `DfsStrategy`, `BfsStrategy`, `MakeDfsStrategy` and `MakeBfsStrategy` in the next major release**, with their tests and planted bugs `f3` and `f4`. [ADR 0007](docs/adr/0007-the-unused-search-strategies-are-deprecated.md) deprecates them.
- [ ] **A `Tree` changed through a `Graph` reference is not checked.** `Tree` derives publicly from `Graph`, whose member functions are not virtual, so `static_cast<Graph<...>&>(tree).AddEdge(...)` adds any edge (`include/graph/tree.hpp`, "Tree Invariants"). Known from the language rules; not probed. Closing it needs private inheritance or virtual functions, either of which is an API break.

## Planned Features

Optional additions for robot navigation. None is started.

- [ ] **Safety constraints on a search**: a callback that accepts or rejects a vertex or an edge, for forbidden regions and moving obstacles.
- [ ] **Best path so far when a limit stops a search.** `SearchWithLimits` stops at `SearchLimits::max_expansions` or `timeout_ms` and returns an empty path with `limit_reached` set (`include/graph/search/search_algorithm.hpp`).
