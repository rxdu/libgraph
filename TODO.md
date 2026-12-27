# libgraph TODO

What is left to do. Finished work is in the git history and in `CHANGELOG.md`.

## Open Findings

Found while fixing issue #25 (open list returned longer paths).

- [ ] **A search on a reused context still allocates a few times, so it is not yet fit for a path that must not allocate.** `tests/benchmark/search_bench.cpp` counted 17 allocations for a Dijkstra search over 22,500 vertices on 2026-12-27, and 23 over 360,000 ([ADR 0012](docs/adr/0012-the-open-list-keeps-a-vertex-s-slot-number-in-its-search-info.md) has the breakdown). Six are the growth of the open list's two arrays, which each search makes anew (`include/graph/search/search_algorithm.hpp`, `OpenList openlist(...)` in the three search loops). Eleven are the path: `PathVertexIds` grows a list of ids by doubling, and the path is returned by value (`include/graph/search/search_context.hpp`). Removing the first six needs the arrays to be kept in the context between searches. Removing the rest needs a search that writes the path into storage the caller gives it, which is a new entry point and the owner's decision.
- [ ] **Remove the field-like members of `SearchVertexInfo` in the next major release** (`is_checked`, `is_in_openlist`, `parent_id`, `g_cost`, `h_cost`, `f_cost` in `include/graph/search/search_context.hpp`). They take 96 of the 152 bytes of each info, measured with `sizeof`: the 96 on 2026-12-25 and the 152 on 2026-12-27. `GetGCost()` and the other functions replace them.
- [ ] **144 code fragments in the docs are compiled by no check.** A fragment is a code block without a library include; `tests/docs/check_doc_snippets.py` counts them (2026-12-25). A block becomes checked when it includes the headers it needs ([Testing](docs/design/testing.md#documentation-check)).

Found while reviewing the test suite after issue #25. [ADR 0003](docs/adr/0003-tests-compare-results-with-an-independent-reference.md) holds the review's results and [Testing](docs/design/testing.md) the test design that followed.

- [ ] **Remove `DfsStrategy`, `BfsStrategy`, `MakeDfsStrategy` and `MakeBfsStrategy` in the next major release**, with their tests and planted bugs `f3`, `f4` and `x1` to `x7`. [ADR 0007](docs/adr/0007-the-unused-search-strategies-are-deprecated.md) deprecates them. `BFS` and `DFS` offer the searches they ran ([ADR 0013](docs/adr/0013-bfs-and-dfs-offer-the-result-limit-and-multi-goal-searches.md)), so the removal takes no search away.
- [ ] **A timeout of 9,223,372,036,855 ms or more stops a search before its first expansion.** `traversal::SearchBudget` turns `SearchLimits::timeout_ms` into the duration of its clock (`include/graph/search/traversal_support.hpp`, the constructor). For `std::chrono::steady_clock` that duration counts nanoseconds in 64 bits, so the conversion overflows from about 292 years on, and the timeout is then taken as passed. A caller who passes the largest `size_t` to mean "no timeout" gets a search that finds nothing. Verified on 2026-12-27 with a program that searched a path of five vertices: `SearchAlgorithm::SearchWithLimits` with `DijkstraStrategy` and `BFS::SearchWithLimits` both found the goal with a timeout of 9,223,372,036,854 ms, and both returned `limit_reached` without a path with 9,223,372,036,855 ms and with the largest `size_t`. A timeout of 0 means "no timeout" and works.
- [ ] **A `Tree` changed through a `Graph` reference is not checked.** `Tree` derives publicly from `Graph`, whose member functions are not virtual, so `static_cast<Graph<...>&>(tree).AddEdge(...)` adds any edge (`include/graph/tree.hpp`, "Tree Invariants"). Known from the language rules; not probed. Closing it needs private inheritance or virtual functions, either of which is an API break.

## Planned Features

Optional additions for robot navigation. None is started.

- [ ] **Safety constraints on a search**: a callback that accepts or rejects a vertex or an edge, for forbidden regions and moving obstacles.
- [ ] **Best path so far when a limit stops a search.** `SearchWithLimits` stops at `SearchLimits::max_expansions` or `timeout_ms` and returns an empty path with `limit_reached` set (`include/graph/search/search_algorithm.hpp`).
