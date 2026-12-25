# libgraph TODO

What is left to do. Finished work is in the git history and in `CHANGELOG.md`.

## Open Findings

Found while fixing issue #25 (open list returned longer paths).

- [ ] **A search spends about nine tenths of its time outside the open list.** Measured on 2026-12-25 ([Priority Queue](docs/design/priority-queue.md#cost-in-a-search)): the queue takes 1.5 ms of a 27 ms Dijkstra search. The rest was not profiled; each vertex's search data is a string-keyed `AttributeMap` with heap-allocated values (`include/graph/attributes.hpp`), which is the first place to look. Replacing it changes `SearchVertexInfo`, a public type.
- [ ] **A whole-graph search is slower on a reused context than on a new one.** Measured on 2026-12-25, `-O2`, g++ 13.3, Dijkstra over all 22,500 vertices of a 150 by 150 grid: 17 ms with a new context, 21 ms with one that had run the same search before. Not investigated; the per-vertex `AttributeMap` is the first place to look.
- [ ] **The docs pass a graph by value to the search functions, which take a pointer.** 47 calls in code fragments, such as `Dijkstra::Search(graph, start, goal)`, counted with `grep` on 2026-12-25 in `README.md` and `docs/`; `tests/docs/check_doc_snippets.py` compiles only the 21 blocks that include a library header, and those are correct. Two ways to close it: add `const Graph&` overloads to the search entry points, which is an API addition, or change each call to `&graph`. Needs the owner's decision.
- [ ] **144 code fragments in the docs are compiled by no check**, and no check compares a program's output with what its page claims. On 2026-12-25 the first example of the README, of the quick start and of tutorial 02 each claimed a path that the program does not return; all three were corrected by running them.

Found while reviewing the test suite after issue #25. [ADR 0003](docs/adr/0003-tests-compare-results-with-an-independent-reference.md) holds the review's results and [Testing](docs/design/testing.md) the test design that followed.

- [ ] **`DfsStrategy` and `BfsStrategy` have no user in the library.** `DFS` and `BFS` run their own loops (`include/graph/search/dfs.hpp`, `bfs.hpp`); verified by reading both headers on 2026-12-25. Both strategies are public, so removing them is an API break for the next major release. [ADR 0004](docs/adr/0004-dfs-runs-on-its-own-stack.md) says why `DfsStrategy` was kept.
- [ ] **A `Tree` changed through a `Graph` reference is not checked.** `Tree` derives publicly from `Graph`, whose member functions are not virtual, so `static_cast<Graph<...>&>(tree).AddEdge(...)` adds any edge (`include/graph/tree.hpp`, "Tree Invariants"). Known from the language rules; not probed. Closing it needs private inheritance or virtual functions, either of which is an API break.
- [ ] **Eight files in `tests/devel_test` do not compile and no build lists them.** `graph_types.cpp`, `test_heuristic.cpp`, `test_iterator.cpp`, `test_pt_graph.cpp`, `test_dynamic_pq.cpp`, `graph_tests.cpp`, `performance_test.cpp` and `remove_vertex.cpp` include headers that no longer exist, such as `graph/algorithms/astar.hpp`; each was compiled with `g++ -fsyntax-only` on 2026-12-25. Deleting them is the owner's call. The eleven programs that do build now run under CTest as smoke tests.
- [ ] **The headers are built with Clang by no check.** `tests/unit_test/header_warnings_test.cpp` holds them warning-free under g++ only; CI has no Clang job and this machine has no Clang (checked 2026-12-25).

## Planned Features

Optional additions for robot navigation. None is started.

- [ ] **Safety constraints on a search**: a callback that accepts or rejects a vertex or an edge, for forbidden regions and moving obstacles.
- [ ] **Best path so far when a limit stops a search.** `SearchWithLimits` stops at `SearchLimits::max_expansions` or `timeout_ms` and returns an empty path with `limit_reached` set (`include/graph/search/search_algorithm.hpp`).
