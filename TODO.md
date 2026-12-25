# libgraph TODO

What is left to do. Finished work is in the git history and in `CHANGELOG.md`.

## Open Findings

Found while fixing issue #25 (open list returned longer paths).

- [ ] **A search spends about nine tenths of its time outside the open list.** Measured on 2026-12-25 ([Priority Queue](docs/design/priority-queue.md#cost-in-a-search)): the queue takes 1.5 ms of a 27 ms Dijkstra search. The rest was not profiled; each vertex's search data is a string-keyed `AttributeMap` with heap-allocated values (`include/graph/attributes.hpp`), which is the first place to look. Replacing it changes `SearchVertexInfo`, a public type.
- [ ] **A whole-graph search is slower on a reused context than on a new one.** Measured on 2026-12-25, `-O2`, g++ 13.3, Dijkstra over all 22,500 vertices of a 150 by 150 grid: 17 ms with a new context, 21 ms with one that had run the same search before. Not investigated; the per-vertex `AttributeMap` is the first place to look.
- [ ] **144 code fragments in the docs are compiled by no check**, and no check compares a program's output with what its page claims. On 2026-12-25 the first example of the README, of the quick start and of tutorial 02 each claimed a path that the program does not return; all three were corrected by running them.

Found while reviewing the test suite after issue #25. [ADR 0003](docs/adr/0003-tests-compare-results-with-an-independent-reference.md) holds the review's results and [Testing](docs/design/testing.md) the test design that followed.

- [ ] **Remove `DfsStrategy`, `BfsStrategy`, `MakeDfsStrategy` and `MakeBfsStrategy` in the next major release**, with their tests and planted bugs `f3` and `f4`. [ADR 0007](docs/adr/0007-the-unused-search-strategies-are-deprecated.md) deprecates them.
- [ ] **A `Tree` changed through a `Graph` reference is not checked.** `Tree` derives publicly from `Graph`, whose member functions are not virtual, so `static_cast<Graph<...>&>(tree).AddEdge(...)` adds any edge (`include/graph/tree.hpp`, "Tree Invariants"). Known from the language rules; not probed. Closing it needs private inheritance or virtual functions, either of which is an API break.

## Planned Features

Optional additions for robot navigation. None is started.

- [ ] **Safety constraints on a search**: a callback that accepts or rejects a vertex or an edge, for forbidden regions and moving obstacles.
- [ ] **Best path so far when a limit stops a search.** `SearchWithLimits` stops at `SearchLimits::max_expansions` or `timeout_ms` and returns an empty path with `limit_reached` set (`include/graph/search/search_algorithm.hpp`).
