# ADR 0001: The search open list is a DynamicPriorityQueue

- **Status:** Accepted. [ADR 0004](0004-dfs-runs-on-its-own-stack.md) supersedes the part about DFS, and [ADR 0012](0012-the-open-list-keeps-a-vertex-s-slot-number-in-its-search-info.md) the way the open list finds an entry.
- **Decided:** 2026-12-24, by the project owner

## Decision

Dijkstra, A* and DFS keep their open list in a `DynamicPriorityQueue`. Each entry holds a vertex and a copy of its priority. The queue identifies an entry by its vertex id, so it holds at most one entry per vertex. Pushing a vertex that is already in the queue lowers its priority in place (decrease-key).

The code is `OpenList` in `include/graph/search/search_algorithm.hpp`.

## Context

The open list has had three designs, and the last change of design was not recorded.

| Release | Open list | Result on the graph of issue #25 |
|---|---|---|
| v1.0 | `std::priority_queue` of `(priority, vertex)` pairs | not run |
| v2.0 to v2.0.3 | `DynamicPriorityQueue` of vertex iterators, comparator reads `g_cost` through the iterator | longer path (run at v2.0.3) |
| v3.0.0 to v3.1.0 | `std::priority_queue` of vertex iterators, comparator reads the priority from the `SearchContext` | longer path (run at all three) |

`DynamicPriorityQueue` was written to replace the v1.0 queue. The v3.0.0 rewrite of the search into one framework (commit `1027d23`) went back to `std::priority_queue` without saying so, and the design docs went on describing the dynamic queue.

Both later designs returned paths that were not the shortest, for one shared reason: the comparator read a priority that lived outside the queued element. In v2 the queue's `Update` chose its direction by comparing the element with its stored copy, saw no difference, and moved a lowered priority down. In v3 the container had no update operation at all, so relaxing a vertex changed a key inside the heap. Issue #25 reported the v3 fault.

## Why this design

Decrease-key is the operation that references on Dijkstra and A* describe. A queue that supports it states the algorithm directly: one entry per open vertex, reprioritised when a shorter path to it is found.

Storing a copy of the priority in the entry makes the order a property of the queue's own contents. No comparator reads state that can change behind the queue.

## Alternatives rejected

### `std::priority_queue` with lazy deletion

Entries carry a copy of their priority. A relaxed vertex is pushed again, and the search loop skips an entry whose vertex is already checked.

This is correct. Commit `19e6efe` implemented it and passed the same reference tests. It was also the fastest of the three for Dijkstra in the measurement below.

Rejected because it works around a container that cannot reprioritise an element. The open list can hold one entry per relaxation, so up to one per edge, and the loop needs a rule for discarding outdated entries. The owner wants the open list to be the data structure the algorithm calls for.

### `DynamicPriorityQueue` ordered by priorities read from the `SearchContext`

This is the v2 arrangement. It avoids copying the priority into the entry.

Rejected because its correctness depends on the caller. The queue is only valid if `Push` or `Update` is called after every change to a priority, before any other queue operation. A missed call fails silently. A design of this kind has shipped wrong answers twice.

## Consequences

- The open list holds at most one entry per vertex.
- `DynamicPriorityQueue::Update` restores order in both directions. It no longer takes the direction from a comparison that an outside-key comparator defeats.
- `DynamicPriorityQueue` accepts a comparator and an indexer instance, because the open list's comparator holds a reference to the search strategy.
- `SearchAlgorithm` no longer has `VertexComparator`, `DPQComparator` or `VertexIteratorIndexer`. They were unused, and the two comparators belonged to the rejected alternatives.
- `PriorityQueue`, the v1.0 queue in `graph/impl/priority_queue.hpp`, is removed. Nothing had used it since v2.0.
- The queue writes its position map, a hash map, on every step of a sift. That is the cost behind the Dijkstra figures below.

Median time of one search, in milliseconds. Measured on one x86-64 Linux machine with g++ 13.3, `-O2 -DNDEBUG`, median of 15 runs, repeated three times with the same ranking. The benchmark program is not in the repository.

| Search | v3.1.0 | Lazy deletion (`19e6efe`) | This design |
|---|---|---|---|
| Dijkstra, 150x150 8-connected grid with random cell weights, corner to corner | 106 | 66 | 81 |
| A* with an octile heuristic, same grid | 79 | 67 | 62 |
| Dijkstra, random digraph, 5000 vertices, about 100000 edges | 101 | 37 | 52 |

v3.1.0 expanded some vertices more than once, which is part of its time.

## Verification

`tests/unit_test/search_reference_test.cpp` compares the search with a Bellman-Ford reference, `tests/support/reference_graph.hpp`, that shares no code with the library. `tests/unit_test/priority_queue_test.cpp` compares the queue with a linear scan under random pushes, priority changes and pops. A change to the open list or to the queue must keep both passing.
