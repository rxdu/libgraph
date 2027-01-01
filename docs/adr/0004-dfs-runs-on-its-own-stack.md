# ADR 0004: DFS runs on its own stack

- **Status:** Accepted. [ADR 0016](0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) supersedes what this record says of `DfsStrategy`, which 4.0.0 removed with the planted bugs `f3` and `f4`. `QueueBasedSearch` went with the change of [ADR 0013](0013-bfs-and-dfs-offer-the-result-limit-and-multi-goal-searches.md).
- **Decided:** 2026-12-25, by the project owner, except where a section names the agent

## Decision

`DFS::Search`, `DFS::TraverseAll` and `DFS::IsReachable` run a depth-first search on an explicit stack in `include/graph/search/dfs.hpp`. They do not use `SearchAlgorithm` or its open list.

The search takes a vertex's edges in the order they were added to the graph. It therefore reaches vertices in the order a recursive depth-first search does, and `DFS::Search` returns the first path found in that order. That order is part of the documented behaviour.

The search never reads an edge cost, so `DFS` works with every cost type. (Corrected 2027-01-01: the functions of [ADR 0013](0013-bfs-and-dfs-offer-the-result-limit-and-multi-goal-searches.md) that return a cost add up the edge costs of the path, and need `operator+`.)

## Context

Through v3.2.0, `DFS` ran on `SearchAlgorithm` with `DfsStrategy`. The strategy gave each vertex an increasing timestamp as its priority when the vertex was first reached, and the open list expands the smallest priority first. The search was therefore first-in-first-out: it explored level by level and returned the same fewest-hop path as `BFS`. The class comment described a stack built from negative timestamps; the code did not negate them.

Reachability and the validity of the returned path were right, which is all the tests checked. A review of the test suite after issue #25 found the order with two graphs:

| Graph | Edges, in the order added | `DFS::Search(0, 4)` through v3.2.0 | Depth-first path |
|---|---|---|---|
| Long branch first | 0→1, 0→2, 1→3, 3→4, 2→4 | 0, 2, 4 | 0, 1, 3, 4 |
| Short branch first | 0→2, 0→1, 1→3, 3→4, 2→4 | 0, 2, 4 | 0, 2, 4 |

## Why this design

- A stack needs no priority. A timestamp stored in the cost type works only for an arithmetic cost ordered by the default comparator, and `DFS` is documented for every cost type.
- `BFS` already runs on its own queue for the same reason (`QueueBasedSearch` in `bfs.hpp`).
- One stack frame per vertex on the current branch reproduces recursive depth-first search exactly. A test can then compare the returned path with a recursive reference that shares no code with the library.
- An explicit stack cannot overflow the call stack on a long chain.
- The edge order has to be fixed for the result to be testable at all. Any simple path from start to goal is a depth-first path for some edge order, including the path `BFS` returns.

## Alternatives rejected

### Negate the timestamps and keep `DFS` on `SearchAlgorithm`

This makes the open list last-in-first-out with a one-line change. It was rejected because it fails for a cost type that is not arithmetic, where every vertex gets the same priority, and for a caller's comparator that reverses the order. It also costs O(log V) per vertex for an order a stack gives in O(1).

### Remove `DfsStrategy`

`DFS` no longer uses the strategy. Removing a public class breaks callers that pass it to `SearchAlgorithm`, and the owner has ruled out a major release for now. The agent kept the class and corrected it instead; see Consequences. Removal is a candidate for the next major release.

## Consequences

- **`DFS::Search` returns a different path** wherever the depth-first order and the breadth-first order differ. A caller that relied on the fewest-hop path calls `BFS::Search`.
- **`DFS` leaves no costs in the `SearchContext`.** Through v3.2.0 a vertex's g cost held its timestamp. After a search, each vertex reached is checked and has its parent set, and `GetNodesExpanded()` is the number of vertices reached. (Corrected 2026-12-31: the start has no parent.)
- **`DfsStrategy` is now depth-first for arithmetic cost types.** The agent decided this. Timestamps decrease, and a vertex reached again while it waits in the open list moves to the top under its new parent. Used with `SearchAlgorithm`, it takes a vertex's edges last added first, which is the order of the textbook stack-based form. With another cost type or a reversing comparator its order remains unspecified, and its class comment says so.
- `DFS` no longer writes the `dfs_timestamp_counter` attribute to the context; `DfsStrategy` still does.

## Verification

- `tests/unit_test/search_reference_test.cpp` compares `DFS::Search`, the tree `DFS::TraverseAll` leaves, and `SearchAlgorithm` with `DfsStrategy` against `DepthFirstTreeFrom` in `tests/support/reference_graph.hpp`, on six families of generated graphs. The reference is recursive and includes no library header.
- `SearchVariantsTest.DepthFirstSearchIgnoresTheCostType` runs the same comparison with unsigned and lexicographic costs.
- `DFSComprehensiveTest.FollowsTheFirstBranchToItsEnd` and `TakesTheShortBranchWhenItWasAddedFirst` hold the two graphs above.
- All of these fail on the v3.2.0 headers, except `TakesTheShortBranchWhenItWasAddedFirst`, where both orders give the same path.
- `tests/mutation/mutation_check.py` plants four depth-first bugs (`f1` to `f4`), among them the original increasing timestamp. The suite notices all four.
- Median of 15 runs, `-O2`, g++ 13.3, one machine: `TraverseAll` on a random graph of 5,000 vertices and 50,000 edges took 34.2 ms at v3.2.0 and 5.4 ms after the change. `Search` along a chain of 100,000 vertices took 388 ms and 101 ms.
