# ADR 0011: `BFS` and `DFS` leave no costs in the context

- **Status:** Accepted. [ADR 0016](0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) supersedes what this record says of `BfsStrategy` and `DfsStrategy`, which 4.0.0 removed.
- **Decided:** 2026-12-26. The project owner decided that `BFS` and `DFS` leave no costs, on the agent's recommendation. The owner had first approved keeping the path cost in the g cost after both searches, on a recommendation the agent made before reading ADR 0004. The agent then set out both options, and the owner chose this one.

## Decision

`BFS` writes no g, h or f cost for any vertex, as `DFS` writes none ([ADR 0004](0004-dfs-runs-on-its-own-stack.md)). After `BFS::Search`, `BFS::TraverseAll` or `BFS::IsReachable`, each vertex reached is checked and has its parent set, and its costs are unset. (Corrected 2026-12-31: the start has no parent.)

The cost of a path that `BFS` or `DFS` found comes from `SearchContext::ReconstructPath(graph, goal_id, path_cost)`, which sums the edges of the path ([ADR 0010](0010-total-cost-is-summed-from-the-edges-of-the-path.md)).

A g cost that is set in a `SearchContext` is therefore always the cost of a path: Dijkstra, A* and the strategies set it ([ADR 0009](0009-the-g-cost-is-the-cost-of-the-path.md)), and `BFS` and `DFS` do not.

## Context

Through v3.4.0 `BFS` wrote the number of edges from the start into the g cost of each vertex it reached, for an arithmetic cost type, and nothing for any other. A code comment called it optional, for debugging; no doc described it. On a path of two edges costing 10 each, the goal's g cost read 2 after `BFS::Search` and 20 after `Dijkstra::Search` (program run on 2026-12-26).

The same lines made a cost from a number, `Transition{1}`, inside a run-time test of `std::is_arithmetic`. The compiler checks such code for every type, so `BFS::Search` did not compile for a cost type without a constructor from a number, although its comment said it works with any cost type. `BfsStrategy` and `DfsStrategy` had the same defect.

`TODO.md` said on 2026-12-26 that no doc states what the g cost holds after `DFS::Search`. That was wrong: ADR 0004 records that `DFS` leaves no costs.

## Why this design

- It is the rule ADR 0004 already set for `DFS`, the other search that ignores edge costs. The two now behave alike.
- `BFS` never reads an edge cost and never makes a value of the cost type, so it compiles and runs for every cost type. (Corrected 2027-01-01: each entry a search adds to the context holds three costs made by the default constructor. The functions of [ADR 0013](0013-bfs-and-dfs-offer-the-result-limit-and-multi-goal-searches.md) that return a cost read the edge costs of the path.)
- A field holds one kind of value. A hop count in the g cost gave that field a second meaning, and only for some cost types.
- The cost of the path is still available, from the function that owns that meaning.

## Alternatives rejected

- **`BFS` and `DFS` both keep the path cost in the g cost.** After a traversal a caller could read the path cost of every vertex reached, without rebuilding a path for each. Both searches would read edge costs and add them, which needs `operator+` of the cost type, or a compile-time test for it that leaves the g cost unset for a type that cannot be added. It reverses two properties ADR 0004 records for `DFS`: "never reads an edge cost" and "leaves no costs". It adds a read and a write of the g cost for every vertex reached. Nothing in the library, its docs or its samples reads a per-vertex path cost after a traversal.
- **Keep the hop count, in the f cost, as `BfsStrategy` does.** `BfsStrategy` orders its open list by it; `BFS` has a queue and needs no key. The count for a goal is the number of vertices on its path minus one. It would again be a value held only for an arithmetic cost type.
- **Leave the hop count in the g cost and document it.** The g cost would mean a path cost after four searches and a hop count after a fifth.

## Consequences

- A caller who read the hop count from the g cost after a `BFS` search takes the number of vertices of the path minus one. After `BFS::TraverseAll` the count of a vertex is no longer in the context.
- `BFS::Search`, `BfsStrategy` and `DfsStrategy` compile for a cost type without a constructor from a number. The two strategies choose their arithmetic form by overload on `std::is_arithmetic`.
- `tests/unit_test/search_reference_test.cpp` checks on every generated graph that `BFS::Search` and `DFS::Search` leave no cost on a vertex of the path, and that `ReconstructPath` gives the cost of the path. Two tests compile and run the searches for cost types without addition and without a constructor from a number. Planted bugs `z1` and `z2` write a g cost in each search.
