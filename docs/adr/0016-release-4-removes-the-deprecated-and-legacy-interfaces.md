# ADR 0016: Release 4.0.0 removes the deprecated and legacy interfaces

- **Status:** Accepted
- **Decided:** 2026-12-27, by the project owner, who named the interfaces to remove and the one group to keep. The agent wrote the replacements that `docs/guides/migrating_to_4.md` gives.
- **Supersedes:** the sentence of [ADR 0006](0006-search-entry-points-take-the-graph-by-reference.md) that the `std::shared_ptr` forms stay; the sentence of [ADR 0008](0008-search-fields-are-stored-in-place.md) that the field-like members still work; what [ADR 0004](0004-dfs-runs-on-its-own-stack.md) says of `DfsStrategy`, which no longer exists; and what [ADR 0009](0009-the-g-cost-is-the-cost-of-the-path.md) and [ADR 0011](0011-bfs-and-dfs-leave-no-costs-in-the-context.md) say of `BfsStrategy` and `DfsStrategy`.

## Decision

Release 4.0.0 removes these interfaces:

1. `BfsStrategy`, `DfsStrategy`, `MakeBfsStrategy` and `MakeDfsStrategy`.
2. The field-like members of `SearchVertexInfo`: `is_checked`, `is_in_openlist`, `parent_id`, `g_cost`, `h_cost` and `f_cost`.
3. `Graph::GetTotalVertexNumber()` and `Graph::GetTotalEdgeNumber()`.
4. The `use_legacy` argument of `SearchContext::SetParent` and `SearchContext::GetParent`.
5. The aliases `BreadthFirstSearch` and `DepthFirstSearch` at the end of `bfs.hpp` and `dfs.hpp`.
6. The `std::shared_ptr<Graph>` overloads of `Dijkstra`, `AStar`, `BFS` and `DFS`.
7. `Tree`'s public inheritance from `Graph`, which [ADR 0015](0015-a-tree-is-built-on-a-graph-and-is-not-one.md) records in full.

The search overloads that take no `SearchContext` stay. Their comments no longer call them legacy.

The library stays on C++11.

## Context

Each of the seven was deprecated, labelled as legacy, or kept for compatibility in 3.x, and each had a replacement in 3.6.0. The owner asked that 4.0.0 remove stale interfaces and dead code, and that the data structures and algorithms follow commonly accepted conventions.

## Why this design

A major release is the one place where a caller expects a name to go. Each removed interface had a second way to do the same thing, and two ways are two things to test and to keep in step: the field-like members went through the attribute map while the searches used the fields, and `use_legacy` kept a second parent that no search read.

The overloads without a context stay because they are the shortest correct call. Each makes a context for the call, so concurrent calls on a graph that no thread changes are safe.

## Alternatives rejected

- **Keep the seven, marked deprecated, through 4.x.** A caller would keep compiling with warnings. Rejected: the owner asked for their removal in this release, and each one costs tests and a planted bug for behaviour nothing in the library uses.
- **Remove the overloads without a context too,** so that every search names its context. Rejected by the owner: they are not stale, and a caller who runs one search has no use for a context.
- **Move to C++14 or C++17 in the same release.** Rejected by the owner for 4.0.0.

## Consequences

- A program that uses one of the seven stops compiling. `docs/guides/migrating_to_4.md` gives the replacement for each.
- A test or a planted bug was removed only with the interface it covered. `PLAN.md` on the release branch listed each one while the release was prepared, and `CHANGELOG.md` lists the removals.
- A further break of the interface needs its own decision. [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md) holds the questions that waited for the owner, and their answers.
