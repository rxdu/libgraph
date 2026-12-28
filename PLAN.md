# Plan: libgraph 4.0.0

This branch prepares the next major release. The last commit of the branch deletes this file.

## Goal

Release 4.0.0 removes stale APIs and dead code. Its data structures and algorithms follow commonly accepted conventions. The library is fit for use on real robots.

## Terms

The project owner accepted these on 2026-12-27, on the agent's proposal.

- **Done** when all four hold:
  1. Every item of the removal list is removed, or the owner has declined it.
  2. Every public header has been reviewed. Each finding is fixed, or recorded in `TODO.md` as accepted by the owner.
  3. Two consecutive review rounds find no defect.
  4. The checks below pass, and the mutation check reports no survivor that is not listed as known.
- **A test or a planted bug is removed only with the API it covers.** The round's report lists each one removed.
- **An API break that is not on the removal list is not implemented.** It gets an ADR with `Status: Proposed`, and the work goes on with the rest.
- **At most six review-and-revise rounds.** After the sixth, the work stops and the report says what is left.
- **No pull request, merge, tag or release without the owner's word.** The branch is pushed when its checks pass.
- The agent makes the revisions. A fresh reviewer agent does each round's review and reads the round's diff, test deletions included.

## Decisions

Decided by the project owner on 2026-12-27, on the agent's recommendation. Each gets an ADR when its change is made.

- 4.0.0 stays on C++11.
- The search overloads that take no `SearchContext` stay. Their "legacy" label goes.
- Release 3.7.0 carries the fixes of `fix/multi-goal-index-and-timeout` before 4.0.0. This branch starts from that branch's tip, `af3c4f4`.

Not decided: whether 4.0.0 adds a search that writes its path into storage the caller gives it, which a search without allocation needs (`TODO.md`, "Open Findings"). The agent asked and gave no recommendation.

## Removal list

| # | What | Record | State |
|---|---|---|---|
| 1 | `BfsStrategy`, `DfsStrategy`, `MakeBfsStrategy`, `MakeDfsStrategy` | ADR 0007, ADR 0013 | removed |
| 2 | The field-like members of `SearchVertexInfo`: `is_checked`, `is_in_openlist`, `parent_id`, `g_cost`, `h_cost`, `f_cost` | `TODO.md` | removed |
| 3 | `Graph::GetTotalVertexNumber()` and `Graph::GetTotalEdgeNumber()`, marked deprecated in `include/graph/graph.hpp` | [ADR 0016](docs/adr/0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) | removed |
| 4 | The `use_legacy` flag of `SearchContext::SetParent` and `SearchContext::GetParent` | [ADR 0016](docs/adr/0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) | removed |
| 5 | The compatibility typedefs at the end of `include/graph/search/bfs.hpp` and `dfs.hpp` | [ADR 0016](docs/adr/0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) | removed; no test used them |
| 6 | The `shared_ptr` overloads of `Dijkstra`, `AStar`, `BFS` and `DFS` | [ADR 0016](docs/adr/0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) | removed |
| 7 | `Tree` deriving publicly from `Graph` | `TODO.md` | removed, [ADR 0015](docs/adr/0015-a-tree-is-built-on-a-graph-and-is-not-one.md) |

## Checks

Run before each push, from a build folder outside the source tree.

1. Coverage build and `make test`: `cmake -DBUILD_TESTING=ON -DCOVERAGE_CHECK=on`.
2. ASan and UBSan, Debug: `-DENABLE_ASAN=ON -DENABLE_UBSAN=ON`, with `ASAN_OPTIONS=detect_leaks=1:abort_on_error=1 UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1`, on `utests` and `allocation_tests`.
3. TSan, Debug: `-DENABLE_TSAN=ON`, built and run under `setarch "$(uname -m)" -R`, with `TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1`.
4. `python3 tests/docs/check_doc_snippets.py`.
5. `python3 tests/mutation/mutation_check.py`.

CI runs the Clang build; no Clang is installed on the development machine.

## Rounds

### Round 1

Reviewed and revised; round 2 starts with a fresh reviewer. The review found defects, so this round does not count toward the two clean rounds the terms ask for.

Tests and planted bugs removed with the API they covered:

- With the strategies (item 1): `StrategyCostTest.BfsStrategyKeepsTheFirstParentAtTheLargestCost`, `StrategyCostTest.BfsStrategyReportsThePathCostOfANonArithmeticCost`, `StrategyCostTest.DfsStrategyReportsThePathCostOfANonArithmeticCost` and `StrategyCostTest.BfsStrategyAndDfsStrategyNeedNoConstructorFromANumber`; the checks of `SearchAlgorithm` with `BfsStrategy` and `DfsStrategy` in `search_reference_test.cpp` and `header_warnings_test.cpp`; planted bugs `f3`, `f4` and `x1` to `x7`.
- With the count functions (item 3): the two assertions of `GraphModificationTest.StandardizedCountingMethods` that compared a count function with its deprecated form. Every other call in the tests now calls `GetVertexCount()` or `GetEdgeCount()` and checks what it checked.
- With the `use_legacy` flag (item 4): the two assertions of `SearchContextComprehensiveTest.ConvenienceMethods` that passed `false`.
- With the field-like members (item 2): `SearchContextComprehensiveTest.LegacyPropertyAccessors`, and the assertions that read or wrote a member in `SimpleAttributeTest`, `SearchVertexInfoTest`, `GenericCostFrameworkTest` and `ThreadSafeSearchTest`, which now call the functions. The model test `search_context_model_test.cpp` wrote and read through the members on half its steps; it now uses the attribute functions with the field's name there, which is the path the members took.
- With `Tree`'s public inheritance (item 7): `TreeInvariantTest.DepthQueryEndsOnACycleMadeThroughTheGraph` made its cycle through a `Graph` reference, which no longer compiles. It is now `DepthQueryEndsOnACycleMadeInTheEdgeLists` and makes the cycle in the public edge lists of two vertices. `GraphReferenceOverloadTest.TreeIsAcceptedAsAGraph` is now `ATreeIsSearchedAsItsGraph`. Planted bugs `t1` and `t2` plant the same two bugs in the rewritten functions.
- With the `shared_ptr` overloads (item 6): `BFSComprehensiveTest.SharedPtrGraphOverloads`, `DFSComprehensiveTest.SharedPtrGraphOverloads` and `HeaderWarningsTest.SharedPointerEntryPoints`.
- Rewritten, not removed: `DFSComprehensiveTest.ConcurrentSearchesWithSharedStrategy` is now `ConcurrentSearchesWithOneContextPerThread` on `DFS::Search`. `DFSComprehensiveTest.ContextAttributeResetBetweenSearches` is now `ContextCounterIsClearedByReset`, which calls `SearchContext::IncrementContextCounter` itself. `TotalCostTest.ASearchThatReportsACostNeedsNoConstructorFromANumber` keeps the check of a cost type with no constructor from a number, on `DijkstraStrategy`.

Found and fixed:

- `Tree::RemoveSubtree` removed the edge above the subtree before it listed the subtree, so a failed allocation left the subtree detached, against the guarantee its header stated. The reviewer inferred this from the code (R5). `AllocationFailureTest.RemoveSubtreeChangesNothingWhenItRunsOutOfMemory` makes each allocation of the call fail in turn; it fails with planted bug `t16`, which restores the old order. The mutation check now builds and runs `allocation_tests` as well as `utests`.

- `SearchContext::GetGCost<T>(vertex_id)` returned `std::numeric_limits<T>::max()` for a vertex the context holds nothing for, which is a default-made value for a cost type that is not arithmetic. `SearchContextShortcutTest.GCostOfAnUnknownVertexIsTheInfinityOfItsType` failed before the fix. Planted bug `k2`.

- The headers, `docs/design/api.md` and the README said the overloads without a `SearchContext` are not thread-safe. Each makes a context for the call. `ThreadSafetyTest.ConcurrentDijkstraSearches` and `ConcurrentAStarSearches` already called them from four threads under TSan; `ThreadSafetyTest.ConcurrentBfsAndDfsSearchesWithoutAContext` is new and does the same for `BFS` and `DFS`. The text is corrected.

- `sample/thread_safe_search_demo.cpp` printed "Reset preserves custom attributes" and held a function that was never called and said the same. `SearchContext::Reset()` clears every vertex attribute (`SearchVertexInfo::Reset`, `include/graph/search/search_context.hpp`). The function is removed and the text corrected.

Found and not acted on:

- `SearchContext::IncrementContextCounter` has no caller in the library now that `DfsStrategy` is gone. Removing it is an API break outside the removal list.

Changed with a fix, not removed: the model test `GraphModelTest.RandomOperationsMatchModel` expected `RemoveUndirectedEdge(a, a)` to return `false` after removing the edge; it now expects `true`, as the fix returns. Planted bugs `y1` and `y2` follow the lines they change.

Checks of round 1, run on 2026-12-28 at the commit `5b38473`; the commits after it change only docs:

| Check | Result |
|---|---|
| Coverage build, `make test` | 494 of 494 tests passed; no warning from a library header |
| ASan and UBSan, Debug | `utests` 470 passed, `allocation_tests` 11 passed |
| TSan, Debug | `utests` 470 passed |
| Docs check | 22 blocks compiled, 4 outputs compared, 0 failures; 143 fragments not compiled |
| Mutation check, 6 jobs, 35 minutes | 133 of 134 planted bugs killed; the one survivor is `s2`, which the check lists as expected; none stale |

Not run: the Clang build, which CI runs.

### Round 1 review

A reviewer agent read all 21 headers under `include/graph/` at commit `f218091` and wrote probe programs. The table holds what it reported. "Probe" means the reviewer compiled and ran a program that showed it; "read" means it reasoned from the code. The agent that revises checks each row against the code before acting on it, and writes the outcome in the last column. Paths are under `include/graph/`.

| # | Finding | Site | Reviewer's evidence | State |
|---|---|---|---|---|
| R1 | `Tree::GetParentVertex` reads `vertices_from.front()` of a vertex that has no parent and is not the root. `AddRoot(1); AddEdge(1,2); AddEdge(2,3); RemoveEdge(1,2); GetParentVertex(2)` reads a null pointer. | `impl/tree_impl.hpp`, `GetParentVertex` | probe, ASan and UBSan | confirmed and fixed: `TreeInvariantTest.TheTopOfADetachedBranchHasNoParent` crashed before the fix; planted bug `t12` |
| R2a | `Graph<int64_t>` and `Graph<long>` do not compile: `GetNeighbors(State)` and `GetNeighbors(int64_t)` are the same signature. | `graph.hpp`, `GetNeighbors` | probe | confirmed and fixed: `IntegerStateTest.AStateOfTheTypeOfAVertexIdCompiles` did not compile before the fix. The by-state form is a template that is off for an integer state, as the other by-state functions are |
| R2b | With an integral `State` and an indexer that is not the identity, every by-state overload is disabled and the argument is taken as a vertex id. `Graph<int,double,Idx>` with `Idx(s)=1000+s`: after `AddVertex(7)`, `HasVertex(7)` is false; `AddEdge(7,8,c)` three times makes three parallel edges. | the `enable_if<!is_integral<T>>` overloads of `graph.hpp` and `vertex.hpp`; `impl/graph_impl.hpp`, `AddEdge` | probe | confirmed with a probe on the snapshot of `f218091` (3 edges, in-degree 3). The parallel edges are fixed: `AddEdge` looks for the edge by vertex id, `IntegerStateTest.AddEdgeFindsTheEdgeItAddedBefore`. That a by-state function takes an integer state for an id is open; the fix changes the API |
| R2c | `DefaultIndexer<int>` is a hard error ("base type 'int' fails to be a struct or class type"), and so is a `final` state class; `Graph<std::string>` has no indexer. `docs/getting-started/quick-start.md` tells the reader to start with `Graph<int>`. | `impl/default_indexer.hpp`, `struct Derived : T, Fallback` | probe | confirmed. An integer state: fixed by an addition, `DefaultIndexer` returns the integer, `IntegerStateTest.AnIntegerIsItsOwnIdUnderTheDefaultIndexer`. The quick start no longer names `string`. A `final` class and `std::string` still need an indexer of their own, which the comment of `DefaultIndexer` says |
| R3 | Nothing validates an edge cost. A negative cost gives a wrong path with no error in a release build, and in a debug build when the search stops before it relaxes that edge. A NaN cost is skipped in release and aborts in debug. `Graph::ValidateEdgeWeight` has no caller, does not reject a negative value, and would not compile for a cost type that is not arithmetic. The heuristic's value is checked by `assert` only, and the start's not at all. | `impl/graph_impl.hpp`, `AddEdge`; `impl/debug_checks.hpp`; `search/dijkstra.hpp`, `search/astar.hpp`, `RelaxEdgeImpl` | probe: edges 1→2 (2), 1→3 (5), 3→2 (−4), 2→4 (1), goal 4 gives `1 2 4` at 3, the shortest is `1 3 2 4` at 2 | confirmed by probe on 2026-12-28; question in `docs/design/v4_api_review.md` |
| R4 | `current_g_cost + edge_cost` overflows a signed integer cost on a branch the answer does not use. | `search/dijkstra.hpp`, `search/astar.hpp`, `RelaxEdgeImpl` | probe with UBSan: `Graph<S,int>`, 0→2 (2e9), 2→3 (2e9) | not rerun this round: the reviewer's UBSan probe is the only evidence; question in `docs/design/v4_api_review.md` |
| R5a | `Graph::AddEdge` states the strong guarantee. A throw from `emplace_back` leaves the reverse reference and both new vertices in place: `edges=0`, `InDegree(2)=1`. `ValidateStructure()` reports that state as valid. | `impl/graph_impl.hpp`, `AddEdge`; `graph.hpp`, `ValidateStructure` | probe with a cost type whose n-th copy throws | confirmed and fixed: `AllocationFailureTest.AddEdgeChangesNothingWhenItRunsOutOfMemory` failed before the fix; planted bugs `x1`, `x2`. `ValidateStructure()` checks both directions: `ValidateStructureTest.ReportsEachKindOfDamage` failed on four kinds before; planted bugs `x7` to `x10` |
| R5b | `AddUndirectedEdge` rolls back with `RemoveEdge(sstate, dstate)` even when the first `AddEdge` only updated an edge that was there. The edge that existed before the call is gone. | `impl/graph_impl.hpp`, `AddUndirectedEdge` | probe | confirmed and fixed: `AllocationFailureTest.AddUndirectedEdgeChangesNothingWhenItRunsOutOfMemory` failed before the fix; planted bugs `x3`, `x4` |
| R5c | `AddEdgeWithResult`, `AddUndirectedEdgeWithResult` and `Tree::AddEdgeWithResult` catch every exception and return `false`, `std::bad_alloc` included. | `impl/graph_impl.hpp`, `impl/tree_impl.hpp` | probe | confirmed and fixed: `AllocationFailureTest.TheFormsThatReturnAFlagDoNotHideALackOfMemory` and `TreeAddEdgeChangesNothingWhenItRunsOutOfMemory` failed before the fix; planted bugs `x5`, `x6` |
| R5d | Comments in `graph.hpp` say `FindVertex()` throws `ElementNotFoundError` (it returns `vertex_end()`) and that the const queries are `noexcept` (three are). | `graph.hpp`, the exception-safety comment | read | confirmed by reading; the comment is rewritten to what the tests above show |
| R6 | `AStar::SearchMultiGoal` documents a heuristic parameter and never calls it. | `search/astar.hpp` | probe: 0 heuristic calls | confirmed by probe on 2026-12-28; question in `docs/design/v4_api_review.md` |
| R7 | `Tree::IsValidTree` and `Tree::GetTreeHeight` recurse once per level. A chain of 100,000 vertices overflows the call stack. `GetTreeHeight` has no cycle guard. | `impl/tree_impl.hpp`, `has_cycle`, `get_height` | probe, 8 MB stack | confirmed and fixed: `TreeInvariantTest.QueriesOfADeepTreeDoNotOverflowTheCallStack` (300,000 levels) and `ACycleMadeInTheEdgeListsIsReported` crashed before the fix; planted bugs `t14`, `t15` |
| R8 | `GetPriority` and each strategy's `GetPriorityImpl` are `noexcept` and return `Transition` by value. A cost type whose copy throws ends the process with `std::terminate`. | `search/search_strategy.hpp`; the four strategy headers | probe | confirmed and fixed: `SearchVariantsTest.AContextIsUsableAfterACostCopyThrew` ended in `std::terminate` before the fix; planted bug `n1`. `tests/benchmark/search_bench.cpp` built with `-O2 -DNDEBUG` at `f218091` and at this change, three runs each on a machine that was not idle: median 3.64 ms before and 3.50 ms after for a new context, 3.09 ms and 3.01 ms for a reused one |
| R9 | `GetGCost`, `GetHCost` and `GetFCost` default their type to `double`. On a `SearchContext<S,int>` `info.GetGCost()` reads as the largest `double`. `SetGCost(0)` on a `double` context stores an `int` attribute and leaves the field unset. | `search/search_context.hpp` | probe | confirmed by probe on 2026-12-28; question in `docs/design/v4_api_review.md` |
| R10 | What "the goal was not reached" looks like depends on the context's history. `ReconstructPath` throws `ElementNotFoundError` on a new context and returns an empty path on one whose earlier search met the vertex. `Size()`, `Empty()` and `HasSearchInfo()` count entries that `Reset()` kept. The branch for a context with no start vertex scans every entry. A path vertex missing from the graph gives an empty path, a missing edge throws. `PathVertexIds` stops silently at a parent id with no entry. | `search/search_context.hpp`, `ReconstructPath`, `PathVertexIds`, `Size` | probe, parts read | confirmed by probe on 2026-12-28; question in `docs/design/v4_api_review.md` |
| R11 | `AddEdgeWithResult` and `AddUndirectedEdgeWithResult` return `true` for an edge that existed, against their comments. `RemoveUndirectedEdge` removes a self-loop, or the one direction a graph holds, and returns `false`. `AddVertexWithResult` creates the vertex, `AddEdgeWithResult` refuses to create vertices, `AddEdge` creates them. | `graph.hpp`, `impl/graph_impl.hpp` | probe | the self-loop: confirmed and fixed, `UndirectedSelfLoopTest.RemovingItReportsTheRemoval`, planted bug `g6`; the model test's expectation for `a == b` changed with it. The other results are open: each changes what a call returns |
| R12 | A `const Graph` or `const Tree` hands out mutable access: `GetAllEdges() const` returns non-const iterators, `Edge::dst` is a non-const `Vertex*`, `Tree::GetRootVertex() const` returns a mutable iterator. `Tree::GetVertexDepth`, `Tree::GetParentVertex`, `Vertex::CheckNeighbour`, `Vertex::GetNeighbours` and `DynamicPriorityQueue::PrintQueue` are queries that are not `const`. | `graph.hpp`, `edge.hpp`, `tree.hpp`, `vertex.hpp` | probe | confirmed by probe on 2026-12-28; question in `docs/design/v4_api_review.md` |
| R13 | `Vertex::state`, `edges_to`, `vertices_from` and `Edge::src`, `dst`, `cost` are public and mutable, so a holder of a `vertex_iterator` can break every invariant of `Graph` and `Tree`. | `vertex.hpp`, `edge.hpp` | read | confirmed by reading `vertex.hpp` and `edge.hpp`, and by the probe for R12; question in `docs/design/v4_api_review.md` |
| R14 | `vertex_iterator`: `operator*` is not `const`; `g.vertex_begin() == cg.vertex_end()` does not compile; `const_vertex_iterator::value_type` is `const Vertex`. | `graph.hpp` | probe | not rerun this round: the reviewer's probe is the only evidence; question in `docs/design/v4_api_review.md` |
| R15 | `Vertex::CheckNeighbour(state)` is ambiguous: two template overloads share a parameter list and one is never defined. | `vertex.hpp`, `impl/vertex_impl.hpp` | probe | confirmed and fixed: the by-state calls added to `VertexIndependentTest.CheckNeighbourFunctionality` did not compile before the fix |
| R16 | `attributes.hpp` alone does not compile (no `<vector>`). `AttributeMap::SetAttribute(key, T&&)` rejects a non-const lvalue. `GetAttributeOr` returns the default on a type mismatch, against its comment. | `attributes.hpp` | probe | confirmed and fixed. The new `headers_alone` build target compiles each public header alone and failed on `attributes.hpp` only. `AttributeMapTest.StoresANamedValueAConstValueAndATemporary` covers the named value. The comment of `GetAttributeOr` now says what it returns for another type |
| R17 | `default_indexer.hpp` declares `void_t` in the global namespace and `enable_if_t` in `namespace std`; leaves two macros defined; `get_ptr(const T&)` returns `T*`; `is_shared_ptr` is unused; an unsigned id of 2^64−1 becomes vertex id −1, the value a search uses for "no parent"; a null `State*` is dereferenced. | `impl/default_indexer.hpp` | probe, parts read | the two names, the macros, `get_ptr` and `is_shared_ptr`: confirmed and fixed, `header_hygiene_test.cpp` did not compile before the fix. A null pointer and an id that does not fit `int64_t`: stated as preconditions in the comment of `DefaultIndexer`; not checked at run time. The id −1: see R28 |
| R18 | `GetEdgeWeight` returns `Transition{}` for a missing edge or vertex, the same as for an edge of cost zero. | `impl/graph_impl.hpp`, `impl/tree_impl.hpp` | probe | confirmed by probe on 2026-12-28; question in `docs/design/v4_api_review.md` |
| R19 | `DynamicPriorityQueue::Pop()` and `Peek()` on an empty queue return `T()`. With one comparator its order is the opposite of `std::priority_queue`'s, which no doc states. Two constructors are not `explicit`. `GetQueueElementNumber()` duplicates `size()`. `PrintQueue()` writes to `std::cout`. | `impl/dynamic_priority_queue.hpp` | probe | confirmed by probe on 2026-12-28; question in `docs/design/v4_api_review.md` |
| R20 | A null graph throws `InvalidArgumentError` from `SearchAlgorithm::Search` and gives an empty result from every other entry point. | `search/search_algorithm.hpp` | probe | confirmed in part by probe on 2026-12-28: the entry points of `Dijkstra` and `BFS` return an empty result, and only `SearchAlgorithm::Search` throws; question in `docs/design/v4_api_review.md` |
| R21 | `Tree`: `a.swap(b)` swaps the vertices and not the root. After `RemoveVertex(root)` no call can give the tree a root unless it is emptied. `GetVertexDepth` returns a depth inside a detached branch. | `impl/graph_impl.hpp`, `swap`; `impl/tree_impl.hpp` | probe | `swap`: fixed with item 7, `TreeRootTest.SwapExchangesTheRoots`, planted bug `t11`. Depth: confirmed and fixed, `TreeInvariantTest.AVertexWithNoPathFromTheRootHasNoDepth` failed before the fix, planted bug `t13`. A tree that lost its root cannot get one: confirmed by reading `AddRoot` and `AddEdge`; open, the fix changes what `AddRoot` does |
| R22 | The overloads without a `SearchContext` were called not thread-safe. The performance tables of `docs/design/thread-safety.md` cite no measurement. | four search headers; docs | read | first part fixed in `7911d2a`. The tables: confirmed, no measurement in the repository gives those figures; withdrawn with one line that says so |
| R23 | Comments promise that `Reserve` or the sized constructor prevents allocation during a search. Each vertex met for the first time still allocates a map node. `Capacity()` returns the bucket count. | `search/search_context.hpp` | read, and ADR 0012 | confirmed and fixed: the comments of the two constructors, `Reserve` and `Capacity`, and the same claim in `README.md` and five docs |
| R24 | `SearchLimits`: zero means no limit, so a caller that passes a computed remaining budget gets an unbounded search when the budget reaches zero. | `search/search_context.hpp`, `search/traversal_support.hpp` | read | confirmed by probe on 2026-12-28; question in `docs/design/v4_api_review.md` |
| R25 | `Dijkstra` and `AStar` have no `SearchWithResult` or `SearchWithLimits`, which `BFS` and `DFS` have. `Dijkstra::Search` takes no comparator and `AStar::Search` does. | `search/dijkstra.hpp`, `search/astar.hpp` | read | confirmed by reading the entry points of `dijkstra.hpp` and `astar.hpp`; question in `docs/design/v4_api_review.md` |
| R26 | Stale interfaces and dead code: `GetEdgeCountStd()`; members that `Tree` re-declares identical to `Graph`'s; `using Graph::Graph` that inherits nothing; commented-out code in `tree.hpp`; `SearchError`, `MemoryError`, `UnsupportedOperationError` thrown by nothing; the context-level attribute functions, with no user in the library; the `catch` in `SearchAlgorithm::ReconstructPath` and its unused `start_id`; `debug::IsNonNegative` for non-arithmetic types; `friend` declarations on structs with no private members; `Edge::GraphType`; a `StateIndexer` in every `Vertex`; `PrintVertex` and `PrintEdge`; unused includes in ten headers; comments about code that is gone; `ResetAllVertices()` in `docs/design/api.md`, which no header declares. | many | read | checked item by item. Removed, none of it public: the `friend` declarations of `Edge` and `Vertex`; `debug::IsNonNegative` for a type that is not arithmetic, which nothing called; the unused `start_id` of the private `SearchAlgorithm::ReconstructPath`; eight unused includes; comments about code that is gone; `ResetAllVertices()` in `docs/design/api.md`. Not dead: the `catch` in `SearchAlgorithm::ReconstructPath` is reached when a strategy's `IsGoalReachedImpl` accepts a vertex other than the goal. Removed earlier with `Tree`'s rewrite: the re-declared members, `using Graph::Graph`, the commented-out code. Open, each removes a public name: `GetEdgeCountStd()`, the three unused exception classes, the context-level attribute functions, `Edge::GraphType`, the per-vertex `StateIndexer`, `PrintVertex` and `PrintEdge` |
| R28 | Found by the revising agent while checking R17. A graph with a vertex whose id is −1 gives an empty path from every search, between two other vertices too: `AddEdge(0,−1,1); AddEdge(−1,1,1); AddEdge(0,1,5)`, then `Dijkstra::Search(0,1)`, `DFS::Search(0,1)` and `BFS::Search(0,−1)` each return no path. −1 is the value a `SearchContext` keeps for "no parent" and "no start". | `search/search_context.hpp`; `impl/graph_impl.hpp`, `ObtainVertexFromVertexMap` | probe on 2026-12-27, built from this branch | open: either a graph refuses the id −1, or a search stops using −1 for "none". Both change the API |
| R29 | Found by the revising agent while checking R22: `docs/guides/performance.md` gave typical times, a gain from context reuse and a memory figure per graph size, and `README.md` a "35% faster search contexts"; no measurement in the repository supports any of them. | `docs/guides/performance.md`, `README.md:10` | read; `grep` of the repository for a source of each figure found none | fixed: withdrawn, each with one line that says so |
| — | The findings that change the API or a result (R2b, R3, R4, R6, R9, R10, R11, R12, R13, R14, R18, R19, R20, R21, R24, R25, R26, R28, and the allocation-free entry point) are put to the owner as twenty-two questions in `docs/design/v4_api_review.md`, each with a recommendation. Its review page is the artifact titled "libgraph — review", built from the commit `d958243`. One agent read the note cold and one checked it against the code; the note was rewritten once with their findings, after each was checked. The largest: the first draft recommended a check that would not have caught its own example of a negative cost. The terms asked for one Proposed ADR for each; one note with a status line holds them instead, because they come from one review. Each decided question moves to an ADR. | `docs/design/v4_api_review.md` | probe `open.cpp` on 2026-12-28, output quoted in the note | open, none implemented |
| R27 | Include guards without a library prefix; no constructor of `Graph` takes an indexer, and copy, move and `swap` do not carry it; `GetEdgeCount()` is O(V) under a comment that calls it efficient; `exceptions.hpp` and `dynamic_priority_queue.hpp` each use a type whose header they do not include (fixed); `SearchMultiGoal` leaves the start flagged in the open list when the start is a goal (confirmed and fixed: `ProductionFeaturesTest.MultiGoalWithTheStartAsAGoalLeavesTheStartExpanded`, planted bug `n2`). | many | read | include guards: fixed, each starts with `XMOTION_GRAPH_`. `GetEdgeCount()`: the comment now gives its O(V) time. The indexer of a `Graph`: open, a constructor that takes one is an addition to decide with R2b |


### Round 2

CI on the pushed commit `6ed019b` passed every job, the Clang build included; the mutation job runs on `main` only.

A fresh reviewer read all 21 public headers and the diff `f218091..6ed019b`, and left its probes outside the repository. It found defects, so this round does not count as a clean round. It compared the test names before and after: the 12 names that are gone match the list of round 1, and it found no test weakened.

| Id | Finding | Site | The reviewer's evidence | State |
|---|---|---|---|---|
| S1 | `GetSearchInfo` marks a slot as listed before it adds it to the list `Reset()` walks. If that addition runs out of memory, no later `Reset()` clears the slot, and a later search on the context returns a wrong path. | `search/search_context.hpp`, `GetSearchInfo` | probe | confirmed and fixed: `AllocationFailureTest.AContextIsUsableAfterASearchRanOutOfMemory` failed at allocations 6 and 9, the reviewer's two; planted bug `k3` |
| S2 | `Tree::RemoveSubtree` shifts the parent's edges with `std::remove_if`, which assigns `Edge` objects. A cost whose assignment throws leaves the tree changed, against the stated guarantee. | `impl/tree_impl.hpp`, `RemoveSubtree` | probe | confirmed and fixed: `TreeInvariantTest.RemoveSubtreeAssignsNoCostOfAnEdgeItKeeps` threw and left 6 vertices; the function now uses the list's `remove_if`; planted bug `t17` |
| S3 | `DynamicPriorityQueue::Push` grows one array and then the other; if the second growth fails, a later `Push` writes past the shorter one. Copy assignment sets the element count before it copies the array. | `impl/dynamic_priority_queue.hpp` | probe under ASan | confirmed and fixed: `AllocationFailureTest.AQueueIsUsableAfterAPushRanOutOfMemory` ended in a segmentation fault and `AQueueIsUnchangedByACopyAssignmentThatRanOutOfMemory` failed; `position_` grows first and copy assignment copies before it changes the target; planted bugs `q13` and `q14`; `docs/design/priority-queue.md` states the guarantee |
| S4 | A comparator that reverses the order (`std::greater`) makes `AStar::Search` and `DijkstraStrategy` return no path where one exists. Two docs present it as a way to find "maximum paths", with a call that does not compile. No test passes a comparator other than the default to a search. | `search/dijkstra.hpp`, `search/astar.hpp`; `docs/design/search_algorithms.md`, `docs/guides/advanced_features.md` | probe | confirmed in part. The reviewer's "no test passes a comparator other than the default" is wrong: `SearchVariantsTest.CostOrderedOnlyByACallersComparator` passes one to both A* and the Dijkstra strategy. A reversed comparator does return no path, because the value of an unreached vertex is then the best cost; that is a precondition no comment stated. Fixed: the two docs withdraw the maximum-path claim and state the three things a comparator must satisfy, and so does the comment in `search_strategy.hpp`. Whether a search should refuse such a comparator is question Q23 of the review note |
| S5 | After `a = std::move(b)` on two trees, `b` holds `a`'s old vertices with `a`'s old root id replaced by its own, so its root can have a parent. | `impl/graph_impl.hpp`, move assignment; `tree.hpp` | probe | confirmed and fixed: `TreeRootTest.AMovedFromTreeIsAValidTree` failed; `Tree` declares its move operations; planted bug `t18`. A planted bug that kept the root flag of a tree moved from by construction survived and was dropped: with an empty vertex map the flag changes no answer, which the comment on that line now says |
| S6 | `docs/design/api.md` names `Vertex::GetId()`, `Edge(Vertex*, Transition)`, `Edge::operator!=` and `AlgorithmError`, none of which exists; it gives the wrong base class of the exceptions, calls an `explicit` conversion implicit, and gives O(1) for adding an edge. | `docs/design/api.md` | probe for the first four, read for the rest | confirmed against `vertex.hpp`, `edge.hpp` and `exceptions.hpp`; `docs/design/api.md` corrected: `GetVertexID()`, the three-argument `Edge` constructor, no `operator!=`, the five classes the library throws with `std::runtime_error` as the base, `explicit operator bool`, and Add Edge as O(out-degree of the source) |
| S7 | `docs/design/thread-safety.md` says context reuse "eliminates repeated allocations", and shows a block that needs C++17. | `docs/design/thread-safety.md` | read | confirmed: `docs/guides/performance.md` says what a later search still allocates, so "eliminates" was wrong; the line now links there. The wrapper sketch compiles as C++17 (checked with `g++ -std=c++17 -fsyntax-only`) and the page now says it needs C++17 |
| S8 | Comments and docs: `graph.hpp` names the removed `GetTotalVertexNumber`; `IsReachable` of `BFS` and `DFS` is called more efficient than a search and runs one; `exceptions.hpp` lists examples that throw nothing; `architecture.md` says a state without an id member needs its own indexer; the migration guide omits `Tree::VertexMapType`. | several | read | confirmed and corrected, each against the code: the comment of `Graph::size()`; the comments of `BFS::IsReachable` and `DFS::IsReachable`, which run `Search()`; the comments in `exceptions.hpp`, which now name the functions that throw each class and say which three classes nothing throws; `architecture.md` on integer states; the migration guide's row for `Tree::VertexMapType` |
| S9 | The comment of `Graph` says a failed assignment of a cost leaves nothing else changed. `AddUndirectedEdge` on two existing directions assigns the first before the second throws. | `graph.hpp`, class comment | probe | confirmed by reading `AddUndirectedEdge`; the comment of `Graph` now says the first direction may hold the new cost |
| S10 | A goal of `vertex_end()` is dereferenced by `AStarStrategy` when `SearchAlgorithm` is called directly; a comment written in round 1 says no search reaches it. | `search/search_algorithm.hpp` | probe: SEGV | confirmed by reading `AStarStrategy::InitializeVertexImpl`; the comment written in round 1 was wrong and is corrected. No public entry point of `AStar` passes `vertex_end()` |
| S11 | `Tree::IsValidTree()` is true for a tree with a detached cycle made in the public edge lists. | `impl/tree_impl.hpp`, `IsValidTree` | probe | confirmed and fixed: `TreeInvariantTest.ACycleTheRootDoesNotReachIsReported` failed, and also for a tree without a root whose vertices form a cycle, which the reviewer did not report. `IsValidTree()` now also asks `IsConnected()`; planted bug `t19` |
| S12 | `AttributeMap::SetAttribute("k", "literal")` does not compile. | `attributes.hpp` | probe | confirmed by reading: neither `SetAttribute` form takes an array. Not a defect of a working call; the comment now says a string literal is passed as a `std::string`. No doc or sample passes a literal. Whether a literal should be accepted, and as which type, is question Q24 of the review note |
| S13 | `-Wshadow` warns at four places in the headers. | `edge.hpp`, `impl/vertex_impl.hpp`, `impl/tree_impl.hpp` | compile | confirmed and fixed: the four warnings reproduced with `-Wshadow`; names changed in `edge.hpp`, `impl/vertex_impl.hpp`, `vertex.hpp` and `impl/tree_impl.hpp`. `headers_alone` and the two warning-checked test files now build with `-Wshadow -Werror`, and the build failed on the four sites before the change. Planted bug `t5` was updated to the new name |
| S14 | `attributes_[key] = unique_ptr(new ...)`: if the entry is made before `new` throws, the key keeps a null holder. The reviewer could not make it happen with g++ 13. | `attributes.hpp` | read; not observed | not observed with GCC, as the reviewer said: `AllocationFailureTest.AnAttributeMapHoldsNoNameWithoutAValueWhenOutOfMemory` passed before the change. Fixed by construction: `Store()` takes the finished value. Planted bug `u1` writes the other order out and the test fails on it. Found beside it and fixed: copy assignment emptied the target before copying, `AnAttributeMapIsUnchangedByACopyAssignmentThatRanOutOfMemory` failed at allocations 1 to 3; planted bug `u2` |

The reviewer also noted two things that are not defects of this round:

- `DFSComprehensiveTest.CustomTransitionComparator` passes no comparator, and `DFS` takes none. The test was there before this branch. It is now `DFSComprehensiveTest.IntegerCostType`, with the same body. `BFSComprehensiveTest.CustomTransitionComparator` had the same fault and is renamed the same way.
- The move constructor of `Graph` makes a new `StateIndexer` and does not move the source's. That is the question Q21 of the review note, an indexer that carries data.

Round 2 removed no test and no planted bug. It added 8 tests and 8 planted bugs (`k3`, `t17`, `t18`, `t19`, `q13`, `q14`, `u1`, `u2`), and changed the text of `t5` to follow a renamed local. A planted bug that kept the root flag of a tree moved from by construction was written and dropped in this round, because no call can tell it from the code: the comment on that line says why.

Two questions joined the review note: Q23, a comparator that reverses the order of costs, and Q24, a string literal as an attribute value. Neither is implemented.

Round 2 is not a clean round: the reviewer found defects. Two clean rounds in a row are still to come, and four rounds are left.

Checks of round 2, run on 2026-12-28 at the commit `339d2bf`; the commit after it changes only `PLAN.md` and `TODO.md`:

| Check | Result |
|---|---|
| Coverage build, `make test` | 502 of 502 tests passed; no warning from a library header |
| ASan and UBSan, Debug | `utests` 473 passed, `allocation_tests` 16 passed |
| TSan, Debug | `utests` 473 passed |
| Docs check | 22 blocks compiled, 4 outputs compared, 0 failures; 142 fragments not compiled |
| Mutation check, 6 jobs, 38 minutes | 141 of 142 planted bugs killed; the one survivor is `s2`, which the check lists as expected; none stale |

Not run: the Clang build, which CI runs. `AllocationFailureTest.AnAttributeMapHoldsNoNameWithoutAValueWhenOutOfMemory` matters most there, because Clang may evaluate the two sides of an assignment in the other order.

### Round 3

A fresh reviewer read all 21 public headers and the diff `6ed019b..4ba275f` at the commit `4ba275f`, in a snapshot worktree, and left its probes outside the repository. It found defects, so this round does not count as a clean round. It ran the eight planted bugs of round 2 one at a time and each was caught by its own new test; it found no test or planted bug removed or weakened. It reported 16 headers as "looked, found nothing", and two probes that found nothing: 43359 checks of the four searches on one reused context against a reference, and 180000 steps of tree operations against a model, both under ASan and UBSan.

Each finding is checked against the code before it is acted on.

| Id | Finding | Site | The reviewer's evidence | State |
|---|---|---|---|---|
| T1 | Dijkstra and A* report no path when the cheapest path costs exactly `CostTraits<T>::infinity()`, and a debug build aborts on an assertion. The precondition written in round 2 says "not smaller than", which allows equality. | `search/dijkstra.hpp`, `search/astar.hpp`, `impl/debug_checks.hpp` | probe | confirmed by reading `RelaxVertexImpl` of both strategies and `AssertCostNotOverflowed`. The assertion shows the intended domain: a path cost below `infinity()`. Not changed in code, because the other fix changes the relaxation of every edge, a performance-critical path, and what a cost of `infinity()` means; the finding joins question Q15 of the review note. Corrected: the comment in `search_strategy.hpp`, the comment of `CostTraits` and the guide now say every path cost is smaller than `infinity()`. `SearchVariantsTest.APathOneBelowInfinityIsFound` holds the boundary: a `uint8_t` path of 254 is found by a sum and by one edge |
| T2 | `DefaultIndexer` does not compile for a state with both `id` and `id_`; its comment says `id` comes first. | `impl/default_indexer.hpp` | probe: compile error | confirmed and fixed: `StateIndexerPrecedenceTest.GetIdComesBeforeIdAndIdBeforeId_` did not compile, with the reviewer's error; the `id_` overloads now also require that the state has no `id`. No planted bug: undoing the fix does not compile, which the mutation check counts as not applying |
| T3 | `SearchContext::Clear()` leaves the start vertex, the expansion count, the multi-goal flag and the context attributes of the last search. `ReconstructPath` on parents written after it stops at the stale start. The model test pins this. | `search/search_context.hpp`, `Clear` | probe | confirmed and fixed: the model test failed once its model cleared everything on `Clear`, and `SearchContextClearTest.ClearLeavesNothingOfTheLastSearch` failed on five expectations; `Clear()` now calls `Reset()` and then drops the entries. The model of `SearchContextModelTest.RandomOperationsMatchModel` was changed with the fix: it had recorded the old result. Planted bug `k4` |
| T4 | An attribute set from a const temporary is stored under the const type and cannot be read back. | `attributes.hpp` | probe | confirmed and fixed: `AttributeMapTest.AConstTemporaryReadsBackUnderItsPlainType` threw `std::bad_cast`; the temporary form stores under `std::remove_cv<T>::type`. Planted bug `u3`; `u1` follows the changed line |
| T5 | Tutorial 01 says a second `AddVertex` with the same id overwrites the first; the code keeps the first, and the same page says so elsewhere. | `docs/getting-started/tutorials/01-basic-graph.md` | probe | confirmed: the graph keeps the first vertex (`ObtainVertexFromVertexMap`), and the reviewer's probe printed "Place"; the comment in the tutorial now says so |
| T6 | `docs/guides/performance.md` names scripts, a program and a class the repository does not hold, and still shows figures no measurement supports. | `docs/guides/performance.md` | `git ls-files`, `git grep` | confirmed with `git ls-files scripts tests/benchmark`: none of the named files exists. The guide is rewritten around the three programs the repository holds. Each command in it was run on 2026-12-28: the `g++` line for `search_bench`, `search_bench` with and without arguments, `timing_tests` with a filter, and `scripts/run_unified_benchmarks.sh`. The remaining sample output and its figures are gone, with one line that withdraws them |
| T7 | `README.md` gives Add Edge as O(1). | `README.md` | read | confirmed against `AddEdge`, which looks for the edge first; the README row now reads as `docs/design/api.md` does |
| T8 | Counts that round 2 left stale: "fourteen bugs" of the queue in `priority-queue.md`, "117 planted bugs" and "26 minutes" in `testing.md`. | `docs/design/priority-queue.md`, `docs/design/testing.md` | listing of the planted bugs | confirmed by listing the planted bugs: 16 are in the queue. `priority-queue.md` no longer carries a count, which the script holds; `testing.md` gives the run of round 2 with its date |
| T9 | The migration guide says a program using none of the listed names compiles unchanged, and omits `xmotion::is_shared_ptr`, the global `void_t`, `std::enable_if_t` and two macros that the changelog records as removed. | `docs/guides/migrating_to_4.md` | read | confirmed against `main`, whose `default_indexer.hpp` declares the four names; the migration guide lists them under "Names the Headers No Longer Leak" |
| T10 | Fragments that need C++14 or C++17 without saying so: `std::make_unique`, `std::shared_mutex`, structured bindings. | `docs/guides/advanced_features.md`, `docs/design/search_algorithms.md` | read | confirmed. The `std::make_unique` calls and the structured bindings are rewritten as C++11 in `advanced_features.md`, `search_algorithms.md` and `examples.md`, where the reviewer had not listed two more; the block with `std::shared_mutex` now says it needs C++17. These fragments are among those no check compiles (`TODO.md`) |

Renamed before the review, with the same bodies: `DFSComprehensiveTest.CustomTransitionComparator` and `BFSComprehensiveTest.CustomTransitionComparator` are each `IntegerCostType`.

Round 3 removed no test and no planted bug. It added 4 tests and 2 planted bugs (`k4`, `u3`), and changed the text of `u1` to follow a changed line. Changed with a fix, not removed: the model of `SearchContextModelTest.RandomOperationsMatchModel` now empties everything on `Clear`, as the fixed function does.

Not implemented and left to the owner: a path whose cost is exactly `infinity()` (T1), which is now part of question Q15 of the review note.

Two lessons joined `docs/LESSONS.md`, and `TODO.md` gained the check that would hold one of them.

Round 3 is not a clean round: the reviewer found defects. Two clean rounds in a row are still to come, and three rounds are left, so the loop can still end clean only if rounds 4 and 5, or 5 and 6, find nothing.

Checks of round 3, run on 2026-12-28 at the commit `35fefd9`; the commit after it changes only `PLAN.md`:

| Check | Result |
|---|---|
| Coverage build, `make test` | 506 of 506 tests passed; no warning from a library header |
| ASan and UBSan, Debug | `utests` 477 passed, `allocation_tests` 16 passed |
| TSan, Debug | `utests` 477 passed |
| Docs check | 22 blocks compiled, 4 outputs compared, 0 failures; 139 fragments not compiled |
| Mutation check, 6 jobs, 39 minutes | 143 of 144 planted bugs killed; the one survivor is `s2`, which the check lists as expected; none stale |

Not run: the Clang build, which CI runs. CI on the commit `361cee6`, the end of round 2, passed every job, the Clang build included.

### Round 4

A fresh reviewer read all 21 public headers and the diff `361cee6..f08747b` at the commit `f08747b`, in a snapshot worktree, and left its probes outside the repository. It found defects, so this round does not count as a clean round. It ran planted bugs `k4` and `u3`, both killed, and found no test or planted bug removed or weakened. It reported 15 headers as "looked, found nothing". Probes that found nothing: 90,000 graph and tree operations of which 51,488 ended by an exception, 240,000 queue steps against a model, 136,791 searches with limits and several goals, and 1,160 searches ended by an exception with the context reused after each, all under ASan and UBSan.

Each finding is checked against the code before it is acted on.

| Id | Finding | Site | The reviewer's evidence | State |
|---|---|---|---|---|
| U1 | `AStar` returns a path that is not shortest for a cost type narrower than `int`, or one whose `operator+` returns another type: the sum given to `SetFCost` has that other type, so the f cost is stored as a named attribute and every priority reads as `infinity()`. | `search/astar.hpp`, `InitializeVertexImpl` and `RelaxVertexImpl` | probe | confirmed and fixed: `SearchVariantsTest.CostTypesNarrowerThanInt` compares A* and Dijkstra with a reference for `short` and `uint16_t` and failed for A* on every generated graph, 12 to 28 goals each; `OneByteCostTypes` covers `uint8_t` and `int8_t`. Both strategy functions now bring the sum to `Transition` before they store it. Planted bug `a9`; `a1` and `a2` follow the changed line. The reviewer's second case, an `operator+` that returns another type, takes the same path and has no test of its own |
| U2 | A search that returns before it starts (a null graph, a start or goal not in the graph, no goals) does not reset the context, which then still describes the search before. The docs say every search resets it first. | the entry points of `search/dijkstra.hpp`, `astar.hpp`, `bfs.hpp`, `dfs.hpp`, `search_algorithm.hpp` | probe | confirmed and fixed: `SearchEntryPointTest.ASearchThatCannotStartResetsTheContext` drives 37 calls over every entry point that takes a context, and all 37 left the expanded count, the start vertex, a g cost and a parent of the search before. Each public entry point now calls `Reset()` first; the five resets inside the private search loops are removed, since every caller has reset. Planted bugs `r11` to `r18` are new, and `r1` and `r2` follow the moved resets; all ten killed. `search_bench` on a reused context: median 2.88 ms, against 3.50 ms measured in round 1 on another build, so no loss is visible |
| U3 | A `Push` that runs out of memory inside the sift, for an element whose move or copy allocates, leaves the queue changed. `priority-queue.md` and the changelog say a `Push` that cannot get memory leaves the queue as it was. | `impl/dynamic_priority_queue.hpp`, `Push`; `docs/design/priority-queue.md` | probe | confirmed by reading `Push` and `PercolateUp`: the count rises before the sift, and a move of `T` that allocates can fail in it. Not a new fault of the code: `priority-queue.md` already says a `T` whose assignment throws during a sift leaves a queue fit only to be destroyed. The sentence added in round 2 claimed more than the fix gave; it and the changelog entry now limit the guarantee to the growth of the arrays. A search's open list is a local of the search and is destroyed when an exception ends it, and the reviewer's fuzz of such searches found the context usable afterwards |
| U4 | An unscoped enum as a vertex id does not compile: the by-state overloads take it. | `graph.hpp`, the overloads disabled for integral types | probe: compile error | confirmed by reading the overloads, which are disabled for integral types only. Not changed: taking an enum for an id is the question of Q3 over again for a state that is an enum, so the finding joins Q3 of the review note |
| U5 | `docs/guides/examples.md`: the table of contents links six sections the page does not have; six sketches pair a graph of a custom cost type with `SearchContext<State>`, which no search accepts, under the sentence "The library calls in them are real". The same pairing is in `docs/design/search_algorithms.md`. | `docs/guides/examples.md`, `docs/design/search_algorithms.md` | link check; probe: compile error | confirmed: the six headings do not exist, and no search takes a `SearchContext<State>` with a graph of another cost type. The table of contents lists the four sections the page has; the seven contexts in `examples.md` and one in `search_algorithms.md` name their cost type |
| U6 | `docs/design/search_algorithms.md` uses a member `priority_queue` that `SearchContext` does not have, and searches a custom cost type with no `CostTraits`. | `docs/design/search_algorithms.md` | read | confirmed against `SearchContext`, which has no member `priority_queue`, and against the `static_assert` of `CostTraits`. The bidirectional sketch is withdrawn with one line, since the library has no such search; the custom-cost block declares its context and points to the `CostTraits` example |
| U7 | `docs/guides/advanced_features.md` says three `AddEdge` calls trigger assertions, and that heuristic values are checked; `AddEdge` asserts nothing and the start's heuristic value is not checked. | `docs/guides/advanced_features.md` | probe | confirmed against `debug_checks.hpp` and the two strategies: only a relaxation asserts, and `InitializeVertexImpl` checks no heuristic value. The section now says which checks run, when, and that `AddEdge` runs none. The start's value stays unchecked; the page says so |
| U8 | `sample/tuple_cost_demo.cpp` prints an explanation its cost type does not follow; `sample/incremental_search_demo.cpp` prints two empty paths. | `sample/` | probe; program output | confirmed by running both. `incremental_search_demo` added only the start's neighbours and printed two empty paths; it now grows the graph one ring at a time, searches after each, and prints the 13-cell path that both searches find. `tuple_cost_demo` called the sum of a path's priority levels its priority; its text now gives the sums 1, 4, 7 and 9, and says why Standard beats Enhanced. `docs/doxygen/mainpage.md` and `CLAUDE.md` describe the first as it is |
| U9 | `docs/design/architecture.md` says every code block on the page compiles; two are fragments. | `docs/design/architecture.md` | docs check | confirmed with the docs check, which builds the blocks that include a header; the sentence now says that and calls the shorter blocks quotations |
| U10 | `docs/design/testing.md` gives a run of 142 planted bugs; the script holds 144. | `docs/design/testing.md` | `--list` | not changed: the sentence gives a run with its date, and that run had 142 planted bugs. The count of the script is not copied into the doc (lesson of round 3) |
| U11 | Tests of round 3: `APathOneBelowInfinityIsFound` has one path to each goal, so it passes with U1 present; the `"made"` line of `AConstTemporaryReadsBackUnderItsPlainType` passes without the fix; the fix of T2 has no planted bug. | `tests/unit_test/` | read; `u3` run | confirmed. A* on a narrow cost type with two routes is now tested (U1). The `"made"` line used a const prvalue of `int`, which is an `int`; it now uses a function that returns `const std::string`, which fails without the fix as the `"moved"` line does. The fix of T2 still has no planted bug: every way to undo it is a compile error, which the mutation check counts as a planted bug that no longer applies, and the test that guards it is the compile of `StateIndexerPrecedenceTest` |

Round 4 removed no test and no planted bug. It added 3 tests: `SearchVariantsTest.CostTypesNarrowerThanInt`, `SearchVariantsTest.OneByteCostTypes` and `SearchEntryPointTest.ASearchThatCannotStartResetsTheContext`. It added 9 planted bugs: `a9`, and `r11` to `r18`. Changed to follow changed lines: the text of `a1` and `a2`; `r1`, which removes the three resets of `SearchAlgorithm` that are not in `Search`; and `r2`, which now removes the three resets of `BFS` that are not in `Search`, where it removed the one in the private loop. Changed, not removed: one line of `AttributeMapTest.AConstTemporaryReadsBackUnderItsPlainType` (U11).

Not implemented and left to the owner: an enum given as a vertex id (U4), which is now part of question Q3 of the review note.

One lesson joined `docs/LESSONS.md`: a search is tested with a cost type narrower than `int`.

Round 4 is not a clean round: the reviewer found defects, two of them in the library's behaviour (U1, U2). Two rounds are left, so the loop ends clean only if rounds 5 and 6 both find nothing.

CI on the commit `f08747b`, the end of round 3, passed every job, the Clang build included.

Checks of round 4, run on 2026-12-28 at the commit `41ebf99`; the commit after it changes only `PLAN.md`:

| Check | Result |
|---|---|
| Coverage build, `make test` | 509 of 509 tests passed; no warning from a library header |
| ASan and UBSan, Debug | `utests` 480 passed, `allocation_tests` 16 passed |
| TSan, Debug | `utests` 480 passed |
| Docs check | 22 blocks compiled, 4 outputs compared, 0 failures; 138 fragments not compiled |
| Mutation check, 6 jobs, 45 minutes | 152 of 153 planted bugs killed; the one survivor is `s2`, which the check lists as expected; none stale |

Not run: the Clang build, which CI runs.

### Round 5

A fresh reviewer read all 21 public headers and the diff `f08747b..41ebf99` at the commit `41ebf99`, in a snapshot worktree, and left its probes outside the repository. It found defects, so this round does not count as a clean round. None makes a search return a wrong path. It ran the eleven planted bugs of round 4, all killed, and found no test or planted bug removed or weakened. It reported 15 headers as "looked, found nothing". Probes that found nothing: 408,846 searches with 14 cost types against its own references on one reused context, under ASan and UBSan; 4,160 searches on 8 threads under TSan; all headers under `-Wall -Wextra -Wshadow -Wconversion -pedantic`; 137 paths and 180 links of the docs; the six samples.

Each finding is checked against the code before it is acted on.

| Id | Finding | Site | The reviewer's evidence | State |
|---|---|---|---|---|
| V1 | The README's `add_subdirectory` snippet links `xmotion::graph`, which the source tree does not define; the installed package's version is `..`, so `find_package(graph 3.6)` fails. | `CMakeLists.txt`, `README.md` | a consumer project, both ways | confirmed and fixed: `tests/package` is a consumer project that CTest configures, builds and runs both ways, and both tests failed with the reviewer's two messages. The source tree now defines the alias `xmotion::graph`, and the version file takes `PROJECT_VERSION`. Found on the way and left in `TODO.md`: an embedding project also builds the samples |
| V2 | The three limit loops differ on the start: `DFS` counts it without asking, `BFS` only when it is a goal, `Dijkstra` and `AStar` always ask first. The review note and ADR 0013 state the `DFS` rule for all. | `include/graph/search/search_algorithm.hpp`, `bfs.hpp`, `dfs.hpp` | probe with a 1 ms timeout and a slow heuristic | confirmed by reading the three loops. Not changed in code: only a timeout that has already passed is true at a count of 0, the `BFS` case cannot be reproduced without a clock a test can set, and ADR 0014 records the `AStar` case. The comment in `bfs.hpp`, the search guide and Q5 of the review note now say what each loop does; the wrong bullet in Q5 is replaced, ADR 0013 carries a one-line retraction, and option A of Q5 now includes one rule for the three loops |
| V3 | The debug checks take a cost of a class type by value, so a search copies it three times for each edge it relaxes, in every build. | `include/graph/impl/debug_checks.hpp` | copy counts at `-O2 -DNDEBUG` | confirmed and fixed: `DebugChecksTest.ACostOfAClassTypeIsNotCopied` counted one copy for each of the four checks; their overloads for a type that is not arithmetic now take a reference. Planted bugs `v1` and `v2` |
| V4 | `AStar` computes a path cost plus a heuristic value past the largest value while every path cost is in range, for a vertex that cannot reach the goal. | `include/graph/search/astar.hpp` | probe under UBSan | confirmed by reading; the reviewer's runs returned the right path. Not changed in code, as with the path cost of exactly `infinity()` in round 3: the comment of `AStarStrategy` and the guide now state that the sum has to fit the cost type, `SearchVariantsTest.AnFCostOfTheLargestValueIsInOrder` tests the boundary, and the finding joins Q15 |
| V5 | Three sketches do not compile: `RemoveVertex` used as a `bool`, a default-cost context in a class template over the cost type, a one-argument heuristic. | `docs/guides/advanced_features.md`, `docs/design/thread-safety.md` | compiled each | confirmed against the headers and corrected; the two thread-safe wrappers were compiled with an `int` cost afterwards. A script over every code block of the docs then looked for a one-argument `SearchContext` beside a graph of another cost type or in a template over the cost, and found none left |
| V6 | The start's half of the fix of U1 has no test and no planted bug. | `include/graph/search/astar.hpp`, `tests/mutation/mutation_check.py` | a planted bug of its own survived | confirmed. `OneByteCostTypes` now uses a heuristic that is 1 away from the goal and reads the f cost of the start; planted bug `a10`, killed |
| V7 | Setup commands that fail as written: a clone without `--recursive` before a build with tests, and two without `cd libgraph`. | `docs/getting-started/tutorials/README.md`, `docs/getting-started/quick-start.md`, `README.md` | ran the first; read the others | confirmed by reading and corrected |
| V8 | Smaller claims: the heuristic as "third parameter"; a `TravelCost` whose comfort is 0 for every path; `MultiGoalResult` said to extend `PathResult`; the overflow assertion said to hold for every arithmetic type; version labels of 3.6.0 on this branch. | docs, `include/graph/search/search_context.hpp`, `CMakeLists.txt` | read; probe of the comfort example | confirmed and corrected, except the last. Both `TravelCost` examples now default the comfort to its highest level; compiled and run, each returns the route of comfort 9 over the route of comfort 2. The version labels and the `[Unreleased]` section of the changelog belong to the release step, which waits for 3.7.0 and the owner's word |

Round 5 removed no test and no planted bug. It added 2 tests in `utests`, `SearchVariantsTest.AnFCostOfTheLargestValueIsInOrder` and `DebugChecksTest.ACostOfAClassTypeIsNotCopied`, and 3 CTest tests, `package_as_subdirectory`, `package_install` and `package_as_installed`. It added 3 planted bugs: `a10`, `v1` and `v2`. Changed, not removed: the heuristic and one more expectation in the helper of `SearchVariantsTest.OneByteCostTypes` (V6).

Not implemented and left to the owner: one rule for the start in the three limit loops (V2, Q5), and the sum of a path cost and a heuristic value (V4, Q15).

One lesson joined `docs/LESSONS.md`: a doc defect is searched for as a class, in every doc.

Round 5 is not a clean round. One round is left, so the loop cannot end on two clean rounds: it stops after round 6 and reports what is left.

Checks of round 5, run on 2026-12-28 at the commit `9e1c73e`; the commit after it changes only `PLAN.md`:

| Check | Result |
|---|---|
| Coverage build, `make test` | 514 of 514 tests passed; no warning from a library header |
| ASan and UBSan, Debug | `utests` 482 passed, `allocation_tests` 16 passed |
| TSan, Debug | `utests` 482 passed |
| Docs check | 22 blocks compiled, 4 outputs compared, 0 failures; 138 fragments not compiled |
| Mutation check, 6 jobs, 46 minutes | 155 of 156 planted bugs killed; the one survivor is `s2`, which the check lists as expected; none stale |

Not run: the Clang build, which CI runs.

### Round 6

A fresh reviewer read all 21 public headers and the diff `41ebf99..9e1c73e` at the commit `9e1c73e`, in a snapshot worktree, and left its probes outside the repository. Its brief pointed at what the five rounds before had not checked: the ADRs against the code, the build and the package, the standard headers each public header includes, the fragments of the docs, and the tests themselves. It found defects, so this round does not count as a clean round. It found none in the documented behaviour of the documented entry points. It ran eleven planted bugs, all killed, and found no test or planted bug removed or weakened. Probes that found nothing: the suite under ASan and UBSan and under TSan; every public template instantiated as C++11 with `-pedantic-errors`; nine narrow or unusual cost types; 358 points at which a copy of a state or a cost throws, each leaving the structure as it was; the ids at both ends of `int64_t`; 181 links.

Each finding is checked against the code before it is acted on.

| Id | Finding | Site | The reviewer's evidence | State |
|---|---|---|---|---|
| W1 | A strategy with its own `IsGoalReachedImpl` gets no path, or a path that is not the one searched: the loop stops where the strategy says, and the path is rebuilt to the goal it was given. | `include/graph/search/search_algorithm.hpp` | probe with a strategy that stops one vertex early | confirmed and fixed: `SearchStrategyTest.AStopConditionGivesThePathToTheVertexItAccepted` failed on `Search`, `SearchWithResult` and `SearchWithLimits`. The two private loops now return the vertex at which the strategy stopped, and the path is rebuilt to it. Planted bugs `y7` to `y9`; `y1` to `y3` follow the changed lines |
| W2 | Nine public headers use a name of the standard library whose header they do not include. The release no longer passes `<limits>` on through `graph/graph.hpp`, so "compiles unchanged" in the migration guide is too strong. | `include/graph/` | script; two compile probes | confirmed with a script of the agent's over the 21 headers, which gave the reviewer's list. The includes are added. No failing test could be shown: each header compiles alone under libstdc++, the only standard library at hand. The migration guide names `<limits>`; a probe showed `<functional>` is passed on again. `TODO.md` holds the missing check |
| W3 | The unit tests never compile the library as C++11: GoogleTest makes the targets that link it compile as C++17. | `tests/googletest/`, `build/compile_commands.json` | the compile commands | confirmed by reading the compile commands. `tests/cxx11/instantiation.cpp`, taken from the reviewer's probe, instantiates the public templates in full and calls each search entry point; it builds as C++11 with `-pedantic-errors -Wall -Wextra -Wshadow -Werror`, and CTest runs it |
| W4 | A build with tests installs and packages GoogleTest. | `tests/CMakeLists.txt` | install into a scratch prefix; `cpack` | confirmed and fixed: the consumer project of `tests/package` now fails if the install holds GoogleTest, and did; `INSTALL_GTEST` is off |
| W5 | `add_subdirectory` changes the project that adds the library: its build type becomes `Release`, `BUILD_TESTING` is defined as `OFF`, its CPack settings are the library's, `MINIMAL_PRINTOUT` is defined for it. The `TODO.md` item of round 5 said it inherits the output directories, which it does not. | `CMakeLists.txt` | four consumer projects | confirmed and fixed for the first three: the consumer project fails on each, and failed on the build type; they are now set only when the library is the project being built. `MINIMAL_PRINTOUT` is removed: no file of the repository reads it. Left in `TODO.md` for the owner: the samples and the install rules of an embedded build. The wrong clause of the `TODO.md` item is retracted there |
| W6 | Install directories: the configure report names a folder nothing is installed to, four cache entries do nothing, and `CMAKE_INSTALL_INCLUDEDIR` gives a package that cannot be found. | `CMakeLists.txt` | three installs | confirmed by an install with `-DCMAKE_INSTALL_INCLUDEDIR=inc` into a scratch prefix: the consumer project failed with "includes non-existent path". The exported target now names the directory the headers go to, and the consumer project then built and ran. The four cache entries and their report are removed. No CTest test holds this |
| W7 | The Doxygen input path does not exist; commands of CMake later than the stated minimum; `Threads` required but not linked; `STATIC_CHECK` silent without `cppcheck`; a header-only package tied to an architecture. | `docs/doxygen/Doxyfile`, `CMakeLists.txt`, `cmake/graphConfig.cmake.in` | read | not changed: none could be checked on this machine, which has no `doxygen`, no `cppcheck` and no older CMake. Each is in `TODO.md` |
| W8 | CI's sanitizer jobs do not run `allocation_tests`. | `.github/workflows/ci.yml` | read | confirmed; the ASan and UBSan job now runs it, as the local check does |
| W9 | Two concurrency tests pass with searches that throw or return a wrong path; three more assert only "more than none". | `tests/unit_test/threadsafe_search_test.cpp`, `thread_safety_test.cpp` | read; the tests' output | confirmed. `ConcurrentAStarSearches` and `HighConcurrencyStressTest` now compare each thread's path with the path the same search finds alone, and expect no exception. The other three are in `TODO.md` |
| W10 | The docs check only syntax-checks complete blocks; three rules of `testing.md` are not true of every test file. | `tests/docs/check_doc_snippets.py`, `docs/design/testing.md` | read; ran eleven blocks | not changed; both are in `TODO.md` |
| W11 | `SearchAlgorithm<...>::SearchWithResult` and `SearchWithLimits` are shown with a graph object and states; they take a pointer and iterators. | `README.md`, `docs/guides/advanced_features.md`, `docs/doxygen/mainpage.md` | compiled | confirmed against the signatures and corrected to the form `docs/design/api.md` shows |
| W12 | `examples.md`: three sketches search a cost type with no `CostTraits`, and two cost types give 0 for a member that `operator+` combines with `std::min`. The second is the class of V8, which round 5 corrected in two other pages only. | `docs/guides/examples.md` | compiled; ran one | confirmed. The page's opening now says what its sketches leave out: the `CostTraits` specialization, and a default value that is the cost of a path with no edge. The sketches are not rewritten |
| W13 | "Works with every cost type" for `BFS` and `DFS`; a `CostTraits` specialization shown outside namespace `xmotion`. | `docs/design/`, `include/graph/search/` comments | compiled | confirmed and corrected: both need what a `SearchContext` needs, and the specialization is shown in its namespace |
| W14 | `thread_safe_search_demo` sets attributes that the search erases and prints the size of the context as the nodes explored; `simple_graph_demo` has a heuristic of 1.41421 over an edge of 1.414; `graph_type_demo` says it runs A*. | `sample/` | ran; read | confirmed and corrected. The first prints `GetNodesExpanded()`: 25 and 9. The second's diagonal edges cost `std::sqrt(2.0)` |
| W15 | The migration guide's replacement for the `use_legacy` attribute reads back -1 for a parent written as an `int`, and `SetGCost(0)` on a `double` context leaves the field unset. | `docs/guides/migrating_to_4.md` | ran | confirmed with a probe of the agent's: -1, and 1.79769e+308. The guide now warns of both |
| W16 | Smaller sentences: a push "allocates nothing"; benchmarks said to measure by thread count; "any callable"; the search classes as templates; the comparator of `AStar` missing from the reference; `ClearAll` without `noexcept`; "unified framework"; the exceptions of the attribute getters; a `Graph<GameState>` with no id; a "bidirectional search" section; a comment that the open list holds 128 entries; a check of admissibility that does not exist; figures a development program prints without a measurement; emoji; a doc missing from the index tree. | docs, two header comments, `tests/devel_test/test_unified_benchmarks.cpp` | read; some compiled | each checked against the code and corrected |
| W17 | ADRs 0001, 0004, 0006 and 0008 say things 4.0.0 made untrue, with no record that supersedes them. | `docs/adr/` | read | confirmed. [ADR 0016](docs/adr/0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) records the owner's decision on the removals and supersedes those sentences; the status line of each older record points to what supersedes it |
| W18 | `CLAUDE.md` asks for underscores in doc file names; three docs have hyphens. | `CLAUDE.md` | read | not changed: the rule is the owner's. In `TODO.md` |

Round 6 removed no test and no planted bug. It added 1 test in `utests`, `SearchStrategyTest.AStopConditionGivesThePathToTheVertexItAccepted`, and 1 CTest test, `cxx11_instantiation`. It added 3 planted bugs, `y7` to `y9`, and changed the text of `y1` to `y3` to follow changed lines. Changed, not removed: `ThreadSafeSearchTest.ConcurrentAStarSearches` and `HighConcurrencyStressTest`, which now expect more than they did.

Round 6 is not a clean round, and it is the last. The loop ends without two clean rounds in a row. What it changed in round 6 has been checked by the tests and the checks below, and by no reviewer.

Checks of round 6, run on 2026-12-28 at the commit `598b8a8`; the commit after it changes only `PLAN.md`:

| Check | Result |
|---|---|
| Coverage build, `make test` | 516 of 516 tests passed; no warning from a library header |
| ASan and UBSan, Debug | `utests` 483 passed, `allocation_tests` 16 passed |
| TSan, Debug | `utests` 483 passed |
| Docs check | 22 blocks compiled, 4 outputs compared, 0 failures; 138 fragments not compiled |
| Mutation check, 6 jobs, 45 minutes | 158 of 159 planted bugs killed; the one survivor is `s2`, which the check lists as expected; none stale |

Not run: the Clang build, which CI runs. CI on the commit `e7193ef`, the end of round 5, passed every job, the Clang build included.

## Second phase

On 2026-12-28 the project owner read the report of the first six rounds, which listed four things left, and answered "address all 4". This section says how the agent read that, so that the owner can correct the reading before anything is released.

1. **Release 3.7.0 first.** Read as: merge pull request 45, release 3.7.0 as 3.6.0 was released, and merge `main` into this branch.
2. **The owner's decisions.** Read as: the owner takes the agent's recommendation on each of the 24 questions of [ADR 0017](docs/adr/0017-release-4-takes-the-recommended-answer-to-each-interface-question.md), which were then in `docs/design/v4_api_review.md`, and on the items of `TODO.md` that waited for the owner. The owner named no option and no trace. Each question is implemented as one commit, so that the owner can strike any one of them by reverting its commit. The questions and their answers move into an ADR when all are implemented.
3. **Review rounds until two in a row are clean.** As the rounds before: a fresh reviewer, each finding checked against the code, a failing test before a fix, the five checks before a push. At most six further rounds, then a report.
4. **The release step of 4.0.0.** Read as: the version labels, the changelog and the deletion of this file. The pull request, the merge, the tag and the release of 4.0.0 still wait for the owner's word, because the reading of point 2 has not been confirmed and a release cannot be taken back.

Answers taken for the 24 questions, each the agent's recommendation: Q1 A and C; Q2 C; Q3 A; Q4 A; Q5 A; Q6 A; Q7 A; Q8 A; Q9 A; Q10 A; Q11 B; Q12 A; Q13 A; Q14 A; Q15 A; Q16 A; Q17 A; Q18 A; Q19 A; Q20 void by Q1; Q21 B, nothing changes; Q22 B, nothing changes; Q23 A; Q24 B.

Answers taken for the items of `TODO.md`: an embedded build neither builds the samples nor installs the library's files; the stated minimum of CMake stays and the file is made to work with it, if a CMake of that version can be had to check it; the Doxygen input is corrected, if a `doxygen` can be had to check it; the three doc files with hyphens are renamed to follow the rule of `CLAUDE.md`.

Progress of the second phase:

| Step | State |
|---|---|
| Pull request 45 merged | done, 2026-12-28, merge commit `d7420e5` |
| 3.7.0 released | done, 2026-12-28: pull request 46 merged as `91c04df`, tag `v3.7.0` |
| `main` merged into this branch | done, `3c2fa3b` |
| The 24 questions | done: one commit for each answer that changes the library, `1edb09e` to `13b3d2f`. Q13 and Q19 are two commits; Q1 and Q20 are one. [ADR 0017](docs/adr/0017-release-4-takes-the-recommended-answer-to-each-interface-question.md) holds the questions, the answers and what an answer holds beyond its option |
| The items of `TODO.md` | done: `a57e03c` (embedded build, with the new option `GRAPH_INSTALL`), `a799b0c` (CMake 3.10.3 was had and run), `2cb9876` (Doxygen 1.9.8 was had and run), `3d2b976` (the renames) |
| Review rounds | rounds 7 to 12 done, which is the six of the terms; none clean. The reports are below |
| Release step | not yet |

### Three items the owner answered

The agent's reports listed three items that waited for the owner. On 2026-12-28 the owner answered: "go with your recommendations for the three open items".

| Item | The recommendation taken | Where it is |
|---|---|---|
| An edge cost of positive infinity is refused only by an assertion | `Dijkstra` and `AStar` throw `InvalidArgumentError` for it, as for NaN | [ADR 0019](docs/adr/0019-dijkstra-and-a-star-refuse-an-edge-of-infinite-cost.md) |
| The option `GRAPH_INSTALL` and points 3 to 5 of ADR 0018 were the agent's | they stand | the Decided line of [ADR 0018](docs/adr/0018-a-project-that-adds-the-library-gets-its-target-and-nothing-else.md) |
| The README names compilers that no check builds with | the line names the compilers CI builds with and says that older ones and MSVC are not tested | `README.md`, Requirements |

While making the first change the agent found that `CostTraits<double>::infinity()` is the largest finite `double`, so the value above it, IEEE infinity, is what the new check refuses, and an edge of exactly the largest finite cost is accepted and its path not found, as the docs state. The wider question, a floating-point path cost that reaches `infinity()` by its sum, is in `TODO.md` and waits for the owner.

### Round 7

A fresh reviewer read the diff `e7193ef..521e1a9`, which no reviewer had read, and all 22 public headers at the commit `521e1a9`, in a snapshot worktree, with its probes outside the repository. It ran 27,467 searches against references of its own with no difference, and found no search or structure that returns a wrong result. It found defects in comments, docs and build files, so this is not a clean round.

Each finding is checked against the code before it is acted on.

| Id | Finding | Site | The reviewer's evidence | State |
|---|---|---|---|---|
| X1 | The header and the changelog give `GetVertex(from)->FindEdge(to)` as the lookup that does not throw. `GetVertex()` returns null for a vertex that is not there. | `include/graph/graph.hpp`, `CHANGELOG.md` | probe under ASan: a null dereference | confirmed with a probe of the agent's: `GetVertex(7)` is null. Both texts now give the lookup in two steps with a test of the vertex between; [ADR 0017](docs/adr/0017-release-4-takes-the-recommended-answer-to-each-interface-question.md) notes it under Q6. No code changed |
| X2 | `set(GRAPH_INSTALL ON)` before `add_subdirectory`, as the README says, installs nothing: `option()` discards the value under the CMake policies the library's file selects. | `CMakeLists.txt`, `README.md` | a parent project; 0 files installed | confirmed: `tests/package` now sets the variable as the README says, and `package_embedded_install_on_request` failed. `option()` is passed over when the name is set; the test passes |
| X3 | An embedded build puts `STATIC_CHECK`, `COVERAGE_CHECK`, `ENABLE_ASAN`, `ENABLE_UBSAN` and `ENABLE_TSAN` into the cache of the project, where they replace the default of an option the project declares later. | `CMakeLists.txt` | a parent project that declares three of them | confirmed: `tests/package` now fails if one of the five is in its cache, and `package_as_subdirectory` failed. The library declares the options of its own build, and makes their settings, only when it is the project being built |
| X4 | `search_context.hpp` cannot be the only include of a file that makes a `SearchContext`: it declares `Graph` and uses its iterators. `traversal_support.hpp` has the same gap through it. The `headers_alone` target includes each header and uses nothing. | `include/graph/search/search_context.hpp`, `tests/CMakeLists.txt` | a three-line program | confirmed: `tests/headers_alone/use_search_context.cpp` and `use_traversal_support.cpp` did not compile. The header includes `graph/graph.hpp`. Four more files use `vertex.hpp`, `edge.hpp`, `attributes.hpp` and `dynamic_priority_queue.hpp` alone; they compiled before the change |
| X5 | The comments of `BFS::SearchWithLimits` and `DFS::SearchWithLimits` say `nodes_expanded` never exceeds `max_expansions`. It is 1 for a limit of 0. | `include/graph/search/bfs.hpp`, `dfs.hpp` | probe | confirmed by reading; the comments now carry the exception that `docs/design/search_algorithms.md` states |
| X6 | With a limit of 0 and a start that has no successor, the result says "cannot be reached", not `limit_reached`. Three sentences say the limit is reported for every goal but the start. | `docs/design/api.md`, `docs/guides/migrating_to_4.md` | probe on two vertices without an edge | confirmed with a probe of the agent's, for the four searches. The code is right: no limit stopped that search. The sentences are corrected, and two tests state the rule at a limit of 0 and at the last allowed expansion; both passed before and after |
| X7 | The page says the heuristic assertion applies to `AStar` "with one goal". It also runs in `SearchMultiGoal`, on the smallest value over the goals. | `docs/guides/advanced_features.md` | probe with a heuristic of -1 | confirmed by reading `AStarStrategy::RelaxVertexImpl`; the sentence is corrected |
| X8 | "Check the first of these" names the wrong one of three conditions; the search checks the second. | `docs/guides/advanced_features.md` | the page itself | confirmed by reading; corrected |
| X9 | The package still has version 3.7.0, so `find_package(graph 4.0)` fails. | `CMakeLists.txt` | an install and a consumer | confirmed; it is the release step of this phase, not yet made |
| X10 | Suspected by the reviewer, not shown: an edge cost of `+inf` gives "no path" without assertions and stops the program with them. | `include/graph/impl/debug_checks.hpp` | probe | confirmed as the docs describe it. It changes a result, so it is an item of `TODO.md` that waits for the owner, with the agent's recommendation |
| X11 | Suspected by the reviewer, not shown as a defect: `Graph<int>` does not take an unscoped `enum` in its template functions. | `include/graph/graph.hpp` | probe | confirmed with a probe: a compile error, present before 4.0.0. In `TODO.md` |

The reviewer listed the eight tests the diff removed and found each removed with an interface that was removed or changed; it found no assertion loosened. It did not read `tests/compile_fail/cases.cpp` or `tests/mutation/mutation_check.py`, read four test diffs by count only, and ran no Clang, TSan or older CMake.

Round 7 removed no test and no planted bug. It added 2 tests in `utests`, `SearchLimitsTest.ASearchWithNothingLeftToExpandDoesNotReportALimitOfZero` and `ASearchThatEndsAtItsLastAllowedExpansionReportsNoLimit`; six files to the `headers_alone` target; and two checks to `tests/package`. It added 3 planted bugs, `w82` to `w84`. [ADR 0018](docs/adr/0018-a-project-that-adds-the-library-gets-its-target-and-nothing-else.md) records the decision on the embedded build, with X2 and X3 in it.

### Round 8

A fresh reviewer read the diff `521e1a9..72d774a` and all 22 public headers at the commit `72d774a`, in a snapshot worktree. Its brief pointed at what round 7 had left: the build files run with CMake in the ways a project adds the library, the exception safety and `const` of every function that changes a structure, the thread-safety claims under ThreadSanitizer, the test diffs round 7 had only counted, the cases that must not compile, and the docs and samples round 7 had not read. It ran 22,870 searches and model tests of `Graph`, `Tree` and `DynamicPriorityQueue` against references of its own with no difference, and found no search or structure that returns a wrong result. It found defects, so this is not a clean round.

| Id | Finding | Site | The reviewer's evidence | State |
|---|---|---|---|---|
| Y1 | The library's `project()` names no language, so CMake enables C as well. A project written in C++ alone that adds the library is made to look for a C compiler, and fails to configure without one. | `CMakeLists.txt` | a three-line parent, configured with `CC` set to a file that does not exist | confirmed: `tests/package` now fails if a language besides C++ is enabled, and `package_as_subdirectory` failed. The project states `LANGUAGES CXX`. Run with CMake 3.10.3 by hand: the library alone with its samples and install, and `tests/package` |
| Y2 | `RobotJointState::GetId()` of the examples packs six joints into 36 decimal digits, which overflows an `int64_t` for every state. | `docs/guides/examples.md` | the function under UBSan | confirmed by the arithmetic. The agent searched the docs for the class, an id that is not different for every state, and found more: `GamePosition::GetId()` gives one id to two positions when a coordinate is negative, and six examples and the section "Hash-Based Indexing" use a hash as an id, which two states can share. All are corrected; the corrected functions ran under ASan and UBSan in a scratch program, and the section is now a complete program that the docs check compiles |
| Y3 | A test compares the root iterator of one temporary tree with the end iterator of another. | `tests/unit_test/graph_interface_test.cpp` | `-D_GLIBCXX_DEBUG` aborts | confirmed by reading; the test now asks one tree, const and not |
| Y4 | An assertion compares `GetEdgeCount()` with itself, left when `GetEdgeCountStd()` was removed. | `tests/unit_test/graph_mod_test.cpp` | read | confirmed and removed; the count is asserted two lines above |
| Y5 | `testing.md` gives the run time of the mutation check for 142 planted bugs. | `docs/design/testing.md` | `--list` | confirmed; the sentence takes the figure of the last full run in the release step |
| Y6 | ADR 0017 says the last commit of the branch deleted `PLAN.md`, which is still there. | `docs/adr/0017-...md` | read | confirmed; the sentence now says what that commit does |
| Y7 | `Tree::GetParentVertex()` and `Vertex::GetNeighbours()` are not `const`, though finding R12 named them with two that were made `const`. No record said they were left. | `include/graph/tree.hpp`, `include/graph/vertex.hpp` | a const tree that does not compile | confirmed: `ConstAccessTest.AConstTreeGivesTheParentOfAVertex` and `AConstVertexGivesItsNeighbours` did not compile. Each has a const form now, which gives a const iterator or pointers to const vertices; the forms that are not const are unchanged |
| Y8 | "Unless the start has no successor" leaves out a start whose only edge is to itself. | `docs/design/api.md`, `docs/guides/migrating_to_4.md` | probe | confirmed by reading the loops; the three sentences say "no edge to another vertex" |
| Y9 | `CLAUDE.md` lists five of the six samples. | `CLAUDE.md` | `ls sample` | confirmed; the sixth is listed |
| Y10 | Suspected by the reviewer, not probed: `SearchVertexInfo::SetAttribute()` with another type under the name of a cost unsets the cost before the allocation that can fail. | `include/graph/search/search_context.hpp` | read | shown by the agent: `AllocationFailureTest.ACostIsKeptWhenAnAttributeOfItsNameRunsOutOfMemory` failed at the sixth allocation. The field is now unset after the map has the value |
| Y11 | Suspected: a project with a target named `graph` cannot add the library; the cache of the project still gains `GRAPH_INSTALL`, the `graph_*` entries and those of `GNUInstallDirs`. | `CMakeLists.txt` | a parent project; its cache | confirmed from the cache of `tests/package`. Not changed: [ADR 0018](docs/adr/0018-a-project-that-adds-the-library-gets-its-target-and-nothing-else.md) states both as consequences, and the target name is in `TODO.md` |
| Y12 | Suspected, read only: `DynamicPriorityQueue::Push()` with the map store can leave an entry of 0 in its map when the copy of the element throws. `Contains()` stays false. | `include/graph/impl/dynamic_priority_queue.hpp` | read | not acted on: the reviewer's own model test with a comparator that throws found the queue sound, and no result depends on the entry |

The reviewer read the four test diffs of round 7 line by line and found every removed or changed assertion to follow a removed or changed interface, except Y4. It found each of the nine cases that must not compile to fail at its marked line for the stated reason. It did not read `search_precondition_test.cpp`, `search_context_interface_test.cpp`, `simple_attributes_test.cpp`, `tree_model_test.cpp`, the changes to `search_reference_test.cpp` and `threadsafe_search_test.cpp`, or 239 entries of `mutation_check.py`; it read `api.md`, `search_algorithms.md`, `priority_queue.md`, `advanced_features.md` and `migrating_to_4.md` only where they changed, and `examples.md` in full only to line 660. It had no Clang, no older CMake and no Doxygen.

Round 8 removed no test and no planted bug. It removed one assertion that could not fail (Y4) and replaced one that compared two containers (Y3). It added 2 tests in `utests`, `ConstAccessTest.AConstTreeGivesTheParentOfAVertex` and `AConstVertexGivesItsNeighbours`; 1 in `allocation_tests`, `AllocationFailureTest.ACostIsKeptWhenAnAttributeOfItsNameRunsOutOfMemory`; and one check to `tests/package`. It added 3 planted bugs, `w85` to `w87`.

### Round 9

A fresh reviewer read the commit `59ddab4` in a snapshot worktree. Its brief pointed at what rounds 7 and 8 had not read: the diff `72d774a..59ddab4`, eight test files and the tests of `SearchBudget`, every entry of `tests/mutation/mutation_check.py`, the guides and ADRs read only in part, the CI workflow against `docs/design/testing.md`, and the six samples. It built in a scratch copy and planted 29 bugs of its own, one at a time. It found no wrong result, undefined behaviour, leak, race or broken exception guarantee in the library. The agent checked each finding against the code before acting on it.

| Id | Finding | Site | The reviewer's evidence | State |
|---|---|---|---|---|
| Z1 | Two samples return a hash of a string as the vertex id, which the guide calls wrong since round 8. | `sample/tuple_cost_demo.cpp`, `sample/lexicographic_cost_demo.cpp` | `grep std::hash sample` | confirmed. Both keep an id in the state now. `git grep std::hash -- sample tests/devel_test README.md docs` finds none left |
| Z2 | The header and the migration guide say without a condition that a search throws for a reversed comparator. A search whose start or goal is not in the graph returns first. | `include/graph/search/dijkstra.hpp`, `docs/guides/migrating_to_4.md` | ten calls | confirmed. The docs are corrected and not the code: [ADR 0017](docs/adr/0017-release-4-takes-the-recommended-answer-to-each-interface-question.md) decided the check "at its start", and an empty result is right for a search that cannot start. `ReversedComparatorTest.ASearchThatCannotStartReturnsItsEmptyResult` holds it |
| Z3 | The migration guide says `graph/graph.hpp` no longer includes `<limits>`. It passes it on through `impl/cost_checks.hpp`. | `docs/guides/migrating_to_4.md` | a program that compiles | confirmed; the row is removed. Finding W2 of round 6 said the same and is wrong in that part |
| Z4 | ADR 0003 and planted bug `s2` say no doc promises the order among equal priorities. A guide promised it and a header comment states it. | `docs/guides/advanced_features.md`, `include/graph/search/search_algorithm.hpp` | the four sentences | confirmed. The guide no longer promises the order; the header comment says the order is not part of the interface |
| Z5 | ADR 0001 names a test file that no longer holds the comparison with the reference. ADR 0009 names planted bugs `x1` to `x7`, whose ids now name other bugs, and lists `BfsStrategy` and `DfsStrategy`. | `docs/adr/0001-...md`, `docs/adr/0009-...md` | `--list`; `grep` | confirmed. ADR 0001 names `search_reference_test.cpp`; the Status line of ADR 0009 and the Supersedes line of ADR 0016 say what 4.0.0 removed |
| Z6 | The README calls `api.md` complete; it has no section for `Tree`. | `README.md`, `docs/design/api.md` | `grep` of the headings | confirmed. `api.md` has a section for `Tree` with a program whose output the docs check compares. The README, the quick start and the docs index name what the page covers and no longer call it complete: it has no section for `DynamicPriorityQueue`, which `docs/design/priority_queue.md` covers |
| Z7 | A sample announces the cost of its path and computes nothing; two samples name a file that does not exist. | `sample/` | read | confirmed; the sample sums the edge costs and prints `(1, 100, 5)` |
| Z8 | No g++ job of CI runs the tests of the default, optimized build, though `testing.md` says CI runs all four builds. | `.github/workflows/ci.yml` | read | confirmed. The `build` job now configures with `BUILD_TESTING` and runs `ctest` |
| Z9 | The test of the clock period passes with a period of 2. | `tests/unit_test/traversal_search_test.cpp` | plant | confirmed by reading; the test asks every count from 2 to 201, and planted bug `w88` (a period of 50) is killed |
| Z10 | No test makes an edge to a vertex the graph does not hold, which `ValidateStructure()` checks. | `tests/unit_test/enhanced_error_handling_test.cpp` | plant | confirmed; two cases added, with and without an id the graph holds, and planted bugs `w89` and `w90` are killed |
| Z11 | `SearchContextClearAndReset` never calls `Reset()`. | `tests/unit_test/simple_attributes_test.cpp` | read | confirmed; the test calls it and checks that the attributes are gone and the entries stay |
| Z12 | Four planted bugs are described as something other than what they plant: `l10`, `w59`, `w57`, `c3`. A section comment heads the wrong entries. | `tests/mutation/mutation_check.py` | read | confirmed. `l10` now plants a timeout the budget ignores and is killed by 7 tests; the other three keep their replacement and say what it does |
| Z13 | Suspected: the mutation job of CI may not finish in its 180 minutes. | `.github/workflows/ci.yml` | a rate measured on the reviewer's copy | confirmed from CI's record: the job took 89 minutes for 123 planted bugs on `91c04df`, which is about 179 minutes for 247. The script takes `--shard K/N` and the job runs as four shards. The job runs on `main` only, so CI has not run the new form |
| Z14 | Suspected: the memory pool sketch does not compile. | `docs/guides/advanced_features.md` | read | confirmed by compiling it; the section is removed, since the library takes no allocator |
| Z15 | Suspected: the time-expanded route sketch searches to a goal no layer of its graph holds. | `docs/guides/examples.md` | read | confirmed by reading; it searches to the destination in every layer with `AStar::SearchMultiGoal` |
| Z16 | Suspected: the compiler floors of the README are not checked. | `README.md:118` | none | recorded in `TODO.md` for the owner: the line is the owner's statement of what the library supports |

The reviewer read the migration guide row by row and probed more than 30 rows, among them the limit of zero for the four algorithms, the 25 entry points with a null graph and the heuristic call count of `AStar::SearchMultiGoal`; only Z2 and Z3 came of it. It did not read `include/graph/exceptions.hpp` in full, the option texts of Q6 to Q24 in ADR 0017, `docs/design/architecture.md`, `docs/design/thread_safety.md` or `docs/guides/performance.md`, and ran no Clang, TSan or Doxygen check.

Round 9 removed no test and no planted bug. It added 1 test, `ReversedComparatorTest.ASearchThatCannotStartReturnsItsEmptyResult`, extended 3, and added planted bugs `w88` to `w90`: 247 planted bugs, none stale. It is not a clean round: Z1 to Z15 are defects, none of them in the library's code.

### Round 10

A fresh reviewer read the commit `6b21393` in a snapshot worktree. Its brief pointed at round 9's own changes, the docs and the header no round had read in full (`include/graph/exceptions.hpp`, `docs/design/architecture.md`, `docs/design/thread_safety.md`, `docs/guides/performance.md`, the quick start, both tutorials, the Doxygen main page, the docs index, the option texts of ADR 0017), the attribute functions, the copy and move operations of `Graph` and `Tree`, integer costs at their limits, the queue with its map store, and test files not yet read line by line. It ran 160,000 random small graphs over six integer cost types against a wide Bellman-Ford, 3,000 rounds of the queue against a model, and a comparison of the four searches on a grid built three ways; none gave a wrong result. The agent checked each finding against the code before acting on it.

| Id | Finding | Site | The reviewer's evidence | State |
|---|---|---|---|---|
| A1 | `IncrementContextCounter()` reads a value that is not an `int64_t` as no counter and replaces it with 1, and overflows at the largest `int64_t`. | `include/graph/search/search_context.hpp` | a probe under UBSan | confirmed: two tests failed. The function throws `std::bad_cast` and `std::overflow_error` and leaves the attribute as it was. No search calls it; Q10 of ADR 0017 keeps it for a caller's algorithm. Planted bugs `w91`, `w92` |
| A2 | Five public functions can be emptied or made to return a wrong value with every test passing: `SearchContext::Reserve()`, `Graph::reserve()`, `SearchContext::ResetNodesExpanded()`, `Graph::GetVertexSafe()` for a vertex that exists, `AttributeMap::IsEmpty()`. The comment of `ResetNodesExpanded()` says a search calls it. | `include/graph/` | five plants together; 653 of 653 tests passed | confirmed by reading each. Tests added; planted bugs `w93` to `w99` plant each alone and are killed. The comment says what calls the function: nothing in the library |
| A3 | `DeterminismTest.HashIndependence` cannot fail for the reason its name gives: one graph object, a chain with one path. | `tests/unit_test/determinism_test.cpp` | read; the reviewer's own probe on a grid built three ways found the library sound | confirmed. `HashOrderTest.ASearchDoesNotFollowTheOrderOfTheVertexTable` replaces it; planted bug `w101` (ties ordered by address) is killed by it alone |
| A4 | The benchmark script prints optimization targets and percentages that its report does not hold and no measurement supports, with emoji, and a build hint under which its own target does not exist. | `scripts/run_unified_benchmarks.sh` | read; `make test_unified_benchmarks` in a build without tests | confirmed; corrected. The report labelled the memory at its end as the peak, which the agent found beside it. The script was not run end to end: the machine was under load |
| A5 | A line round 9 added to a test sets a context attribute and never reads it. | `tests/unit_test/simple_attributes_test.cpp` | read | confirmed; the test reads it |
| A6 | "The copy shares nothing with the original" is untrue for a state that is a pointer or a `std::shared_ptr`. | `docs/design/architecture.md` | a probe | confirmed; the sentence says how a state is copied |
| A7 | The graph of the Doxygen main page has edges cheaper than the straight-line distance, so the A\* heuristic the page gives overestimates on it. | `docs/doxygen/mainpage.md` | Dijkstra returns cost 4, A\* cost 5 | confirmed; the costs are now 5, 5 and 11, and both searches return the path of cost 10 (the agent's probe). The agent looked for the class, a page whose own graph makes its own heuristic overestimate, in every page and sample with a square root: none other |
| A8 | ADR 0011 speaks of `BfsStrategy` and `DfsStrategy` in the present. | `docs/adr/0011-...md` | read | confirmed; its Status line and the Supersedes line of ADR 0016 point at the removal |
| A9 | The second tutorial calls the API reference complete. | `docs/getting-started/tutorials/02-pathfinding.md` | `grep` | confirmed; round 9 searched for two phrasings and missed this third |
| A10 | Suspected: the move constructor tests of `Graph` and `Tree` build from a temporary and may never move. | `tests/unit_test/graph_bigfive_test.cpp`, `tree_bigfive_test.cpp` | read | confirmed by reading; both move a named object and check what it is left with |
| A11 | Suspected: a copy assignment of `SearchVertexInfo` copies the fields before the allocation that can fail. | `include/graph/search/search_context.hpp` | read | shown by the agent: `AllocationFailureTest.AVertexInfoIsUnchangedByACopyAssignmentThatRanOutOfMemory` failed. The copy of the attributes comes first. Planted bug `w100` |

The reviewer found every "Thrown by" line of `exceptions.hpp` to match the code, round 9's changes to hold, and the shards of the mutation check to be disjoint and complete. It did not read `dfs.hpp`, the second half of `bfs.hpp`, `impl/default_indexer.hpp` and `impl/debug_checks.hpp` line by line, the prose of ADRs 0001 to 0004, 0006 to 0014, 0016 and 0018, or the test files `thread_safety_test.cpp`, `tree_model_test.cpp`, `search_context_interface_test.cpp`, `priority_queue_test.cpp`, `search_variants_test.cpp`, `production_features_test.cpp` and `parameterized_state_test.cpp`. It ran no TSan or Clang check.

Round 10 removed one test, `DeterminismTest.HashIndependence`, which `HashOrderTest` replaces, and no planted bug. `utests` has 618 tests and `allocation_tests` 20; CTest runs 662. The planted bugs are 258, none stale. It is not a clean round: A1 and A11 are defects of the library, the first undefined behaviour in a public function.

### Round 11

A fresh reviewer read the commit `180689c` in a snapshot worktree. Its brief: round 10's changes, a plant of a wrong return value or an empty body in every public function, the headers no round had read line by line (`dfs.hpp`, the second half of `bfs.hpp`, `impl/default_indexer.hpp`, `impl/debug_checks.hpp`), five test files, and the prose of the ADRs. The agent checked each finding against the code.

| Id | Finding | Site | The reviewer's evidence | State |
|---|---|---|---|---|
| B1 | A `DFS` search with a timeout checks the clock only before an expansion. On its way back from a branch it passes over any number of edges and never looks. With a timeout of 1 ms over 3,998,000 edges it took 52 ms and reported that the goal cannot be reached. | `include/graph/search/dfs.hpp`, `Run` | a probe, with `BFS` and `Dijkstra` beside it | confirmed by reading, and by a test that failed: `DfsTimeoutTest.TheTimeoutIsAskedAtTheEdgesTheSearchPassesOver`. `SearchBudget` answers a second question and `DFS` asks it at each edge it passes over ([ADR 0020](docs/adr/0020-a-depth-first-search-asks-its-timeout-between-two-expansions.md)). The probe then stopped after 1.0 ms and reported the limit. Planted bugs `w104` to `w108` |
| B2 | "A copy assignment of a `SearchVertexInfo` that runs out of memory changes nothing" holds for the copy of the attributes only. A cost type whose own copy assignment throws leaves the fields before it assigned. | `include/graph/search/search_context.hpp`, `CopyFrom`; `CHANGELOG.md` | a probe with a cost that throws | confirmed by reading. The agent corrected the sentence and left the code: a copy assignment that leaves a valid object and may leave it changed is what the standard containers give, and the stronger promise would ask every cost type for a copy constructor and a move assignment that cannot throw, which the context does not ask today |
| B3 | 43 of 219 plants passed every test, each in a build of its own. | 41 public functions of `graph.hpp`, `vertex.hpp`, `edge.hpp`, `tree.hpp`, `exceptions.hpp`, `search_context.hpp`, `dijkstra.hpp`, `astar.hpp`, `search_algorithm.hpp` and `dynamic_priority_queue.hpp` | `plants.log` of the reviewer | confirmed for all 43: each is now a planted bug, `w109` to `w151`, and each is found by a test of `tests/unit_test/small_functions_test.cpp` or by one of two new allocation tests. No new test failed on the unchanged library. The reviewer took two plants in `IsValidTree()` for equivalent; they are not: a parent list changed by hand shows both |
| B4 | Seven tests cannot fail for the reason their names give, or assert less than they name. | `tests/unit_test/thread_safety_test.cpp`, `tests/unit_test/parameterized_state_test.cpp` | read | confirmed by reading. Five are strengthened. `NoDeadlockInBasicOperations`, `PerformanceUnderHighContention` and the unused result of `DetectDataRace` are in the `TODO.md` item on the concurrency tests |
| B5 | ADR 0008 and ADR 0014 state behaviour that ADR 0017 changed: a cost set with another type is kept as an attribute, and a search whose timeout has passed stops with no expansion. | `docs/adr/0008-...md`, `docs/adr/0014-...md` | a probe, and read | confirmed. The Status lines of both and the Supersedes line of ADR 0017 point at the change. The count of tests ADR 0008 gives for a test file is a figure of its date and stays |
| B6 | `SearchMultiGoal` of `BFS` and `DFS` throws for an integer cost whose sum leaves its range, and its `@throws` names only the null graph. A section comment names DFS counters. | `include/graph/search/bfs.hpp`, `dfs.hpp`, `search_context.hpp` | a probe | confirmed; both corrected |

Two things the agent found while it wrote the tests for B3:

- `ReconstructPath()` gives an empty path when the graph has lost a vertex of the path since the search, and the form with a cost throws when it has lost an edge. The comment now says the first; `TODO.md` has the question whether both should throw, which waits for the owner.
- Planted bug `l7` named a line that B1's fix wrote a second time. The check for stale planted bugs reported it, and `l7` now names its place.

The reviewer found round 10's two fixes and its planted bugs `w91` to `w101` to hold, the results of `BFS` and `DFS` to match its own references in 3,271,152 checks under ASan and UBSan, and no untrue statement about present code in ADRs 0001 to 0004, 0006, 0007, 0009 to 0013, 0016 and 0018 beyond what their Status lines cover. It did not run `scripts/run_unified_benchmarks.sh`, read `astar.hpp` past line 330 only by `grep`, read ADR lines cut at about 1,500 characters and `docs/LESSONS.md` by its headings, and decided about 35 functions by reading their tests without a plant.

Round 11 removed no test and no planted bug. `utests` has 657 tests and `allocation_tests` 22; CTest runs 703. The planted bugs are 308, none stale. It is not a clean round: B1 is a defect of the library, a timeout that a search did not keep.

### Round 12

A fresh reviewer read the commit `7e67356` in a snapshot worktree. Its brief: the changes since `180689c`, `astar.hpp` from line 330, `docs/LESSONS.md`, the long ADRs, the eleven planted bugs found only by a crash or a hang, the release documents against the code, and the samples. The agent checked each finding against the code.

The reviewer found no wrong result and no undefined behaviour in the library. Its probes of the release documents ran 105 checks of `CHANGELOG.md`, the migration guide and the README against the code, and none failed.

| Id | Finding | Site | The reviewer's evidence | State |
|---|---|---|---|---|
| C1 | `QueriesOfADeepTreeDoNotOverflowTheCallStack` passes with the recursive height query planted (`t15`) in the default build: at `-O3` the recursion fits the 8 MiB stack for 300,000 levels. | `tests/unit_test/tree_model_test.cpp` | a run of `t15` without the cycle test, and a probe at two optimization levels | confirmed. The test runs its queries on a thread with a call stack of 1 MiB. With `t15` planted in a copy of the headers it then ends in a segmentation fault at `-O3` and at `-O0`; it passes unchanged, and under ASan and TSan |
| C2 | The `TODO.md` item on the eleven planted bugs is wrong in four places: `g4` is read as a wrong result by six tests, three of the others do not crash through a read, `t10` is not fully defined, and `h8` and `w77` read the wrong result and then crash in the same test. | `TODO.md`; `tests/unit_test/priority_queue_test.cpp`, `graph_interface_test.cpp`, `tree_model_test.cpp` | a harness that reruns the tests without the one that ended the run | confirmed by reading the three tests. Each asserts before the statement that depends on the assertion; a new test reads a wrong `Contains()` inside the queue's arrays; `traversal::RequireGraph()` is tested directly. The item is rewritten for the four planted bugs that are left |
| C3 | The migration guide omits three behaviour changes the changelog lists: the library no longer sets the build type, `BUILD_TESTING` or CPack of a project that adds it; a strategy's own stop condition gives the path to the vertex it accepted; a `DFS` search with a timeout can report the limit. | `docs/guides/migrating_to_4.md` | a consumer project configured against 3.7.0 and against the snapshot | confirmed by `grep`; the section and three rows are added, with rows for `GetGCost<T>(id)` and `value_type` |
| C4 | A lesson names a `TODO.md` item that is gone. | `docs/LESSONS.md` | `grep` | confirmed; the sentence is removed |
| C5 | The bound of the `DFS` timeout leaves out the steps back to the parent, which read no clock: a chain of 2,000,000 vertices ran 25.6 ms past a timeout that had passed. | `include/graph/search/dfs.hpp`; ADR 0020 | a probe | confirmed by reading and by a test that failed. `DFS` asks at each step back except the last, which ends the search. ADR 0020, not yet pushed, is renamed and states both steps |
| C6 | The timeout does not count the reset of a reused context: 9.67 ms after a search that expanded 1,000,000 vertices. | `include/graph/search/search_context.hpp`, `docs/design/api.md` | a probe | confirmed by reading: every entry point resets before it makes its budget, which ADR 0014 decided. The comment of `SearchLimits` and the API reference now say so |
| C7 | The two new allocation tests pass with a default capacity twice as large. | `tests/unit_test/search_allocation_test.cpp` | two plants | confirmed; both tests now hold the capacity from both sides, and the plants are planted bugs `w155` and `w156` |
| C8 | Samples: an unused variable and a count of touched vertices printed as "searched"; an unused cost type; a claim that no comparison operator needs writing beside six of them; edge members read where the accessors are the interface to prefer; two unused functions. | `sample/` | built and run | confirmed by reading; corrected. The six samples build and exit 0 |
| C9 | Suspected: `DfsTimeoutTest` fails on a machine that stalls 20 ms before the search first reads the clock. | `tests/unit_test/traversal_search_test.cpp` | read | confirmed by reading. The search is run again when the wait did not happen, three times at most |
| C10 | Suspected: the message of a refused edge cost names Dijkstra and A* also when a strategy of the caller's refused it. | `include/graph/search/search_algorithm.hpp` | read | confirmed by reading; the message says that the strategy does not accept the cost, and then what Dijkstra and A* accept |

The reviewer did not build the tests with a sanitizer or in Debug, did not run `tests/mutation/mutation_check.py` itself because the snapshot had no GoogleTest, and did not read `docs/design/` and the guides beyond the lines its findings cite.

Round 12 removed no test and no planted bug. It is not a clean round: it found no defect in what the library returns, and it found C5, a timeout bound the code did not keep, with seven defects of tests, docs and samples.

### Checks at `521e1a9`, and the planted bug they removed

The five checks ran on 2026-12-28 at the commit `521e1a9`, which holds the 24 answers and the four items of `TODO.md`, while rounds 7 and 8 were reviewed:

| Check | Result |
|---|---|
| Coverage build, `make test` | 647 of 647 tests passed; no warning from a library header |
| ASan and UBSan, Debug | `utests` 607 passed, `allocation_tests` 16 passed |
| TSan, Debug | `utests` 607 passed |
| Docs check | 22 blocks compiled, 4 outputs compared, 0 failures; 140 fragments not compiled |
| Mutation check, 6 jobs | 237 of 239 planted bugs killed; none stale. `s2` survived, as the check expects. `a10` survived |

`a10` stored the f cost of the start of an A* search through `SetFCost(Transition{} + h_cost)`. Until Q11 the setter deduced its type from the argument, so for a cost type narrower than `int` the cost went to another store. Q11 made the setter take the cost type of the context, so the argument is converted and the replacement changes nothing: the bug can no longer be planted. The commit of Q11 ran only the planted bugs it named, and this full run found the leftover. `a10` is removed with the interface it covered, the setter that deduced its type. `a9`, its sibling for a successor, is still detected, because its replacement also leaves out the sum that stops at the largest value; its description now says that.

The run took 87 minutes while two reviewers used the same machine, so it is not a measure of the check's run time.

### Checks at `180689c`, and the planted bug they replaced

The five checks ran on 2026-12-28 at the commit `180689c`, which holds the changes of rounds 7 to 10:

| Check | Result |
|---|---|
| Coverage build, `make test` | 662 of 662 tests passed |
| ASan and UBSan, Debug | `utests` 618 passed, `allocation_tests` 20 passed |
| TSan, Debug | `utests` 618 passed |
| Docs check | 24 blocks compiled, 5 outputs compared, 0 failures; 142 fragments not compiled |
| Mutation check, 6 jobs | 256 of 258 planted bugs killed; none stale. `s2` survived, as the check expects. `t12` survived |

The commit was not pushed, because of `t12`.

`t12` removed the test for an empty list of parents in `Tree::ParentVertexPtr()`, so the function read the first element of an empty `std::list`. That read is undefined. With libstdc++ it gives a null pointer. Until the commit `898f0b2` the function looked up the id of that vertex, so the planted bug crashed and counted as found. Since `898f0b2` the function returns the pointer, and a null pointer is the right answer for a vertex without a parent: the planted bug changed nothing a test could see. A probe of the changed headers at `-O0` and `-O3` gave the right answer three times out of three. The library was right throughout; the planted bug measured nothing. The two full runs after `898f0b2` were stopped before they reached it.

`t12` now gives the top of a detached branch as its own parent, which six tests notice. Eleven planted bugs of the run were found only by a crash or a hang; `TODO.md` has the item to check them. `docs/LESSONS.md` has the lesson.

The mutation stage took 107 minutes while a reviewer used the same machine.

### Checks at `f5d2480`

The five checks ran on 2026-12-28 at the commit `f5d2480`, which holds the changes of rounds 11 and 12 and the version labels of 4.0.0:

| Check | Result |
|---|---|
| Coverage build, `make test` | 707 of 707 tests passed |
| ASan and UBSan, Debug | `utests` 661 passed, `allocation_tests` 22 passed |
| TSan, Debug | `utests` 661 passed |
| Docs check | 24 blocks compiled, 5 outputs compared, 0 failures; 142 fragments not compiled |
| Mutation check, 6 jobs | 312 of 313 planted bugs killed; none stale. `s2` survived, as the check expects. The run took 118 minutes |

A run at `7e67356` was stopped after 123 of its 308 planted bugs, none of which survived but `s2`, because round 12's changes had replaced that commit.

The commits after `f5d2480` change a comment of `traversal_support.hpp`, this file and one sentence of `docs/design/testing.md`. For them the unit tests, the docs check and the list of planted bugs ran again, not the sanitizers or the mutation check.

Not run on this machine: Clang, which CI builds with; `scripts/run_unified_benchmarks.sh`; the `build` job of CI and the four `mutation` jobs, which CI runs on `main` only. No time was measured for the refusal of an infinite edge cost or for the timeout question of `DFS`.

### State at the end of the twelve rounds

The terms allowed six rounds after the first six. All are used, and no round was clean, so the condition "two rounds in a row find no defect" is not met. What each of the last three rounds found in the library itself, as opposed to its tests, docs and samples:

| Round | In what the library returns or does |
|---|---|
| 10 | A1: `IncrementContextCounter()` replaced a value of another type and overflowed at the largest `int64_t`. A11: a copy assignment of `SearchVertexInfo` that ran out of memory left the target half assigned |
| 11 | B1: a `DFS` search ran past its timeout on its way back from a branch |
| 12 | C5: the same bound still left out the steps back to the parent |

The agent put that state to the owner as four questions. [ADR 0021](docs/adr/0021-the-release-of-4-takes-the-recommended-answer-to-four-questions.md) holds them and the owner's answers of 2026-12-28. "Third phase", below, holds the work they ask for.

### The check of the release questions

[ADR 0021](docs/adr/0021-the-release-of-4-takes-the-recommended-answer-to-four-questions.md) put four questions to the owner, in a design note at the time. Before the owner saw it, one agent read the note alone as the owner would, and one checked it against the code and the records with probes of its own. The agent ran each probe again. What the second check found, beyond wording:

| Id | Finding | State |
|---|---|---|
| D1 | `BFS`, `Dijkstra` and `AStar` read the clock once in 100 expansions, and an expansion looks at every edge of its vertex: 30 ms past a timeout of 1 ms on a graph of 100 vertices with 30,000 edges each. ADR 0020 rejected counting their edges "for no defect shown". | confirmed by the probe. The docs' bound holds and now says that it grows with the edges of a vertex. ADR 0020 carries a retraction. The change is Q28, not implemented |
| D2 | To throw at each relaxation whose floating-point sum reaches `infinity()` also throws where the search returns the right path today. | confirmed by the probe. Q15 of ADR 0017 accepted the same for integer costs; Q26 cites it |
| D3 | The form of `ReconstructPath()` without a cost reads no edge: it returns the old path after an edge is removed. No option made an empty path mean only "not reached". | confirmed by the probe; Q27 holds the table and recommends a stated precondition |
| D4 | No `SearchMultiGoal` takes limits. | confirmed by reading; an item of `TODO.md` |

## Third phase

On 2026-12-28 the owner answered the four questions of [ADR 0021](docs/adr/0021-the-release-of-4-takes-the-recommended-answer-to-four-questions.md) with the agent's recommendation for each. The terms of this phase are the answer to Q25:

- First the answers to Q26, Q27 and Q28 are implemented, each as one commit, with a test that fails before a change of the code.
- Then review rounds run, from 13 on, as the rounds before: a fresh reviewer, each finding checked against the code, a failing test before a fix, the five checks before a push. The answer to Q25 allowed three. On 2026-12-28 the owner lifted that limit: the rounds go on until the condition below is met.
- A round is clean when it finds no defect in what the library does and no untrue statement in a header or a published doc. A gap in a test and an untidy sample are fixed, and do not make a round unclean.
- The phase ends when two rounds in a row are clean. The agent then reports, and the owner decides on the release. The agent also stops and reports when a finding needs a decision that no record holds and the work cannot go on without it.
- An API break that no record decides is not implemented. It gets an ADR with `Status: Proposed`.
- No pull request, merge, tag or release without the owner's word.

Progress of the third phase:

| Step | State |
|---|---|
| Q27, the precondition of `ReconstructPath()` | done: the two comments and the API reference state it. No code changed |
| Q26, a floating-point path cost that reaches `infinity()` | done: `FloatingPathCostRangeTest` failed before the change. Its time was measured, see ADR 0021 |
| Q28, the edges counted in `BFS`, `Dijkstra` and `AStar` | done: four tests failed before the change. [ADR 0022](docs/adr/0022-every-search-reads-the-clock-by-its-edges-as-well-as-by-its-expansions.md) holds the measurement: 1 to 2% for `Dijkstra` and `AStar` with a timeout, nothing without limits |
| Review rounds, from 13 on | rounds 13 to 18 are not clean, see below. Rounds 15, 16 and 17 found no defect in what the library does; round 18 found one, in a state type that overloads `operator&`. Each found untrue statements. Round 19 follows the fixes of round 18 |
| Q29, a heuristic value that is NaN, negative or infinite | waits for the owner: [ADR 0023](docs/adr/0023-a-heuristic-value-that-is-nan-negative-or-infinite-gets-one-rule-in-every-build.md), `Status: Proposed`. The rounds go on meanwhile |

### Round 13

A fresh reviewer read the commit `cd8e67c` in a snapshot worktree. Its brief: the library changes since `7e67356` (the steps back of `DFS`, the floating-point path cost, the count of edges), every statement about them in headers and docs, the design notes and guides no round had read whole, and the new tests. The agent ran the reviewer's probes again and checked each finding against the code.

Classes: L is a defect in what the library does, D an untrue statement in a header or a published doc, T a gap or a weakness of a test, S a sample.

| Id | Class | Finding | Site | Evidence | State |
|---|---|---|---|---|---|
| E1 | L | The range check of a path cost compared with the largest value of the type and not with `CostTraits<T>::infinity()`. With a `CostTraits` specialised for an arithmetic type, a path whose cost reached the chosen value was reported as no path. | `include/graph/impl/cost_checks.hpp`, `include/graph/search/search_strategy.hpp` | the reviewer's probe, run again: `float` with 1000 as `infinity()`, edges 600 and 600, gave no path and no exception | confirmed. `ChosenInfinityTest` failed before the fix. The check takes `infinity()`; planted bugs `w165`, `w166`, `w170` |
| E2 | L | Where the compiler evaluates a sum in a wider format than the cost type (x87), a sum that rounds to the largest value passed the check and was stored as that value: no path, and no exception. | `cost_checks.hpp` | the probe built with `-mfpmath=387`, run again | confirmed. `x87_tests`, a new test program, failed before the fix. The sum is tested as it is stored. The first form of the test passed with the fix removed, because a strict `-std=c++17` makes GCC round at an assignment; the program is built with `-fexcess-precision=fast`. Planted bug `w171` |
| E3 | L | The floating-point check formed the sum that overflows, which raises the overflow of the floating-point environment: a program that traps it was stopped by the signal where the docs promise `InvalidArgumentError`. | `cost_checks.hpp` | the probe with `feenableexcept(FE_OVERFLOW)`, run again: exit 136 | confirmed. `FloatingPathCostRangeTest.TheRefusedSumIsNotFormed` failed before the fix. The check first compares the smaller cost with the largest value less the larger one, which is exact where it decides. Planted bugs `w167` to `w169` |
| E4 | D | ADR 0022 said a search without limits asks neither question of the budget. `BFS::SearchWithResult` and `DFS::SearchWithResult` made a budget, read the clock once and counted every step. | `include/graph/search/bfs.hpp`, `dfs.hpp` | the reviewer's probe that counts the readings of the clock, run again | confirmed. Both run the loop on `NoBudget` when no limit is set, as `SearchAlgorithm` does. The probe counts 0 readings after the change. No gating test sees the difference: the result of the search is the same |
| E5 | D | "A timeout of 0 has passed without a look at the clock" was untrue of `TimedOutBetweenExpansions()`. | `include/graph/search/traversal_support.hpp` | a probe | confirmed by reading; the sentence names `Exhausted()` |
| E6 | D | `docs/design/testing.md` did not describe the timeout tests, and its rule "no wall-clock assertion" did not fit them. | `docs/design/testing.md` | read | confirmed; the note describes them, and the rule says what it forbids: an asserted duration |
| E7 | D | The strategy table of the architecture note left out `AcceptsEdgeCost`. | `docs/design/architecture.md` | read | confirmed; the row is added |
| E8 | D | The file comment of `cost_checks.hpp` named a check of integer sums only. | `cost_checks.hpp` | read | confirmed; rewritten |
| E9 | T | No test held a sum that rounds to the largest value. | `tests/unit_test/search_precondition_test.cpp` | read | confirmed; `ASumThatRoundsToTheLargestValueThrows` |
| E10 | T | No test stopped a search among the edges of its start. The tests of a stop at an edge passed on a search that finished the edges of the vertex first. | `tests/unit_test/traversal_search_test.cpp` | read, and a probe that found the behaviour sound | confirmed; `TimeoutAtTheStartTest` counts the vertices that have a parent. Planted bugs `w172`, `w173` |
| E11 | T | Weak points of the new tests: the count of costs a context constructs for a vertex decides where `WaitingCost` waits; `ASSERT_EQ(half + half, largest)` need not hold for a `long double` made of two doubles; the test of a deep tree needs POSIX threads. | the three test files | read | recorded in `TODO.md`; none fails on the platforms CI builds |
| E12 | S | The tutorial's Manhattan heuristic overestimates for a goal the page does not search for. Two snippets called `Reset()` before a search, which resets its context itself. | `docs/getting-started/tutorials/02-pathfinding.md`, `docs/design/thread_safety.md`, `docs/guides/performance.md` | read; the agent computed the heuristic for each edge and both goals | confirmed; the tutorial says for which goal the heuristic is consistent, and the snippets leave the call out |

The measurement of ADR 0022 was repeated on an idle machine, because the reviewer could not confirm it under load. It shows 1 to 2% for `Dijkstra` and `AStar` with a timeout, where the first measurement showed nothing; the ADR holds the new figures. The rewritten check of E1 to E3 shows no difference in `search_bench`.

The reviewer found sound, with probes: the deadlines of all four searches on two graphs with many edges, a limit of zero, the readings of the clock by a counting clock, 43,644 comparisons with its own references on 300 random graphs, and the floating-point boundaries under the sanitizers. It did not build the GoogleTest suite, and did not read `docs/guides/examples.md`, `docs/index.md`, the Doxygen main page, `api.md` and `search_algorithms.md` outside the limits and cost sections, or `tree_impl.hpp`, `graph_impl.hpp` and `attributes.hpp`.

Round 13 removed no test and no planted bug. It is not a clean round: E1 to E3 are defects in what the library does, and E4 to E8 untrue statements.

### Round 14

A fresh reviewer read the commit `a43664b` in a snapshot worktree. Its brief: the fixes of round 13, attacked by brute force against an exact reference; the other arithmetic the library does on costs; the files and docs round 13 did not read; every statement the round 13 commits changed; the new tests. The agent checked each finding against the code. The full check run on `a43664b` failed in its coverage, ASan and TSan stages on F1, which the reviewer found as well.

| Id | Class | Finding | Site | Evidence | State |
|---|---|---|---|---|---|
| F1 | T | The test of round 13 specialised `CostTraits<short>`, and another file of `utests` uses `short` costs with the primary template. The program broke the one-definition rule: unoptimised, one of the two tests failed, which one by the order of the link. | `tests/unit_test/search_precondition_test.cpp`, `tests/unit_test/search_variants_test.cpp` | the reviewer built `utests` at `-O0` in both link orders; the agent's coverage, ASan and TSan builds failed `SearchVariantsTest.CostTypesNarrowerThanInt` | confirmed. The test uses `char32_t`, which is never another name of a type a test uses as a cost. A Debug build of `utests` passes. The comment of `CostTraits` says where a specialization must be declared. The agent's search for `short` had been cut by `head`, see `docs/LESSONS.md` |
| F2 | L | A build without `NDEBUG` stops the program at a heuristic value that is negative or infinite. Both satisfy the documented requirement, and a build with `NDEBUG` returns the shortest path with them. The header and the search guide said the heuristic is not checked; the features guide said a debug build checks it. | `include/graph/impl/debug_checks.hpp`, `include/graph/search/astar.hpp` | the reviewer's probe; the agent's probe over 384 random graphs, which also found that a NaN value gives a wrong path in a release build on 78 of them, with no exception | confirmed, and not decided by any record: it is Q29 of [ADR 0023](docs/adr/0023-a-heuristic-value-that-is-nan-negative-or-infinite-gets-one-rule-in-every-build.md), `Status: Proposed`. The code is unchanged. The three statements now agree with it |
| F3 | L | `AStar` formed the sum of a floating-point path cost and a heuristic value where it overflows. The result was the IEEE infinity and the overflow of the floating-point environment was raised, which the guide said a search does not do. The library's own docs give a dead end the largest value as its estimate. | `include/graph/impl/cost_checks.hpp`, `SaturatingSum()` | the reviewer's probe | confirmed. `FloatingPathCostRangeTest.TheSumOfAPathCostAndAnEstimateStopsAtTheLargestValue` failed before the fix. The sum stops at the largest finite value, as for an integer type, and is not formed past it. Planted bug `w174`; `w167` to `w169` follow the code |
| F4 | T | `x87_tests` passed with the fix removed in an unoptimised build: GCC then stores every value, which rounds it. Only the mutation check, which builds optimised, saw the planted bug. | `tests/CMakeLists.txt` | the reviewer's builds at four levels | confirmed by a Debug build with the planted bug: it passed, and with `-O2` among the program's own options 2 of its 4 tests fail |
| F5 | D | "The same entry points" was untrue: only `Dijkstra` has `SearchAll`, and only `BFS` and `DFS` have `TraverseAll` and `IsReachable`. | `README.md`, `docs/design/search_algorithms.md` | read; the agent listed the static functions of the four headers | confirmed; both name the four entry points every class has |
| F6 | D | The file comment of `cost_checks.hpp` said every check but one takes an arithmetic type. | `include/graph/impl/cost_checks.hpp` | read | confirmed; rewritten |
| F7 | D | The examples page said its sketches leave out the `CostTraits` specialization; the first has one. | `docs/guides/examples.md` | read | confirmed; corrected |

The reviewer found sound, with probes: `SumReaches()` for `float` on 63.9 million pairs against an exact reference, in four rounding modes and under x87; the integer sums, exhaustive for 8-bit types; every entry point of `Dijkstra` and `AStar` with twelve cost types and five values of `infinity()`; `BFS` and `DFS` without limits against limits that never bind; the overrun figures of ADR 0022. It read `graph_impl.hpp`, `tree_impl.hpp`, `attributes.hpp`, `api.md` and `search_algorithms.md` whole and found no defect in them. It did not read `architecture.md`, `thread_safety.md`, `priority_queue.md`, the tutorials, `quick_start.md`, `performance.md` and the rest of the two guides, nor `search_context.hpp`, `dynamic_priority_queue.hpp`, `default_indexer.hpp`, the vertex and edge headers and the samples whole. It did not run Clang or TSan.

Round 14 removed no test and no planted bug. It is not a clean round: F3 is a defect in what the library does, F2 is one that waits for the owner, and F5 to F7 are untrue statements.

### Round 15

A fresh reviewer read the commit `d36aebe` in a snapshot worktree. Its brief: the fixes of round 14; a broad sample of the statements "X throws, returns or leaves Y" in the docs, each run in a probe; the headers, samples and docs that rounds 13 and 14 did not read whole; thread safety as documented, under TSan; the facts of ADR 0023. The agent checked each finding against the code and ran the reviewer's probes for G1 to G3 itself.

| Id | Class | Finding | Site | Evidence | State |
|---|---|---|---|---|---|
| G1 | D | ADR 0023 said a negative or infinite heuristic value "breaks no requirement and gives a right path". A large negative value and negative infinity give a wrong path: a path cost added to such a value does not change it, and the open list loses its order. The agent's recommendation rested on the claim. | `docs/adr/0023` | the reviewer's probe, run again by the agent: -1e17, -1e300 and negative infinity give a wrong result on 47, 68 and 68 of 384 graphs | confirmed. The ADR gives the measured table, and the agent's recommendation moves from A to B, with the reason and the retraction in the ADR |
| G2 | D | The debug assertion does not see every heuristic value in `AStar::SearchMultiGoal`: the estimate is the smallest value over the goals, and a NaN is never the smallest unless it is towards the first goal. Three statements said each value is asserted. | `include/graph/search/astar.hpp`, `docs/design/search_algorithms.md`, `docs/adr/0023` | the reviewer's probe in a debug build, run again by the agent: goals `{B, A}` with NaN towards A give no assertion and the wrong goal; `{A, B}` stops at the assertion | confirmed. The header, the search guide, the features guide and the ADR say what the assertion sees. The behaviour is part of Q29 and is unchanged |
| G3 | D | ADR 0023 called a heuristic of -1 "consistent". It is not where the goal has an edge out that costs less than 1. | `docs/adr/0023` | the reviewer's probe: 185 of its 384 graphs have such an edge; the results were right on all 384 | confirmed; the ADR says when it is consistent and why the result is right all the same |
| G4 | D | Two cost types of the examples page broke the rules the page states: a member combined with `std::min` whose default value is 0, and a weighted score over such a member, which addition does not keep in order. The page calls their routes optimal. | `docs/guides/examples.md`, `TravelCost` and `NetworkCost` | read; the reviewer's hand example a = {1, 1}, b = {2, 10}, c = {0, 1} | confirmed. Every member of the two types now adds up, so the default value is the cost of no edge and the score of a sum is the sum of the scores. The other cost types of the page were checked: `MovementCost` is lexicographic and keeps the order; `SocialConnection` is searched by `BFS` only, which adds no costs |
| G5 | D | "`OpenListSlot()` points at 0 after a search that returned" is untrue of a number that an earlier search, ended by an exception, left on a vertex the later search did not reach. | `docs/design/api.md`, `docs/adr/0012` | the reviewer's probe: 7 entries held a number after two later searches; the later searches' results matched a new context in 1500 cases | confirmed; the reference says it of the vertices the search put in its open list, and ADR 0012 carries a one-line correction |
| G6 | T | No test gives `AStar` a NaN, negative or infinite heuristic value. | `tests/unit_test/` | a search of the tests | confirmed; the tests come with the answer to Q29 and are named in the ADR and in `TODO.md` |
| G7 | S | `SimpleStateIndexer::operator()` was not `const`, so a function of a `const Graph` that needs the id of a state did not compile with it. The sample also had an unused header, unused `main` arguments and members left unset by the default constructor. | `sample/simple_graph_demo.cpp` | the reviewer's probe | confirmed; fixed |
| G8 | S | Four samples relied on headers that other headers happen to include; one had an unused function. | `sample/` | read | confirmed; fixed. All six samples build and run |
| G9 | S | The quest sketch gave the player's state the number 0, which a quest can have. | `docs/guides/examples.md` | read | confirmed; the sketch gives it a number no quest has |

The reviewer found sound, with probes: `AStar` on 3000 random graphs for each of eight cost types, with estimates of dead ends at and next to the largest value, against `Dijkstra`: no wrong path, no floating-point flag, never more expansions; the one-definition rule over every function that two objects of `utests` and `timing_tests` define (0 differences among 3549, and a planted break was caught); the options of `x87_tests` in three build types; 201 statements of `api.md`, `advanced_features.md` and `migrating_to_4.md`, each kept, with and without `NDEBUG`; 26 statements of `architecture.md` and `priority_queue.md`; eight threads on one graph with their own contexts under TSan, and the two documented hazards, which TSan reports; 300 rounds of random graph changes against a model; a context reused after an exception or a limit. It read every header under `include/graph/` whole, and `thread_safety.md`, `performance.md`, `quick_start.md`, the tutorials and `examples.md`. It did not read whole `search_algorithms.md`, `testing.md`, `docs/index.md`, the Doxygen main page, the ADRs but 0012 and 0023, or the test sources. It did not run Clang or a 32-bit build.

Round 15 removed no test and no planted bug, and changed no code of the library but a comment. It is not a clean round: G1 to G5 are untrue statements. It is the first round of the third phase that found no defect in what the library does.

### Round 16

A fresh reviewer read the commit `5743f2e` in a snapshot worktree. Its brief: the diff of round 15; the docs no recent round read whole; the test sources as tests; an attack of its own choosing on `Tree`, on the copy, move and removal functions of `Graph`, on the limits at their boundaries and on each header compiled alone; the facts of ADR 0023. It reported no defect in what the library does and no untrue statement, and eight smaller items. The agent checked each against the code and classed two of them higher than the reviewer did.

| Id | Class | Finding | Site | Evidence | State |
|---|---|---|---|---|---|
| H1 | D | `ThreadSafetyTest.NoDeadlockInBasicOperations` failed when 100 reads took more than 5 seconds, and the rules of the test design say the gating suite asserts no duration. The reviewer reported the test as one that cannot fail for the reason its name gives, class T; the agent read the rule beside it. `TODO.md` already listed the test for the first reason. | `docs/design/testing.md`, Rules; `tests/unit_test/thread_safety_test.cpp` | read | confirmed. The test is now `EightThreadsReadTheVerticesAndEdgesOfOneGraph`: it compares each concurrent read with what the graph holds and asserts no duration. `PerformanceUnderHighContention`, which asserted only its own counter, is now `SixteenThreadsFindTheVerticesTheyAskFor` and compares each vertex found with the one asked for. Both draw from raw `std::mt19937` output, as the rules ask |
| H2 | S | Two heuristics of the examples page were not consistent: the robot arm's summed the joint distances where an edge costs the largest one, and the game's divided by the terrain of the goal. The page states no rule for a heuristic, so no statement was untrue; a reader who copies the sketch gets a path that need not be the cheapest. | `docs/guides/examples.md` | read by the reviewer; the agent checked the two edge costs | confirmed; each heuristic is now the cost of the straight line as the sketch's own edge cost gives it, with the reason in a comment |
| H3 | S | The DFS section gave its space as "O(V) for recursion stack (or explicit stack)". `DFS` does not recurse ([ADR 0004](docs/adr/0004-dfs-runs-on-its-own-stack.md)). The reviewer called it the nearest to an untrue statement; the bound it gives is right. | `docs/design/search_algorithms.md` | read | confirmed; the line names the stack and says the search does not recurse |
| H4 | S | Three sketches called `Reset()` before a search, which resets the context itself. | `docs/guides/examples.md`, `docs/design/search_algorithms.md` | read; the reviewer's probe on a reused context | confirmed; removed |
| H5 | S | "Its open list" followed the sentence on `BFS` and `DFS`. | `docs/design/search_algorithms.md` | read | confirmed; the sentence names `SearchAlgorithm` |
| H6 | S | Three sample files warned under `-Wshadow` and `-Wconversion`. | `sample/` | the reviewer's build | confirmed; all six samples compile with `-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror` |
| H7 | S | The docs homepage used `std::string` without `<string>`, and the Doxygen main page showed a search with limits through `SearchAlgorithm` where `Dijkstra::SearchWithLimits` exists. Both compile. | `docs/index.md`, `docs/doxygen/mainpage.md` | read | confirmed; fixed |
| H8 | S | A helper of a sketch was named `CalculateSmoothnessReplaced`. | `docs/guides/examples.md` | read | confirmed; renamed |

The reviewer found sound, with probes: every entry point of the four algorithms against its own Bellman-Ford, BFS and recursive DFS on graphs of 0 to 8 vertices with self-loops, zero-cost cycles, the extreme ids, absent goals, limits from 0 to past the vertex count and six cost types (1.58 million checks under ASan and UBSan, none failed); every public function of `Tree` against a model with throwing state copies; copy, move, swap, self-assignment and removal of `Graph`, then searches on a reused context; throwing state copies, cost copies and indexers in graph changes and in searches; 13 arithmetic cost types at the top of their range; eight threads under TSan; each of the 18 public headers alone, and two translation units linked, as C++11 with `-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Werror`; about 90 statements of the 4.0.0 changelog and the migration page; the names of 3.7.0 against the migration page; the default build, `cpack` and the package test by hand; 266 links of the docs; the table of ADR 0023 on graphs of its own, every row in the same direction. It read whole `search_algorithms.md`, `testing.md`, `docs/index.md`, the Doxygen main page, `README.md`, the 4.0.0 changelog, the migration page and `tests/support/reference_graph.hpp`. It did not read whole the ADRs but 0002, 0005, 0015, 0019, 0022 and 0023, and about 30 of the 43 unit-test files, which it covered by a scripted scan for a test without an assertion. It had no 32-bit libraries, no Clang and no Doxygen.

Round 16 removed no test and no planted bug. Two tests changed their names and what they assert (H1). It is not a clean round, by H1.

### Round 17

A fresh reviewer read the commit `0377d0c` in a snapshot worktree. Its brief: the diff of round 16; every rule and every "compares with" statement of the test design against every file under `tests/`; the comments of the public headers as statements; the ADRs no recent round read whole; the guides line by line, by probe; an attack of its own on the queue, the context and the indexer. It found no defect in what the library does, and seven untrue statements. The agent checked each against the code and ran the allocation probe of J1 itself.

| Id | Class | Finding | Site | Evidence | State |
|---|---|---|---|---|---|
| J1 | D | The performance guide said a later Dijkstra or A* search on a filled context allocates for its open list and its path "and for nothing else". `SearchMultiGoal` allocates three times more, for its list and its set of goals. | `docs/guides/performance.md` | the reviewer's probe that counts `operator new`, run again by the agent: `Search` 11, `SearchMultiGoal` with one goal 14, for `Dijkstra` and for `AStar` | confirmed; the guide says it of a search for one goal and names what `SearchMultiGoal` adds |
| J2 | D, T | The test design said every public entry point is called in `header_warnings_test.cpp`, which is built with the warnings as errors. Neither that file nor `graph_reference_overload_test.cpp` called `SearchWithResult` or `SearchWithLimits` of the four classes, `SearchMultiGoal` of `BFS` and `DFS`, or about sixty functions of `Graph`, `Tree`, `Vertex`, `Edge`, `AttributeMap`, `SearchContext` and `SearchVertexInfo`. A template gives its warnings only where it is instantiated. | `docs/design/testing.md`; `tests/unit_test/header_warnings_test.cpp` | the reviewer's script over the names of the public headers; run again by the agent after the fix, it lists private names and functions of a strategy only | confirmed. Ten tests call the functions, in the const form too; none warned. The by-reference forms are in `graph_reference_overload_test.cpp`. The page and the file comment name the two files and their flags |
| J3 | D | "The text must occur once in the file" is untrue of five planted bugs, whose entry gives a `count`. | `docs/design/testing.md` | `grep` | confirmed; the sentence names `count` |
| J4 | D | The queue page said its planted bugs have ids that start with `q` and `h`; nine have ids that start with `w`. | `docs/design/priority_queue.md` | `mutation_check.py --list` | confirmed; the page names the file of the entries |
| J5 | D | The rule that every type of a test file sits in an anonymous namespace was untrue of more files than `TODO.md` named: two files use a namespace named for the file, and three files of `timing_tests` and `search_bench` had types at global scope. | `docs/design/testing.md`, Rules | the reviewer's script, run again by the agent | confirmed, and fixed with the item of `TODO.md` that named the three rules not kept: the types at global scope in six files are in anonymous namespaces, `rand()` and the last `std::uniform_int_distribution` of the unit tests are raw `std::mt19937` output, and each rule says what it covers and its one exception. The script now lists `program_make_void` and the two named namespaces only |
| J6 | D | A comment of the features guide called five comparison operators of a cost type "required". A search needs `operator<` and `operator+`, as the architecture page says. | `docs/guides/advanced_features.md` | the reviewer's probe with a cost type that has only those two | confirmed; the comment says the five are for the caller |
| J7 | D | A header comment said a push or a pop of the open list "allocates nothing"; it allocates when the arrays of the heap grow, as the two design pages say. Another named BFS as a strategy of `SearchAlgorithm`, which 4.0.0 removed. | `include/graph/search/search_algorithm.hpp` | read | confirmed; both corrected |
| J8 | T | `ConcurrentStressTest.LongRunningConcurrentSearches` ran for two seconds and asserted only that some search finished and no path was empty. | `tests/unit_test/concurrent_stress_test.cpp` | read | confirmed. It is now `TwentyThreadsRepeatOneSearchAndFindThePathFoundAlone`: 4000 searches of a fixed number, each path compared with the path found before the threads started, and no wait |
| J9 | S | Two heuristics of the examples page are consistent only if no edge is faster than the speed they assume, and did not say so. One captured a variable it did not use. | `docs/guides/examples.md` | read | confirmed; each says its condition |
| J10 | S | Two sketches of the features guide reset a context that the search resets. The status of ADR 0007 did not name the record that removed the strategies. The run time of the mutation check is of 313 planted bugs, and the list holds 331. | `docs/guides/advanced_features.md`, `docs/adr/0007`, `docs/design/testing.md` | read | the first two fixed. The run time is dated and stays until a full run on this machine alone replaces it |

The reviewer found sound, with probes: every entry point resets the context first and answers a null graph, an absent vertex and a reversed comparator as documented; a strategy of the caller's with three functions; the requirements on a cost type; the precedence of `DefaultIndexer` for six kinds of state; `DynamicPriorityQueue` against a map model through every public function (11.8 million checks, none failed); a context moved, reset and reused in unusual orders; the section on debug assertions; eight threads under TSan. It read the Decision of 13 ADRs against the code, and every test and planted-bug id they name exists. It read whole `thread_safety.md`, `performance.md`, `architecture.md` and `advanced_features.md`. It did not read line by line the comments of `dfs.hpp` and `debug_checks.hpp` and the first hundred lines of `dijkstra.hpp` and `astar.hpp`, nor `api.md` past its sections on `Graph`, `Tree`, the results and thread safety. It did not build the unit tests.

Round 17 removed no test and no planted bug. One test changed its name and what it asserts (J8), and eleven tests are new (J2). It is not a clean round: J1 to J7 are untrue statements.

The full check run on `d36aebe` passed its coverage, ASan and UBSan, TSan and docs stages. The agent stopped its mutation stage after 196 of 331 planted bugs, with `s2` the only survivor, because the tests had changed since that commit; a full run follows on the commit of this round.

### Round 18

A fresh reviewer read the commit `326f79b` in a snapshot worktree. Its brief: the diff of round 17; every sentence with a number or a quantifier in the docs and in the comments of the headers; the header comments round 17 did not read; `api.md` signature by signature; unusual state types and deep graphs under a small stack. It found one defect in what the library does and seven untrue statements. The agent checked each against the code and ran the probe of K1 itself.

| Id | Class | Finding | Site | Evidence | State |
|---|---|---|---|---|---|
| K1 | L | `DefaultIndexer` took the address of a state with `&`. A state type that overloads unary `operator&` got the id of the object that operator returns: three states became one vertex, with no error. The agent searched the headers for the same defect and found one more: a cost read by its attribute name, as `GetAttribute<Cost>("g_cost")`, took the address of the cost the same way. | `include/graph/impl/default_indexer.hpp`, `get_ptr()`; `include/graph/search/search_context.hpp`, `Pointer()` | the reviewer's probe under ASan and UBSan, run again by the agent: "vertices 1 (3 expected)" | confirmed. `DefaultIndexerTest.AStateThatOverloadsAddressOfKeepsItsOwnId` and `SearchVertexInfoTest.ACostThatOverloadsAddressOfIsReadByItsName` failed before the fix. Both sites use `std::addressof`. Planted bugs `w175` and `w176`, both killed. The changelog has the entry |
| K2 | D | "Every public function, called once" was still untrue of the two files built with the warnings as errors: the reviewer listed the symbols the two objects define, and found none for about twenty functions, among them the move assignment of `Graph`, both assignments of `Tree` and of `SearchVertexInfo`, the functions of the exception classes, `DefaultIndexer` for every kind of state but one, `empty()` and `size()` of the two results, and three constructors of the strategies. | `docs/design/testing.md`; `tests/unit_test/header_warnings_test.cpp` | the reviewer's script over `nm`; run again by the agent after the fix, it reports as missing only names its patterns cannot match and one overload of an internal helper | confirmed. Five more tests call them; none warned |
| K3 | D | "Helpers used by more than one file live in `tests/support/`" is a rule the tree does not keep: a state with an id, a heuristic that returns 0 and three other small helpers are written in several files. | `docs/design/testing.md`, Rules | the reviewer's script | confirmed; the rule says what the tree does and why: a reference or a generator is shared, a helper of a few lines is written where it is used |
| K4 | D | The namespace rule had an exception it did not name: one file's namespace was not named for the file. The rule also read as covering the classes the `TEST` macros write. | `docs/design/testing.md`, Rules; `tests/unit_test/search_reference_test.cpp` | read | confirmed; the namespace is `search_reference_test`, and the rule speaks of the types written in a file |
| K5 | D | The list of functions that throw `ElementNotFoundError` left out `SearchContext::GetVertexAttribute()`, whose own comment named no exception. | `include/graph/exceptions.hpp`, `include/graph/search/search_context.hpp` | the reviewer's probe | confirmed; both say so |
| K6 | D | A lesson said every file of `tests/unit_test/` is linked into one program; `search_allocation_test.cpp` is a program of its own. | `docs/LESSONS.md` | read | confirmed; corrected |
| K7 | D | "Once for each such goal" counts the entries of the goal list, not the goals: a goal listed twice is estimated twice at each vertex. | `docs/guides/advanced_features.md`, `include/graph/search/astar.hpp` | the reviewer's probe: 5 calls for one goal, 10 for the list `{4, 4, 99}` | confirmed; both say it of the entries of the list |
| K8 | D | Four statements were true only by a generous reading: "the six fields every search uses", where BFS and DFS write two; `AsGraph()` gives what "every search entry point takes", where those of `SearchAlgorithm` take a pointer; a tree offers the functions "that read and those that remove", and also `reserve()`; strategies are "stateless", where each holds a comparator and `AStarStrategy` a heuristic. | `include/graph/search/search_context.hpp`, `docs/design/api.md`, `include/graph/tree.hpp`, `README.md` and four header comments | read | confirmed; each reworded to the fact |

The reviewer found sound, with probes: every signature of `api.md`, with its return type, constness and `noexcept` asserted; a chain of 100,000 vertices through the four searches, graph copy, move and removal, and a tree 100,000 deep through its height, depth, subtree size, removal and destruction, all under a stack of 256 KiB; a state with an overloaded `operator,`, `std::string` and `std::pair` states with an indexer, `shared_ptr` states, the extreme ids in a tree; about 25 statements of the guides and the changelog; the rules of the test design other than K3 and K4; every relative link and path of the docs. It did not read line by line `architecture.md`, `migrating_to_4.md`, `quick_start.md`, the tutorials, `docs/index.md`, the Doxygen main page, the ADRs, or the comments at the top of the test and sample files. It did not run TSan or Clang.

Round 18 removed no test and no planted bug. Seven tests and two planted bugs are new. It is not a clean round, by K1 and by K2 to K8.

The full check run on `326f79b` passed its coverage (758 of 758), ASan and UBSan, TSan and docs stages. The agent stopped its mutation stage after 47 of 331 planted bugs, with `s2` the only survivor, because K1 changed two headers; a full run follows on the commit of this round.

## Where the work stood after the first six rounds


The six rounds are used. The work stopped on 2026-12-28, as the terms say, and this section says what is left.

Against the four conditions of "Done":

1. **Met.** Every item of the removal list is removed. [ADR 0016](docs/adr/0016-release-4-removes-the-deprecated-and-legacy-interfaces.md) records the decision.
2. **Met in part.** Every public header was read whole in each of the six rounds. Each finding is fixed or is an item of `TODO.md`; the owner has not yet accepted those items.
3. **Not met.** Every round found defects, so there were never two clean rounds in a row. Rounds 1 to 4 each found a defect in what a search or a structure returns. Round 5 found none of that kind. Round 6 found one, in a strategy of the caller's own, and none through `Dijkstra`, `AStar`, `BFS`, `DFS`, `Graph` or `Tree`. No reviewer has read the changes of round 6.
4. **Met.** The checks pass at `598b8a8`, and the one surviving planted bug is the known `s2`.

What is left, in the order it would be done:

1. **A review of round 6's changes**, and rounds after it until two in a row are clean, if the owner wants the third condition met. The diff is `e7193ef..598b8a8`.
2. **The owner's decisions.** The 24 questions of `docs/design/v4_api_review.md`, each with the agent's recommendation; Q3, Q5 and Q15 gained findings in rounds 4 and 5. The items of `TODO.md` under "Open Findings" that wait for the owner say so. The undecided question under "Decisions" above. Each decided question moves to an ADR.
3. **Release 3.7.0 first.** Pull request 45 holds its three fixes and waits for the owner's word to merge. `main` is then merged into this branch; history is not rewritten.
4. **The release step of 4.0.0**, on the owner's word: the version in `CMakeLists.txt` and the package name in `README.md`, which still say 3.6.0; the `[Unreleased]` section of `CHANGELOG.md`, which sits below `[4.0.0]`; the date of `[4.0.0]`; the pull request, the tag and the release.
5. **This file is deleted** by the last commit of the branch. What a later reader needs from it is in the ADRs, `CHANGELOG.md`, `docs/guides/migrating_to_4.md`, `TODO.md` and `docs/LESSONS.md`.
