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
| 3 | `Graph::GetTotalVertexNumber()` and `Graph::GetTotalEdgeNumber()`, marked deprecated in `include/graph/graph.hpp` | none yet | removed |
| 4 | The `use_legacy` flag of `SearchContext::SetParent` and `SearchContext::GetParent` | none yet | removed |
| 5 | The compatibility typedefs at the end of `include/graph/search/bfs.hpp` and `dfs.hpp` | none yet | removed; no test used them |
| 6 | The `shared_ptr` overloads of `Dijkstra`, `AStar`, `BFS` and `DFS` | none yet | removed |
| 7 | `Tree` deriving publicly from `Graph` | `TODO.md` | open |

## Checks

Run before each push, from a build folder outside the source tree.

1. Coverage build and `make test`: `cmake -DBUILD_TESTING=ON -DCOVERAGE_CHECK=on`.
2. ASan and UBSan, Debug: `-DENABLE_ASAN=ON -DENABLE_UBSAN=ON`, with `ASAN_OPTIONS=detect_leaks=1:abort_on_error=1 UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1`, on `utests` and `allocation_tests`.
3. TSan, Debug: `-DENABLE_TSAN=ON`, built and run under `setarch "$(uname -m)" -R`, with `TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1`.
4. `python3 tests/docs/check_doc_snippets.py`.
5. `python3 tests/mutation/mutation_check.py`.

CI runs the Clang build; no Clang is installed on the development machine.

## Rounds

### Round 1, in progress

Tests and planted bugs removed with the API they covered:

- With the strategies (item 1): `StrategyCostTest.BfsStrategyKeepsTheFirstParentAtTheLargestCost`, `StrategyCostTest.BfsStrategyReportsThePathCostOfANonArithmeticCost`, `StrategyCostTest.DfsStrategyReportsThePathCostOfANonArithmeticCost` and `StrategyCostTest.BfsStrategyAndDfsStrategyNeedNoConstructorFromANumber`; the checks of `SearchAlgorithm` with `BfsStrategy` and `DfsStrategy` in `search_reference_test.cpp` and `header_warnings_test.cpp`; planted bugs `f3`, `f4` and `x1` to `x7`.
- With the count functions (item 3): the two assertions of `GraphModificationTest.StandardizedCountingMethods` that compared a count function with its deprecated form. Every other call in the tests now calls `GetVertexCount()` or `GetEdgeCount()` and checks what it checked.
- With the `use_legacy` flag (item 4): the two assertions of `SearchContextComprehensiveTest.ConvenienceMethods` that passed `false`.
- With the field-like members (item 2): `SearchContextComprehensiveTest.LegacyPropertyAccessors`, and the assertions that read or wrote a member in `SimpleAttributeTest`, `SearchVertexInfoTest`, `GenericCostFrameworkTest` and `ThreadSafeSearchTest`, which now call the functions. The model test `search_context_model_test.cpp` wrote and read through the members on half its steps; it now uses the attribute functions with the field's name there, which is the path the members took.
- With the `shared_ptr` overloads (item 6): `BFSComprehensiveTest.SharedPtrGraphOverloads`, `DFSComprehensiveTest.SharedPtrGraphOverloads` and `HeaderWarningsTest.SharedPointerEntryPoints`.
- Rewritten, not removed: `DFSComprehensiveTest.ConcurrentSearchesWithSharedStrategy` is now `ConcurrentSearchesWithOneContextPerThread` on `DFS::Search`. `DFSComprehensiveTest.ContextAttributeResetBetweenSearches` is now `ContextCounterIsClearedByReset`, which calls `SearchContext::IncrementContextCounter` itself. `TotalCostTest.ASearchThatReportsACostNeedsNoConstructorFromANumber` keeps the check of a cost type with no constructor from a number, on `DijkstraStrategy`.

Found and fixed:

- `SearchContext::GetGCost<T>(vertex_id)` returned `std::numeric_limits<T>::max()` for a vertex the context holds nothing for, which is a default-made value for a cost type that is not arithmetic. `SearchContextShortcutTest.GCostOfAnUnknownVertexIsTheInfinityOfItsType` failed before the fix. Planted bug `k2`.

- The headers, `docs/design/api.md` and the README said the overloads without a `SearchContext` are not thread-safe. Each makes a context for the call. `ThreadSafetyTest.ConcurrentDijkstraSearches` and `ConcurrentAStarSearches` already called them from four threads under TSan; `ThreadSafetyTest.ConcurrentBfsAndDfsSearchesWithoutAContext` is new and does the same for `BFS` and `DFS`. The text is corrected.

- `sample/thread_safe_search_demo.cpp` printed "Reset preserves custom attributes" and held a function that was never called and said the same. `SearchContext::Reset()` clears every vertex attribute (`SearchVertexInfo::Reset`, `include/graph/search/search_context.hpp`). The function is removed and the text corrected.

Found and not acted on:

- `SearchContext::IncrementContextCounter` has no caller in the library now that `DfsStrategy` is gone. Removing it is an API break outside the removal list.
