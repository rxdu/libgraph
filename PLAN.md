# Plan: tests that can see a wrong answer

**Branch:** `test/systematic-suite`, on top of `fix/search-open-list-order`.
**Status:** first slice built and verified. The owner approved the plan on 2026-12-24; "Left to do" is in progress.
**Goal:** a defect like issue #25 (a search that returns a valid but longer path) fails a test on the commit that introduces it.

## What the review found

The suite before issue #25 had 317 tests and passed with the defect present. Three causes, each measured:

1. **Most search tests have no oracle.** They assert that a path came back, or compare the library with itself. The test files that call a search hold 75 assertions on whether a path is empty (counted by grep). Before the fix branch, no test compared a search result with a reference computed outside the library.
2. **Each layer was tested in a setup the next layer does not use.** The queue tests kept the priority inside the element, and the search kept it outside. No test covered the search's own use of its open list.
3. **Passing is cheap.** 22 tests assert on wall-clock time. The 11 searches in `timing_bounds_test.cpp` check that a path came back, and four of them its vertex count; none checks its cost. Nine test files define a global `TestState` in three different forms inside one binary.

`TODO.md` ("Open Findings") lists each defect with its site.

### Planted-bug measurement

`tests/mutation/mutation_check.py` plants 22 bugs, one at a time, and runs the unit tests. The table shows what the suite did with each before the fix branch, and what it does now.

| Planted bug | Before the fix branch | Now |
|---|---|---|
| 5 queue bugs (`q1`–`q5`) | failed | failed |
| Expansion limit off by one (`s1`) | failed, 1 test | failed |
| Parent kept from first discovery (`s3`) | **passed** | failed |
| A\* heuristic counted twice (`a1`) | **passed** | failed |
| BFS context not reset (`r2`) | **passed** | failed |
| Equal priorities in the other order (`s2`) | passed | passed, see below |
| BFS parent overwritten (`b1`) | hung | stopped at the memory limit |
| `RemoveVertex` leaves itself in incoming lists (`g4`) | crashed | crashed |
| Other 10 (`r1`, `c1`, `d1`, `a2`, `g1`–`g3`, `g5`, `t1`, `t2`) | failed | failed |

`s3` is issue #25's own symptom: a search that never changes its mind about a path. `s2` survives because the order among equal priorities is not a documented contract; the script lists it as a known survivor. With `b1` and `g4` an older test loops or crashes before the new tests run; run alone, the new tests fail on both.

The script now reports 21 killed and 1 known survivor, and exits 0. It takes 4.5 minutes on 14 cores.

The new tests also fail on the v3.1.0 headers, in four of the six graph families of `search_reference_test.cpp`.

## Test design

Each layer has one kind of oracle. A test that has none of these is not a correctness test.

| Layer | Subject | Oracle | State |
|---|---|---|---|
| Model-based | `DynamicPriorityQueue` | linear scan over a plain map, after every random operation | done (`priority_queue_test.cpp`, suites `DynamicPriorityQueueOrderTest`, `DynamicPriorityQueueStorageTest`) |
| Model-based | `Graph` | vertex set and arc map, compared in full after every random operation | done (`graph_model_test.cpp`) |
| Model-based | `Tree`, `SearchContext` | plain-data model, every query compared after each random operation | done (`tree_model_test.cpp`, `search_context_model_test.cpp`); each found a defect on its first run, both fixed |
| Reference-checked | Dijkstra, A\*, BFS, DFS, limits, multi-goal, reused context | Bellman-Ford and hop counts from `tests/support/reference_graph.hpp` | done for `double` costs (`search_reference_test.cpp`) |
| Reference-checked | custom cost types, custom comparators, pointer states, graphs edited between searches | same | left |
| Regression | one fixed case per reported defect | hand-computed answer | done for #25 (`search_optimality_test.cpp`) |
| Contract | each documented precondition and error path | the documented outcome, tested at the boundary | exists, not audited |
| Concurrency | concurrent searches | ThreadSanitizer, plus the reference | exists; draws from `std::random_device` |
| Benchmark | timing and scaling | none: reports numbers, gates nothing | left; today these are gating tests |

Rules that keep the suite in this shape:

- A search result is compared with a reference that shares no code with the library, or with a hand-computed constant.
- Generated inputs come from raw `std::mt19937` output with a fixed seed.
- The gating suite has no wall-clock assertion.
- Every type a test file defines sits in an anonymous namespace.
- Helpers used by more than one file live in `tests/support/`.
- A new behaviour gets a planted bug in `mutation_check.py` with the test that kills it.

## Done condition

1. `python3 tests/mutation/mutation_check.py` exits 0. The script fails on a survivor and on a planted bug that no longer applies, so deleting tests or letting the list rot cannot satisfy it.
2. The four CI builds pass: default, coverage, ASan with UBSan, TSan.
3. No gating test compares a duration: `grep -rnE "EXPECT_(LT|LE|GT|GE)\(.*(elapsed|duration|_ms)" tests/unit_test` finds nothing. No two test files define the same global type name.
4. `docs/design/testing.md` describes the layers and rules above, and this file is deleted.

## Left to do

- **Reference checks** for custom cost types (lexicographic, tuple, integer), custom comparators, pointer and `shared_ptr` states, undirected graphs, and a graph edited between searches.
- **Timing tests:** move every one to a benchmark target that CTest does not gate on. Replace complexity checks with counts, such as `nodes_expanded`.
- **Hygiene:** put every test type in an anonymous namespace; seed the three `std::random_device` users.
- **Consolidation:** merge the test files by subject and delete tests that only assert a non-empty path once a reference test covers the same call.
- **More planted bugs** for DFS, multi-goal search, copy and move, and the cost traits; make each fail a test.
- **Docs and CI:** write `docs/design/testing.md`; add the mutation check to CI.

## Decisions

The owner decided all five on 2026-12-24.

1. **A\* and heuristics that are not consistent.** The search stays as it is and the docs require a consistent heuristic. See [ADR 0002](docs/adr/0002-astar-requires-a-consistent-heuristic.md).
2. **Timing tests leave the gating suite** and move to a benchmark target. They are the suite's one known flake and they check no answer.
3. **Existing tests are merged by subject, and tests that only assert a non-empty path are deleted**, once a reference test covers the same call. The mutation check runs before and after as the proof that nothing was lost.
4. **The mutation check runs in CI** as a separate job on pushes to `main`, not on every pull request, because it rebuilds the tests once per planted bug.
5. **The order among equal priorities stays unspecified.** The open list expands the lower vertex id first, and no doc promises it.
