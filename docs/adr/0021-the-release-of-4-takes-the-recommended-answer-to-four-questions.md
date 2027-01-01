# ADR 0021: The release of 4.0.0 takes the recommended answer to four questions

- **Status:** Accepted
- **Decided:** 2026-12-28, by the project owner. The owner told the agent to go with its recommendations for all four questions, so each question has the answer the agent recommended. The owner named nothing in any trace: every trace was skipped.
- **Supersedes:** the consequence of [ADR 0019](0019-dijkstra-and-a-star-refuse-an-edge-of-infinite-cost.md) that an edge whose cost is the largest finite value of its type is not refused (Q26). Q28 confirms [ADR 0020](0020-a-depth-first-search-asks-its-timeout-between-two-expansions.md) and asks for a record that supersedes it.

## Decision

Twelve review rounds prepared release 4.0.0 on the branch `release/4.0.0`, and none was clean. Four questions were left for the owner: how the release is checked, and three on what the library does. They are below as they were asked, each with its options, the agent's recommendation and the answer.

Each answer that changes the library is one commit on the branch, whose subject names its question. `PLAN.md`, at the root of the branch until its last commit, holds the rounds that Q25 asks for; `git show 8c57991:PLAN.md` prints it.

## Where an answer holds more than its option says

- **Q26.** The check is `SumReaches()` of `include/graph/impl/cost_checks.hpp`, for `float`, `double` and `long double`. It compares with `CostTraits<Cost>::infinity()`, forms no sum that overflows, and tests the sum as a value of the cost type. The error is that of a path cost, so it names the vertex the path would reach, and an edge of exactly `infinity()` still passes `Graph::ValidateAllEdgeWeights()`. Measured on 2026-12-28 with `tests/benchmark/search_bench.cpp` at `-O2`, a grid of 300 by 300 with `double` costs, 31 rounds, three runs of each program in turn: the smallest times of Dijkstra and A* differ by at most 2% between the programs with and without the check, which is the spread between runs of one program. `FloatingPathCostRangeTest` holds the behaviour; planted bugs `w157` and `w158`.
- **Q27.** The comments of both forms of `ReconstructPath()` and the API reference state the precondition. `ReconstructPathTest.APathThroughAVertexTheGraphNoLongerHasIsEmpty` stays, to hold that the code gives no part of a path after a vertex is removed.

- **Q28.** [ADR 0022](0022-every-search-reads-the-clock-by-its-edges-as-well-as-by-its-expansions.md) is the record that supersedes ADR 0020. It holds the measurement the answer asked for: a search of `Dijkstra` or `AStar` with a timeout takes 1 to 2% longer, a search without limits takes the same time, and the overrun of the probe falls from 13 ms or more to 1 ms.

## How to read the questions

In a review round a fresh reviewing agent reads the code, and the agent that prepares the release fixes what it finds.

- **Hard to reverse** means: once 4.0.0 is released, taking another option needs another major version, or cannot be done at all.
- **Recommendation** is the agent's. **Decided** is the owner's.
- **Flips if** is the condition that would have changed the recommendation.
- **Trace** is one scenario for the owner to answer. The owner skipped each.

The order of the answers matters. Q26 to Q28 come first, because an answer that changes code adds code no reviewer has read, and Q25 decides how that code is checked before the release. The questions say "this note" for this record, which was a design note while they were open.

Words the questions use:

- An **expansion** is one vertex taken by a search, with a look at each of its edges.
- A search **reads the clock** to compare the time it has run with `SearchLimits::timeout_ms`.
- A **relaxation** is the step of Dijkstra and A* that adds an edge cost to the cost of the path so far, and keeps the sum if it is smaller than the cost the next vertex has.
- `infinity()` is `CostTraits<T>::infinity()`, the cost of a vertex not reached. For `double` it is the largest finite `double`, about 1.8e308, and not the IEEE infinity.

Background that every question shares:

- `PLAN.md`, which `git show 8c57991:PLAN.md` prints, holds the terms, the report of each review round and the result of each check run.
- The questions Q1 to Q24 were decided before: [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md). Q15 decided the integer case of Q26, which that question cites. None decided the rest of Q26 to Q28, which later rounds found.
- Inferred: the agent knows of no program outside this repository that uses the library. Where a "Flips if" names an existing caller, only the owner can say whether one exists.

How each "Found" line was checked:

- "probe" is a program built from the commit `6a633fe` with g++ 13.3 at `-O2`, and run on 2026-12-28 by the agent. Two independent reviewing agents wrote four of the probes; the agent ran each again.
- "test" names a test of the suite that passes at `6a633fe`.
- "read" names the file the claim was read from.

## The questions that are hard to reverse

### Q25: How 4.0.0 is checked before it is released

The terms name four conditions for "done". Three are met. The third is "two consecutive review rounds find no defect", and it is not: twelve rounds ran, the most the terms allow, and each found defects. By the terms the work has stopped, and a further round needs the owner's word.

- **Found (read, `PLAN.md`, "Checks at `7723d58`"):** The checks pass at `7723d58`: 707 tests in the coverage build; the unit tests under ASan with UBSan; the unit tests under TSan; the docs check; the mutation check, which found 312 of its 313 planted bugs. The one it did not find is listed as not findable.
- **Found (CI run 52304761416):** At `6a633fe` the jobs `build` and `test` pass on Ubuntu 22.04 and 24.04, and `test-clang`, `sanitize-asan` and `sanitize-tsan` pass. `6a633fe` differs from `7723d58` by one comment, one sentence of a doc and `PLAN.md`.
- **Found (read, `PLAN.md`, "Where the work stood after the first six rounds"):** Rounds 1 to 4 each found a search or a structure that returned a wrong result. Round 5 found none. Round 6 found one, in a search strategy that a caller writes.
- **Found (read, `PLAN.md`, "Round 7" to "Round 12"):** No round from 7 to 12 found a search that returns a wrong path. What they found in the library's code, as opposed to its tests, docs, samples and build files:

  | Round | Defects in the library's code |
  |---|---|
  | 7 | none |
  | 8 | two: two functions that change nothing were not `const`; `SetAttribute()` lost a cost when it ran out of memory |
  | 9 | none |
  | 10 | two: `IncrementContextCounter()` overflowed at the largest `int64_t`, which is undefined; a copy assignment of `SearchVertexInfo` that ran out of memory left its target half assigned |
  | 11 | one: a `DFS` search ran 52 ms past a timeout of 1 ms, on its way back from a branch |
  | 12 | one: the same search still read no clock at its steps back to the parent. The round also reworded one error message |

- **Found (read, `PLAN.md`, "Round 12"):** No reviewer has read what round 12 changed: it added 22 lines in 4 headers and 244 lines in 8 test files. The twelfth reviewer did not build the tests with a sanitizer, and did not read `docs/design/` or the guides beyond the lines its findings cite.
- **Found (read, `PLAN.md`, "The check of the release questions"):** The check of this note found two things no round had: the overrun of `BFS`, `Dijkstra` and `AStar` in Q28, and the stale path that one form of `ReconstructPath()` returns in Q27.
- **Not run:** the benchmark script, and the four `mutation` jobs of CI, which run on `main` only. No time was measured for any comparison that a round added to a search loop.
- **Options:**
  - **A.** Release from this state. It fits only if Q26 to Q28 are answered "change nothing". Round 12's changes are then released unread.
  - **B.** One review of what no reviewer has read, then release. The review reads round 12's changes and whatever Q26 to Q28 change. Its findings are fixed first, and nothing reviews those fixes.
  - **C.** Further rounds on the terms as they are: until two rounds in a row find no defect of any kind, with a new limit on their number. A defect of a sample or of a test's wording resets the count, as it has so far.
  - **D.** Further rounds with a narrower condition: two rounds in a row that find no defect in what the library does and no untrue statement in a header or a published doc. A gap in a test and an untidy sample are fixed and do not reset the count. At most three rounds. If they do not end clean, the agent reports and the owner decides again.
  - **E.** Tag a release candidate, `v4.0.0-rc.1`, from this state, and release 4.0.0 after it has run in the owner's own programs. This is a new proposal: the repository has released no candidate before. It can be joined with B or D.
- **Recommendation (the agent's):** D, after Q26 to Q28 are answered. The condition the owner set is not met. Four of the last five rounds found a defect in the library's code, and the last two each found a deadline that a search did not keep, which is the property a robot's planner relies on. The condition as it stands may never be met: round 12 would have failed it on an unused variable in a sample.
- **Decided 2026-12-28 by the owner: D.** After the answers to Q26 to Q28 are implemented, at most three further review rounds run. The release is ready to be put to the owner when two rounds in a row find no defect in what the library does and no untrue statement in a header or a published doc. A gap in a test and an untidy sample are fixed and do not reset the count. If the three rounds do not end so, the agent reports and the owner decides again.
  - Changed 2026-12-28 by the owner: the limit of three rounds is lifted. The rounds go on until two in a row are clean.
- **Flips if:** the owner needs 4.0.0 in a program before three more rounds can run. Then B, and not A: B costs one round and leaves no code unread.
- **Trace:** 4.0.0 is tagged today. A week later a further round finds one more search loop that can pass its timeout by a time the docs do not state. The owner names what 4.0.0 then is to its users: a release with a known defect that 4.0.1 fixes, or a release that should not have been made.

### Q26: A floating-point path cost that reaches the largest value of its type

A path whose cost reaches `infinity()` cannot be told from no path, because that value stands for "not reached".

- **Found (probe):** With edges 0→1 and 1→2 of cost 1e308 each, `Dijkstra::Search(0, 2)` built with `NDEBUG` returns an empty path, as if vertex 2 could not be reached. The path 0, 1, 2 exists. Its cost is past the largest `double`.
- **Found (probe):** The same program built without `NDEBUG` stops at the assertion in `debug::AssertValidGCost()`, because the sum is the IEEE infinity. A sum that is exactly the largest `double` passes the assertion, and both builds return the empty path.
- **Found (probe):** With edges 0→1 of 1e308, 1→3 of 1e308, 0→2 of 1.2e308 and 2→3 of 1, the build with `NDEBUG` returns the path 0, 2, 3 of cost 1.2e308, which is the right answer. The relaxation of the edge 1→3 forms a sum past the largest `double` on the way, and the search passes over it.
- **Found (probe):** The same graph with `int` costs of the same proportions throws `InvalidArgumentError` at that relaxation, although the right answer fits an `int`.
- **Found (read, ADR 0017, Q15):** The owner's answer to Q15 decided that for integer costs, knowing that it throws "for a sum that does not fit on a path the answer does not use". The record rejects option D below for 4.0.0, and says that D "can replace the present rule in a 4.x release without breaking a caller that sees no exception today".
- **Found (probe):** `BFS::SearchWithResult` and `DFS::SearchWithResult` on the first graph return the path with a `total_cost` of IEEE infinity. This question does not change that.
- **Found (read, `include/graph/impl/cost_checks.hpp`):** `SumReachesLargest()`, since renamed `SumPassesLargest()`, tests an integer sum before it is formed. For any other type it returns `false`. A cost type of the caller's own is checked nowhere, under every option below.
- **Found (test, `BadEdgeCostTest.TheCostsAtTheTopOfTheRange`):** One edge of IEEE infinity throws ([ADR 0019](0019-dijkstra-and-a-star-refuse-an-edge-of-infinite-cost.md)). One edge of exactly `infinity()` is accepted, and its path is not found.
- **Options:**
  - **A.** The relaxation throws `InvalidArgumentError` for a floating-point sum that is not smaller than `infinity()`, as it does for an integer sum. The search then also throws in the third probe above, where it returns the right path today, and for a goal that no edge leads to when such a sum is formed elsewhere. One edge of exactly `infinity()` throws too, which changes that test and one consequence of ADR 0019.
  - **B.** Change nothing. The docs already state that every path cost must be smaller than `infinity()`. A search can answer "no path" for a path that exists, and the two kinds of build differ when the sum is the IEEE infinity.
  - **C.** Remove the assertion, so that both kinds of build pass over such a sum. The wrong "no path" of B stays, in every build.
  - **D.** The search passes over such a sum and remembers that it did. If it ends without reaching its goal, it throws `InvalidArgumentError`: a path may exist whose cost the type cannot hold. If it reaches its goal, the path is the shortest, because every path it passed over costs more. The assertion goes. For one rule in every arithmetic type, integer costs would follow, which supersedes the part of Q15 quoted above.
- **Recommendation (the agent's):** A. It is the rule the owner's answer to Q15 set for integer costs, so every arithmetic type then behaves alike. The record of Q15 says D can follow in a 4.x release without a break, and a move from B to A after the release would be one.
- **Decided 2026-12-28 by the owner: A.** The relaxation of Dijkstra and A* throws `InvalidArgumentError` for a floating-point sum that is not smaller than `infinity()`, as it does for an integer sum.
- **Flips if:** the owner wants no search of 4.0.0 to throw when it has the right answer. Then D, for floating-point and integer costs alike.
- **Trace:** A planner marks a blocked passage with an edge cost of 1e308. The only route to the goal crosses two of them. The owner names what `Dijkstra::Search` returns: an empty path, or an error. No option returns the route, whose cost a `double` cannot hold.

### Q27: `ReconstructPath()` after the graph has changed

`SearchContext::ReconstructPath()` rebuilds a path from a context after its search. It has two forms: `ReconstructPath(graph, goal)` returns the path, and `ReconstructPath(graph, goal, cost)` also sums the edge costs. Neither the context nor the graph records that the graph has changed since the search.

- **Found (probe):** What each form does for a path 1, 2, 3 when the graph changes after the search:

  | Change to the graph | Form without a cost | Form with a cost |
  |---|---|---|
  | none | the path | the path, cost 2 |
  | vertex 1, 2 or 3 removed | an empty path | an empty path |
  | edge 2→3 removed | the old path | throws `DataCorruptionError` |
  | vertex 2 removed and added again | the old path | throws `DataCorruptionError` |
  | cost of 2→3 raised to 500, and an edge 1→3 of cost 1 added | the old path | the old path, cost 501 |

- **Found (read, `include/graph/search/search_context.hpp`):** An empty path is also the answer for a goal the search did not reach.
- **Found (read, `include/graph/exceptions.hpp`):** `DataCorruptionError` is documented as an error of corrupted data. A changed map is an ordinary event on a robot.
- **Found (read, the four search headers):** No function of the library relies on these results. Each entry point rebuilds its path right after the search, on the same graph.
- **Options:**
  - **A.** Both forms throw `DataCorruptionError` for a vertex the graph no longer has. The form without a cost still returns the old path when only an edge is gone, because it reads no edge.
  - **B.** State the precondition and change no code: a context describes the graph as it was searched, and `ReconstructPath()` is to be called before the graph changes. What it returns after a change is then not part of the interface, as with an iterator of a changed container.
  - **C.** The form with a cost returns an empty path for a lost edge too. No change of the graph is then reported by either form.
  - **D.** B, and later a query that tells whether a context still fits its graph, which needs the graph to count its changes. This is a new proposal. It adds to the interface and breaks nothing, so it can follow in a 4.x release.
- **Recommendation (the agent's):** B. Neither form can detect every change, so no option makes an empty path mean only "not reached". A stated precondition is true of the code today, and it leaves D open.
- **Decided 2026-12-28 by the owner: B.** The docs state the precondition: `ReconstructPath()` is called before the graph changes. No code changes.
- **Flips if:** the owner wants the library to report the changes it can see, although it cannot see all of them. Then A, with an error type that does not say "corruption".
- **Trace:** A robot plans a path. An obstacle update removes one vertex of it. The code then calls `context.ReconstructPath(&graph, goal)`. The owner names what the call does.

## The question that is easy to change

### Q28: What a timeout bounds

Every search reads the clock once in 100 expansions, to keep the cost of the clock low. The docs give the bound that follows: a search runs past its timeout by the time 100 expansions take. An expansion looks at every edge of its vertex, so that time grows with the number of edges.

The agent decided [ADR 0020](0020-a-depth-first-search-asks-its-timeout-between-two-expansions.md) for `DFS` as the fix of a defect. The terms let the agent fix a defect, but this fix also changes a result, and the owner has not read it.

- **Found (read, ADR 0020):** Before the change a reviewer's probe ran `DFS::SearchWithLimits` with a timeout of 1 ms on a graph of 2,000 vertices and 3,998,000 edges. The search took 52 ms and did not report the limit. The agent ran the same program after the change: the search stops after 1.0 ms and reports `limit_reached`.
- **Found (read, `include/graph/search/dfs.hpp`):** `DFS` now also counts the steps that expand nothing, which are an edge to a vertex it has reached and a step back to the parent, and reads the clock at every hundredth. A `DFS` search with a timeout can report `limit_reached` where it ran to its end before.
- **Found (probe):** On a graph of 100 vertices with 30,000 edges each, `BFS`, `Dijkstra` and `AStar` with a timeout of 1 ms each took 30 ms and then reported the limit. With 10,000 edges each they took 9 ms. `DFS` took 1.0 ms on both. The 30 ms are within the documented bound, since they are the time of 100 expansions.
- **Found (read, ADR 0020):** The ADR rejected counting edges in the other three searches "for no defect shown". The probe above was not known then.
- **Found (read, `PLAN.md`, finding C6):** The timeout does not count the reset of a reused context, which took 9.67 ms after a search of 1,000,000 vertices. The docs now say so.
- **Not measured:** the time to rebuild the path after the goal is reached, which the timeout does not count either, and the time of the comparison that each option adds.
- **Options:**
  - **A.** Confirm ADR 0020 and change nothing else. The bound stays 100 expansions for every search, and for `DFS` also 100 steps that expand nothing. On a graph whose vertices have many edges, a search passes its timeout by a time that grows with that number.
  - **B.** Take the change of ADR 0020 out and state the overrun of `DFS` in the docs. A `DFS` search can then pass its timeout by the time it takes to read every edge of the graph.
  - **C.** Confirm ADR 0020, and count the edges in `BFS`, `Dijkstra` and `AStar` as well, so that each reads the clock once in 100 edges or expansions. The bound then no longer grows with the number of edges of a vertex. It adds a count and a comparison to each edge of a search with a timeout, and none to a search without one. A new ADR supersedes ADR 0020.
- **Recommendation (the agent's):** C, kept only if a measurement shows its cost is small. The reason that decided ADR 0020 holds for the other three searches as well: a timeout that a search can pass by a time that grows with the graph is not a deadline. A grid or a lattice has few edges at a vertex, so its overrun is small under A and under C.
- **Decided 2026-12-28 by the owner: C, kept only if a measurement shows its cost is small.** ADR 0020 is confirmed. `BFS`, `Dijkstra` and `AStar` count the edges they look at as well, and read the clock once in 100 of them. The record that supersedes ADR 0020 holds the measurement.
- **Flips if:** a measurement shows that the count slows a search with a timeout by more than the owner accepts. Then A, with the growth stated where the bound is stated.
