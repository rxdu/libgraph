# ADR 0022: Every search reads the clock by its edges as well as by its expansions

- **Status:** Accepted
- **Decided:** 2026-12-28, by the project owner, as the answer to Q28 of [ADR 0021](0021-the-release-of-4-takes-the-recommended-answer-to-four-questions.md). The answer held on a measurement, which is below.
- **Supersedes:** [ADR 0020](0020-a-depth-first-search-asks-its-timeout-between-two-expansions.md), whose decision for `DFS` stands and is restated here. [ADR 0014](0014-every-search-loop-asks-one-limit-test.md) stands: `traversal::SearchBudget` decides every limit.

## Decision

`traversal::SearchBudget` answers two questions.

- `Exhausted(nodes_expanded)`, which a loop asks before it counts an expansion. It reads the clock at a count of 1 and then once in 100 expansions.
- `TimedOutBetweenExpansions(steps)`, which a loop asks at each step that is not an expansion, with its count of such steps. It reads the clock at every hundredth step.

The steps that are not an expansion:

- In `BFS`, and in the loop that `Dijkstra` and `AStar` share, each edge the search looks at.
- In `DFS`, each edge to a vertex the search has reached, and each step back from a vertex to its parent, except the last step back, which ends the search. An edge to a new vertex leads to an expansion, which the first question counts.

A search that the second question stops returns no path and sets `limit_reached`. The vertex whose edges it was looking at is counted as expanded.

A search without limits asks neither question: `traversal::NoBudget` answers `false` without a test.

## Context

Every search read the clock once in 100 expansions, and the docs gave the bound that follows: a search runs past its timeout by the time 100 expansions take. That time has no bound of its own.

- For `DFS` the work between two expansions has no bound: on its way back from a branch the search passes over every edge that leads to a vertex it has reached. A review probe on 2026-12-28 ran `DFS::SearchWithLimits` with a timeout of 1 ms on a graph of 2,000 vertices and 3,998,000 edges. The search took 52 ms and did not report the limit. ADR 0020 made `DFS` ask the second question.
- For the other three searches an expansion looks at every edge of its vertex, so 100 expansions take a time that grows with the number of edges of a vertex. ADR 0020 rejected counting those edges "for no defect shown". A probe on 2026-12-28 then ran each of the three with a timeout of 1 ms on a graph of 100 vertices with 30,000 edges each: each took 30 ms.

## Alternatives rejected

- **State the overrun in the docs and change nothing.** A timeout is the caller's deadline. A search that can pass it by a time that grows with the graph has no deadline.
- **Keep ADR 0020 alone, with the question asked only in `DFS`.** The probe above shows the same overrun in the other three searches.
- **Ask `Exhausted()` at each edge.** It reads the clock by the count of expansions, which does not change among the edges of one vertex: the clock would be read at every edge or at none. It also compares the count with the maximum of expansions, and would stop a search that needs no further expansion.
- **Let the budget count its own questions and read the clock at every hundredth.** The budget would then hold a counter that changes in a `const` question, and the moment of each reading would depend on how often each loop asks, which the tests of the period could no longer state.

## Consequences

- The bound for every search: past its timeout by the time 100 expansions and 100 such steps take. The two counts are separate, so between two readings of the clock a search can make as many of both. (Corrected 2026-12-31: this sentence gave 99 of each, and a search makes up to 100 expansions between two readings.)
- A search with a timeout can report `limit_reached` where it ran to its end before: a search of fewer than 101 expansions read the clock once, after its start.
- A timeout can stop a search among the edges of a vertex, the start included. The outcome of a search with a limit of zero is as before: the start is counted, a goal that is the start is found, and any other search from a start with an edge to another vertex reports the limit.
- A search with limits makes one count and one comparison more at each such step. A search without limits makes none: `SearchWithLimits()` of every class runs the loop on `NoBudget` when no limit is set.
- The timeout still does not count the reset of a reused context, which comes before the search, nor the rebuilding of the path after the goal is reached. The time of the second has not been measured. (Since 2026-12-30, `docs/design/api.md`, "SearchLimits", has figures.)
- No `SearchMultiGoal` takes limits; `TODO.md` has the item.

## Measurement

Taken on 2026-12-28 with g++ 13.3 at `-O2` on a 14-core machine. Each program was built from the commit before the change and from the change, and the two ran in turn.

- **The overrun.** A graph of a start, 100 vertices with 10,000 edges each to the same 10,000 vertices, and a goal no edge leads to; a timeout of 1 ms; five searches each; another program used one to two cores. Before: `BFS` 13.5 to 18.9 ms, `Dijkstra` 13.0 to 14.8 ms, `AStar` 13.0 to 14.1 ms. After: `BFS` 1.00 ms, `Dijkstra` and `AStar` 1.01 to 1.02 ms. `DFS` took 1.00 ms before and after.
- **The cost.** `tests/benchmark/search_bench.cpp` on a grid of 300 by 300, 31 rounds, three runs of each program, with the machine otherwise idle. The smallest time of a search with a timeout that does not pass, before and after: `Dijkstra` 21.5 to 21.7 ms and 21.8 to 21.9 ms; `AStar` 23.8 to 24.1 ms and 24.3 to 24.4 ms; `BFS` 13.4 to 13.6 ms and 13.5 to 13.6 ms. That is 1 to 2% for `Dijkstra` and `AStar` and nothing that shows for `BFS`. The searches without limits differ by less than the spread between runs of one program.

## Verification

- `SearchBudgetTest.BetweenExpansionsTheClockIsReadEveryHundredthStep`, `BetweenExpansionsATimeoutThatHasNotPassedStopsNothing` and `BetweenExpansionsOnlyATimeoutCounts` test the second question on a clock the test sets, for every step of two periods.
- `DfsTimeoutTest`, `BfsTimeoutTest` and `ShortestPathTimeoutTest`, the last for `Dijkstra` and `AStar`, run each search with a timeout of 20 ms on a chain of 81 vertices, which is fewer expansions than it takes to read the clock a second time. Code of the test that the search runs waits 30 ms on the clock the search reads. With 99 steps the search ends and reports no limit; with 100 it reads the clock at the hundredth and reports the limit. A third test places the hundredth step at the 51st expansion and finds the search stopped there.
- `TimeoutAtTheStartTest` gives the start 150 edges and a timeout of 0, for `BFS`, `Dijkstra` and `AStar`: the search stops at the hundredth edge with one expansion, and the vertices of the first 99 edges alone have a parent.
- Each test of `BfsTimeoutTest` and `ShortestPathTimeoutTest` failed before the change, or was written with it against a planted bug.
- Planted bugs `w104` to `w108` and `w152` to `w154` for `DFS` and the budget, and `w159` to `w164`, `w172` and `w173` for the other three searches: the loop does not ask at an edge, a stop at an edge is not reported, the search goes on after it, and the count of edges starts one early.
