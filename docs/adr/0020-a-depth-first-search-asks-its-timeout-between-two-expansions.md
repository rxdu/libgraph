# ADR 0020: A depth-first search asks its timeout between two expansions

- **Status:** Superseded by [ADR 0022](0022-every-search-reads-the-clock-by-its-edges-as-well-as-by-its-expansions.md), which keeps this decision for `DFS` and extends it to the other searches
- **Decided:** 2026-12-28, by the agent, as the fix of a defect a review found. The owner confirmed it on 2026-12-28, in the answer to Q28 of [ADR 0021](0021-the-release-of-4-takes-the-recommended-answer-to-four-questions.md).
- **Supersedes:** nothing. [ADR 0014](0014-every-search-loop-asks-one-limit-test.md) stands: `traversal::SearchBudget` still decides every limit. This record adds a second question to it.

## Decision

`traversal::SearchBudget` answers a second question, `TimedOutBetweenExpansions(steps)`. A loop asks it at each step that expands nothing, with its count of such steps. The budget reads the clock at every hundredth step, the period it uses between expansions.

`DFS` has two such steps and asks at both: an edge it passes over because the edge leads to a vertex the search has reached, and a step back from a vertex to its parent. It does not ask at the last step back, which ends the search. A search the answer stops returns no path and sets `limit_reached`.

`BFS`, `Dijkstra` and `AStar` do not ask it.

## Context

Every search loop asked its budget once before each expansion, and the budget read the clock once in 100 expansions. The docs gave the bound that follows: a search runs past its timeout by the time 100 expansions take.

For `DFS` that bound did not hold. An expansion of `DFS` is one vertex reached. Between two of them, and after the last, the search passes over every edge that leads to a vertex it has reached. On its way back from a branch it does nothing else. A review probe on 2026-12-28 ran `DFS::SearchWithLimits` with a timeout of 1 ms on a graph of 2,000 vertices and 3,998,000 edges, whose goal no edge leads to. The search reached every vertex within the first millisecond, took 52 ms, and reported that the goal cannot be reached with `limit_reached` false. `BFS` and `Dijkstra` stopped after 3 ms and reported the limit.

For the other three searches the work between two questions is the edges of one vertex, so the bound in the docs holds for them.

## Alternatives rejected

- **State the overrun in the docs and change nothing.** A timeout is the caller's deadline. A search that can pass it by the time it takes to read every edge of the graph has no deadline.
- **Ask `Exhausted()` at each edge passed over.** It reads the clock by the count of expansions, which does not change on the way back: the clock would be read at every edge or at none. It also compares the count with the maximum of expansions, and would stop a search that needs no further expansion.
- **Let the budget count its own questions and read the clock at every hundredth.** The budget would then hold a counter that changes in a `const` question, and the moment of each reading would depend on how often each loop asks, which the tests of the period could no longer state.
- **Count edges in `BFS`, `Dijkstra` and `AStar` too.** Their work between two questions is bounded by the edges of one vertex, and the docs say so. The change would add a comparison to each edge of three more loops for no defect shown.
  - Retracted on 2026-12-28: "for no defect shown" no longer holds. The clock is read at one question in 100, so the work between two readings is the edges of 100 vertices, and a probe ran each of the three searches 30 ms past a timeout of 1 ms. Q28 of [ADR 0021](0021-the-release-of-4-takes-the-recommended-answer-to-four-questions.md) holds the probe, and its answer takes this alternative.

## Consequences

- A `DFS` search with a timeout can now report `limit_reached` where it ran to its end before. A search without a timeout is not changed: `NoBudget` answers `false` without a test, and a budget without a timeout answers before it reads the clock.
- A `DFS` search with limits makes one more comparison at each step that expands nothing. Its time was not measured.
- The bound for `DFS`: past its timeout by the time 100 expansions take, or the time 100 steps that expand nothing take.
  - Corrected on 2026-12-28: the two counts are separate, so between two readings of the clock the search can make as many expansions as that and as many such steps, not one or the other. (Corrected 2026-12-31: this note gave 99 of each, and a search makes up to 100 expansions between two readings.)
- A search that the new question stops may have had nothing left to expand. It reports the limit all the same: it cannot know that without the steps it did not make. Only the last step back is exempt.
- A timeout of 0 gets no special case in the new question. A search with that timeout stops before its second expansion, and before that it passes over at most one edge, from the start to itself.

## Verification

- `SearchBudgetTest.BetweenExpansionsTheClockIsReadEveryHundredthStep`, `BetweenExpansionsATimeoutThatHasNotPassedStopsNothing` and `BetweenExpansionsOnlyATimeoutCounts` test the question on a clock the test sets, for every step of two periods.
- `DfsTimeoutTest.TheTimeoutIsAskedAtTheEdgesTheSearchPassesOver` runs `DFS::SearchWithLimits` on a graph of 81 vertices whose way back holds 3,160 edges. A cost type of the test waits 30 ms on the clock the search reads, after the search's one reading of the clock between expansions. The test failed before the change: the search reported no limit.
- `DfsTimeoutTest.TheTimeoutIsAskedAtTheStepsBackExceptTheLast` runs the same search on a chain of 81 vertices. With 19 edges passed over the search makes 99 steps before its last and reports no limit; with 20 it reads the clock at its hundredth step and reports the limit. The second half failed while only the edges were counted.
- The review's probe, run again after the change: the search stops after 1.0 ms and reports the limit.
- Planted bugs `w104` to `w108` and `w152` to `w154`: the loop does not ask at an edge or at a step back, it asks at the last step back, a stop is not reported, the answer is always no, the clock is read at every step, and the clock is read without a timeout.
