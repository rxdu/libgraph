# ADR 0014: Every search loop asks one limit test

- **Status:** Accepted. [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md) supersedes the name of the test of a timeout that has passed, and the sentence that the search stops with no expansion: every search expands its start (Q5). [ADR 0022](0022-every-search-reads-the-clock-by-its-edges-as-well-as-by-its-expansions.md) adds a second question to `SearchBudget`.
- **Decided:** 2026-12-27. The project owner decided that the limit loop of `SearchAlgorithm` runs on `SearchBudget`, on the agent's recommendation. The agent chose the tests and the alternatives below.
- **Supersedes:** the consequence of [ADR 0013](0013-bfs-and-dfs-offer-the-result-limit-and-multi-goal-searches.md) that `SearchAlgorithm::SearchWithLimits` keeps its own limit test. The rest of ADR 0013 stands.

## Decision

`SearchAlgorithm::SearchWithLimits` makes a `traversal::SearchBudget` from its `SearchLimits` and asks it before each expansion. The limit test that its loop held is removed. No result of a search changes.

`traversal::SearchBudget` (`include/graph/search/traversal_support.hpp`) is the one place that decides whether a search has reached a limit, for `SearchAlgorithm`, `BFS` and `DFS`.

## Context

ADR 0013 gave `BFS` and `DFS` a limit test of their own, `SearchBudget`, whose clock is a template parameter. `SearchAlgorithm::SearchWithLimits` kept the test it had: the same rule, written out in its loop, reading `std::chrono::steady_clock`.

A test cannot set that clock. The one test of the timeout in that loop asserted only that a search with a timeout of 1 ms either finds the goal or reports the limit, which holds when the timeout is ignored. On 2026-12-27 the timeout test in that loop was replaced by `false` in a copy of the repository: every unit test that existed before this change passed.

## Why this design

- One rule is in one place. A change to it, such as how often the clock is read, cannot reach one loop and miss another.
- The tests of `SearchBudget` on a clock the test sets cover the rule for every loop: the maximum, the timeout, the period between two readings of the clock, the moment the timeout counts from, and the tick at which it passes.
- What is left to test in `SearchAlgorithm` is that its loop asks the budget and hands it the timeout. A search whose heuristic waits on `std::chrono::steady_clock` until the timeout has passed does that. It stops with no expansion on a machine of any speed, because the search evaluates the heuristic of the start before it first asks the budget.

## Alternatives rejected

- **Keep the test in the loop and add only the search with the waiting heuristic.** That search shows the timeout is not ignored. The period between two readings of the clock and the tick at which the timeout passes would stay untested in that copy of the rule.
- **Give `SearchAlgorithm` or its `SearchWithLimits` a clock as a template parameter.** It changes how a caller names a public template so that a test can set the time. `SearchBudget` already takes the clock, and no entry point has it as a parameter.
- **Test the loop with a timeout and a search long enough to exceed it.** Whether the search exceeds the timeout depends on the machine. [Testing](../design/testing.md#rules) rules out an assertion on wall-clock time in the gating suite.

## Consequences

- `include/graph/search/search_algorithm.hpp` includes `traversal_support.hpp` and no longer includes `<chrono>` itself.
- The timeout counts from the point in `SearchWithLimits` where it counted before: after the context is reset and before the start vertex is initialized.
- The time of a search with limits was not measured for this change. The budget makes the comparisons the loop made. Each time it reads the clock, which is once in 100 expansions, it also converts the elapsed time to milliseconds.
- `SearchLimitTest.ATimeoutThatHasPassedStopsTheSearchBeforeItExpands` and `SearchLimitTest.ATimeoutThatHasNotPassedStopsNothing` (`tests/unit_test/production_features_test.cpp`) test the loop. The first fails with the timeout ignored in the loop as it was before this change, and with planted bug `s6`.
- Planted bug `s1`, an off-by-one in the loop's own test, is removed with that test; `l9` plants the same bug in `SearchBudget`. Planted bugs `s5` and `s6` are new: the loop does not ask the budget, and the loop does not hand the timeout to the budget.
- A defect of `SearchBudget` is a defect of every search with limits, and a fix to it reaches every one. One was found while this change was tested and is fixed in `SearchBudget`: a timeout of 9,223,372,036,855 ms or more, about 292 years, overflowed the clock's duration and stopped a search at once.
