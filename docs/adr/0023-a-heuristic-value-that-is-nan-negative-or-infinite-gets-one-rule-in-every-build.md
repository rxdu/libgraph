# ADR 0023: A heuristic value that is NaN, negative or infinite gets one rule in every build

- **Status:** Proposed. The owner has not decided. The code is as "What exists" says.
- **Raised:** 2026-12-29, by review round 14 (`PLAN.md`, F2).

## Q29 (hard to reverse): What does `AStar` do with a heuristic value that is NaN, negative or infinite?

- **What exists:** For an arithmetic cost type, a build without `NDEBUG` stops the program with `assert` when a relaxation gets a heuristic value that is NaN, negative or infinite (`debug::AssertValidHeuristic()` in `include/graph/impl/debug_checks.hpp`, called from `include/graph/search/astar.hpp`). A build with `NDEBUG` does not look at the value. The value of the start is not checked in either build. `docs/guides/advanced_features.md` ("Debug Assertions") states this.
- **Measured (probe of 2026-12-29, g++ 13.3, `-O2 -DNDEBUG`, also with ASan and UBSan):** 384 random graphs of 30 vertices that have a path from the start to the goal, each searched by `Dijkstra` and by `AStar` with three heuristics.
  - A heuristic that returns NaN for a third of the vertices: `AStar` returned no path or a path of another cost than `Dijkstra` on 78 graphs. No exception, no sanitizer report.
  - A heuristic of -1 at every vertex but the goal, which is consistent: the cost of `Dijkstra` on all 384.
  - A heuristic of positive infinity at each vertex that cannot reach the goal and 0 elsewhere, which is consistent: the cost of `Dijkstra` on all 384.
- **Recorded:** The requirement on a heuristic is consistency, `h(a) <= cost(a, b) + h(b)` and `h(goal) == 0` ([ADR 0002](0002-astar-requires-a-consistent-heuristic.md)). A negative value and an infinite value at a dead end both satisfy it. A NaN value does not: every comparison with it is false. For an edge cost the owner decided one rule for every build: a negative, NaN or infinite cost throws `InvalidArgumentError` (Q1 of [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md), [ADR 0019](0019-dijkstra-and-a-star-refuse-an-edge-of-infinite-cost.md)).
- **Options:**
  - **A.** `AStar` throws `InvalidArgumentError` for a heuristic value that is NaN, in every build. A negative or an infinite value is accepted in every build, and the assertion goes. Adds one test of each heuristic value. A program whose heuristic returns NaN gets an exception where a release build returned some path or none. A debug build no longer stops at a negative or infinite value.
  - **B.** `AStar` throws `InvalidArgumentError` for a heuristic value that is NaN, negative or infinite, in every build: the rule of an edge cost. Adds the same test. A release build that runs today with a negative or infinite heuristic gets an exception, although its paths are right. The docs then tell the caller to give a dead end a large finite value.
  - **C.** Nothing changes: the assertion in a debug build, no check in a release build.
  - **D.** The assertion goes and nothing replaces it. Both kinds of build accept every value. The wrong path of a NaN value stays, in every build.
- **Recommendation (the agent's):** A. NaN is the one value that makes the search return a wrong path, so it is the one value a build must not let by, and Q1 already decided that a release build tells the caller of a NaN where it can. A negative or infinite value breaks no requirement and gives a right path, so refusing it would refuse a correct program.
- **Flips if:** the owner wants one rule for costs and estimates that a caller can remember without the reasons, which is B. Or if a heuristic is to be treated as the caller's code and not as data, which is C.
- **Trace:** A robot plans on a grid whose heuristic is the straight-line distance to the goal. One cell's coordinates were never set and hold NaN. Name what the planner should see when the search relaxes an edge to that cell: an exception that names the vertex, the program stopped by an assertion in the test build only, or a path.

The decision is hard to reverse because each option but C changes what a released 4.0.0 does: a rule that throws cannot be added in a 4.x release without breaking a program that runs, and a rule that throws for a negative or infinite value cannot be taken back without changing what programs rely on. Deciding before 4.0.0 is released costs nothing.

## What does not wait for the decision

Round 14 made the statements about the heuristic agree with the code as it is: the header of `AStar` and `docs/design/search_algorithms.md` said the heuristic is not checked, and the guide said a debug build checks it. `AStar` no longer forms the sum of a path cost and an estimate where it would overflow, whatever the answer here.
