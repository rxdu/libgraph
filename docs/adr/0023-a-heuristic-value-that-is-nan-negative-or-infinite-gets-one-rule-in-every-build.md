# ADR 0023: A heuristic value that is NaN, negative or infinite gets one rule in every build

- **Status:** Proposed. The owner has not decided. The code is as "What exists" says.
- **Raised:** 2026-12-29, by review round 14 (`PLAN.md`, F2). Review round 15 checked the facts below with probes of its own and corrected three of them (`PLAN.md`, G1 to G3). Review round 19 added the finding on a program built with both `NDEBUG` settings (`PLAN.md`, M3).

## Q29 (hard to reverse): What does `AStar` do with a heuristic value that is NaN, negative or infinite?

- **What exists:** For an arithmetic cost type, a build without `NDEBUG` stops the program with `assert` when a relaxation gets an estimate that is NaN, negative or infinite (`debug::AssertValidHeuristic()` in `include/graph/impl/debug_checks.hpp`, called from `include/graph/search/astar.hpp`). A build with `NDEBUG` does not look at the value. Two values escape the assertion:
  - The estimate of the start is not checked in either build.
  - In `AStar::SearchMultiGoal` the estimate is the smallest heuristic value over the goals, by the comparator of costs. A NaN towards a goal that is not the first of the list is never the smallest, so the assertion does not see it.
- **Measured (probes of 2026-12-29, g++ 13.3, `-O2 -DNDEBUG`, `double` costs):** 384 random graphs of 30 vertices that have a path from the start to the goal, each searched by `Dijkstra` and by `AStar`. The count is the graphs on which `AStar` returned no path or a path of another cost. Review rounds 14 and 15 drew their graphs separately, which is why the NaN row has two counts. The other rows are of round 15's graphs, whose edge costs lie between 0 and 3; the rows for -1 and for positive infinity were 0 on round 14's graphs too.

  | The heuristic returns, at every vertex but the goal | Graphs of 384 on which the result is wrong |
  |---|---|
  | NaN at a third of the vertices, 0 at the others | 78, and 44 on the second set of graphs |
  | -1 | 0 |
  | -1e17 | 47 |
  | -1e300 | 68 |
  | negative infinity | 68 |
  | positive infinity at each vertex that cannot reach the goal, 0 at the others | 0 |
  | NaN at the start alone | 0 |

  - The large negative values give wrong paths also on the graphs where they are consistent, which are those whose goal has no edge out: 10, 14 and 14 of 64. A path cost added to such a value does not change it, so the open list loses its order.
  - -1 is consistent only where the goal has no edge out that costs less than 1. The result was right on all 384 graphs all the same, because a search stops at its goal before it expands it.
  - In `AStar::SearchMultiGoal`, NaN towards the first goal of the list gave a wrong result on 165 of 384 graphs, and NaN towards the second on none of them: the smallest value over the goals drops it. The result depends on the order of the list.
- **Found (probes of review round 19, run again by the agent, 2026-12-29, g++ 13.3):** The assertion is in an inline function, and a program keeps one copy of an inline function. In a program whose parts are built with different `NDEBUG` settings, the setting of a part does not say whether the assertion runs in it.
  - Two object files, one built with `-DNDEBUG` and one without, both instantiating `AStar::Search` for the same types. The unit built with `-DNDEBUG` searches with a heuristic that returns -1. Linked with the other object first, that unit stops at the assertion; linked with its own object first, it returns its path.
  - A shared library built with `-DNDEBUG`, at `-O0` and at `-O2`, loaded by a program built without it: the library's search stops at the assertion.
  - The three other assertions of `debug_checks.hpp`, on an edge cost, on a path cost and on its overflow, differ with `NDEBUG` in the same way. Read, not probed: a search of the library cannot fail them. It throws for such an edge cost and for a path cost that reaches `infinity()` before it gets to them ([ADR 0019](0019-dijkstra-and-a-star-refuse-an-edge-of-infinite-cost.md), Q26 of [ADR 0021](0021-the-release-of-4-takes-the-recommended-answer-to-four-questions.md)).
- **Recorded:** The requirement on a heuristic is consistency, `h(a) <= cost(a, b) + h(b)` and `h(goal) == 0` ([ADR 0002](0002-astar-requires-a-consistent-heuristic.md)). A NaN value does not satisfy it: every comparison with it is false. A negative value and an infinite value at a dead end can satisfy it. For an edge cost the owner decided one rule for every build: a negative, NaN or infinite cost throws `InvalidArgumentError` (Q1 of [ADR 0017](0017-release-4-takes-the-recommended-answer-to-each-interface-question.md), [ADR 0019](0019-dijkstra-and-a-star-refuse-an-edge-of-infinite-cost.md)).
- **Options.** In A, B and E the search checks every heuristic value it asks for: the start's too, and in `SearchMultiGoal` the value towards each goal, before the smallest is taken.
  - **A.** `AStar` throws `InvalidArgumentError` for NaN alone, in every build. A negative or infinite value is accepted in every build, and the assertion goes. The wrong paths of a large negative value and of negative infinity stay, in every build, and a debug build no longer reports them.
  - **B.** `AStar` throws `InvalidArgumentError` for a heuristic value that is NaN, negative or infinite, in every build: the rule of an edge cost, and the rule a debug build enforces today. The assertion goes. A program that passes its debug build sees no change. A release build that runs today with a negative or infinite heuristic gets an exception; the docs tell the caller to give a dead end a large finite value, as `docs/design/search_algorithms.md` does.
  - **C.** Nothing changes: the assertion in a debug build, with the two values it does not see, and no check in a release build.
  - **D.** The assertion goes and nothing replaces it. Both kinds of build accept every value. The wrong paths of NaN and of a large negative value stay, in every build.
  - **E.** As B, but positive infinity is accepted in every build, as the value of a vertex that cannot reach the goal. The sum of a path cost and such a value stops at the largest finite value. A debug build no longer stops at positive infinity.
  - **In A, B, D and E** no assertion is left that a search can fail. `include/graph/impl/debug_checks.hpp` then goes whole, with the test and the two planted bugs that cover its functions for a cost of a class type, and nothing the library does depends on `NDEBUG`. **In C** the heuristic assertion stays, and with it the rule that a program is built with one `NDEBUG` setting, which the guide states today.
- **Recommendation (the agent's):** B. It is the rule a debug build enforces today, so a program that passes its debug build keeps running, and it lets by no value that gives a wrong path through its value alone. It is also the rule the owner chose for an edge cost, so a caller has one rule for costs and estimates. A heuristic that is not negative is the convention of the textbooks. It also ends the dependence on `NDEBUG`: a robot's process often loads components built with different settings, and under C a release-built planner can be stopped by an assertion its own build left out. The agent first recommended A, on the claim that a negative or infinite value gives a right path. The probes above show that claim false for a large negative value and for negative infinity.
- **Flips if:** the owner wants a dead end marked by infinity and not by a large finite value, which is E. Or if a heuristic is to be treated as the caller's code and not as data, so that a release build pays for no check of it, which is C.
- **Trace:** A robot plans on a grid whose heuristic is the straight-line distance to the goal. One cell's coordinates were never set and hold NaN. Name what the planner should see when the search relaxes an edge to that cell: an exception that names the vertex, the program stopped by an assertion in the test build only, or a path.

The decision is hard to reverse because each option but C changes what a released 4.0.0 does. A rule that throws cannot be added in a 4.x release without breaking a program that runs. Deciding before 4.0.0 is released costs nothing.

No test gives `AStar` a NaN, negative or infinite heuristic value today. The tests come with the decision, and include `SearchMultiGoal` with the value towards a goal that is not the first.

## What does not wait for the decision

The guide and `debug_checks.hpp` state that every part of one program must be built with the same `NDEBUG` setting, which is true of the code as it is under every option.

The statements about the heuristic agree with the code as it is: the header of `AStar` and `docs/design/search_algorithms.md` said the heuristic is not checked, and the guide said a debug build checks it. `AStar` no longer forms the sum of a path cost and an estimate where it would overflow, whatever the answer here.
