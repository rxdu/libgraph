# ADR 0023: A heuristic value that is NaN, negative or infinite gets one rule in every build

- **Status:** Accepted
- **Decided:** 2026-12-29, by the project owner, on the agent's recommendation: option B of Q29 below. The agent added points 3 and 4 of the decision when it made the change; the owner has not read those points.
- **Raised:** 2026-12-29, by review round 14 (`PLAN.md`, F2). Review round 15 checked the facts below with probes of its own and corrected three of them (`PLAN.md`, G1 to G3). Review round 19 added the finding on a program built with both `NDEBUG` settings (`PLAN.md`, M3).

## Decision

1. For an arithmetic cost type, `AStar` throws `InvalidArgumentError` for a heuristic value that is NaN, negative or infinite, in every build. The test is the one an edge cost gets, `cost_checks::IsUsableEdgeCost()`. The error names the vertex and the goal. For a cost type that is not arithmetic no value is checked, as none of its edge costs is: that was the scope of the assertion too.
2. The search checks every heuristic value it asks for: the value of the start, the value of a vertex each time it finds a shorter path to it, and in `AStar::SearchMultiGoal` the value towards each goal, before the smallest is taken.
3. Added by the agent: a heuristic may return another type than the cost type. A value of an arithmetic type is checked as the heuristic returns it, before it is converted. A value of any other type, such as a class that converts to the cost type, an enumeration or `__float128`, is assigned to a cost and checked there. [ADR 0026](0026-the-arithmetic-cost-types-are-the-standard-floating-types-and-the-integer-types.md) says which types are arithmetic.
4. Added by the agent: the search also throws for a value of another arithmetic type that is outside the range of the cost type. The reason is under "What the change added".
5. `include/graph/impl/debug_checks.hpp` and namespace `xmotion::debug` are removed. No header of the library uses `assert` or reads `NDEBUG`.
6. The search asks for the estimate of a vertex before it writes the vertex's path cost, so a search that throws leaves the vertex with the costs it had.

## Q29: What does `AStar` do with a heuristic value that is NaN, negative or infinite?

**Decided 2026-12-29 by the project owner: B, `AStar` throws `InvalidArgumentError` for a heuristic value that is NaN, negative or infinite, in every build.** The question is kept below as it was put.

- **Background (the code before the decision):** For an arithmetic cost type, a build without `NDEBUG` stops the program with `assert` when a relaxation gets an estimate that is NaN, negative or infinite (`debug::AssertValidHeuristic()` in `include/graph/impl/debug_checks.hpp`, called from `include/graph/search/astar.hpp`). A build with `NDEBUG` does not look at the value. Two values escape the assertion:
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

## Alternatives rejected

- **A, throw for NaN alone.** A large negative value and negative infinity give wrong paths too, on 47 to 68 of 384 graphs, and a debug build would no longer report them.
- **C, keep the assertion.** A release build returns a wrong path and reports nothing. The assertion missed the start's value and, in `SearchMultiGoal`, a NaN towards a goal that is not the first. A part of a program built with `NDEBUG` could still be stopped by it.
- **D, remove the assertion and check nothing.** The wrong paths stay in every build.
- **E, as B but accept positive infinity.** It gave no wrong path in the probes. It was rejected for the single rule: an edge cost of infinity is refused, and a caller has one rule for costs and estimates. A large finite value marks a dead end.

## What the change added

A heuristic may return another type than the cost type. A straight-line distance returned as `double` over `int` costs is the common case, and the conversion drops its fraction. Three things follow that the question did not name.

- **The check sees an arithmetic value before the conversion** (point 3). The conversion of a NaN or of a negative `double` to an integer type has undefined behaviour or gives a large positive number, so a check of the converted value would come too late. The assertion of 3.x saw the converted value. A value that the conversion made acceptable passed it and is now refused: -0.5 over `int` costs, which converts to 0, and -1 over `unsigned` costs.
- **A value outside the range of the cost type cannot be converted** (point 4). For a floating-point value the conversion has undefined behaviour. Probe of 2026-12-29 on the code before the change, g++ 13.3 on x86-64: a heuristic value of `1e18` over `int` costs became a negative `int` in a program built at `-O0` and 2147483647 in the same program built at `-O2`. For an integer the conversion gives another number: 256 over costs of one byte gives 0. The error of point 1 tells the caller to give a dead end "a large finite value", which is how such a value arrives. The agent chose to throw for such a value, with `cost_checks::FitsType()`.
- **The value is tested as an object of its type holds it**, with `cost_checks::AsStored()`. With x87 arithmetic GCC can keep a `double` in a wider format across a call it inlines. A value just below 2^31 there passed the range test for `int` costs, and was 2^31 when it was converted: review round 28 showed an estimate of -2147483648 stored without an exception.

The agent decided points 3 and 4 itself, as part of making the change, because the alternative leaves undefined behaviour behind a rule that claims to check the value. Point 4 can be reversed before 4.0.0 is released by removing one condition; after the release, removing it breaks no program. A heuristic that returns the cost type, which is the usual case, is not affected: the range test is decided at compile time and adds no code there. Where the compiler keeps a floating-point value in a wider format, each value is stored once before it is tested.

What stays unchecked: a value of a type that is not arithmetic is checked only once it is a cost. The library does not check its range, so it does not see a conversion that left the range of the cost type on its way, such as a class with `operator double()` that gives `1e18` for `int` costs. `docs/guides/advanced_features.md` tells the caller.

For a cost type that is not arithmetic nothing is checked, and the search does what 3.x did with the value: a heuristic that returns the cost type has its value used as it is, and a value of another type is assigned to a cost, `cost = value`. A class may be made from one type and assigned another, and take the same number differently in the two; review round 29 showed a search that returned another path when the value went through the constructor.

## Consequences

- A program that passes a negative, NaN or infinite heuristic value gets an exception where a release build ran. `docs/guides/migrating_to_4.md` has the rows, and the row for the removed header.
- A program whose debug build passed can see a change in four cases. The value of its start is now checked. In `SearchMultiGoal` every value is checked. A value of another arithmetic type is checked before its conversion and for its range (points 3 and 4), so -0.5 over `int` costs is refused. Option B of Q29 said that such a program sees no change; these cases show that it was wrong.
- The rule that every part of a program is built with one `NDEBUG` setting is gone with the assertions: the finding of review round 19 is closed.
- The check costs two comparisons and a test for infinity for each estimate. Measured 2026-12-29 with `tests/benchmark/search_bench.cpp`, g++ 13.3 at `-O2`, A\* corner to corner on a 150 by 150 grid, seven runs of 41 rounds each before and after, on a machine that also ran a review: the smallest time of a run was 4.08 to 4.13 ms before and 4.09 to 4.11 ms after. The check is not visible in that measurement. Measured again the same day after the check was reworked for review round 28, against the code before the rework, seven runs of 41 rounds each, on a machine that also ran the mutation check: the runs varied from 4.2 to 6.4 ms with that load, and the smallest time was 4.22 ms before and 4.29 ms after. That measurement shows no difference either, and is too noisy to show a small one.

## Verification

- `tests/unit_test/astar_heuristic_value_test.cpp`: each of NaN, -1, -1e-300, -1e17, -1e300 and both infinities, at a vertex on the way, at the start and at the goal, through every entry point of `AStar`; towards each goal of a multi-goal search; the vertex and the goal in the message; the context after the exception; `float`, `long double` and `int` costs; a `double` heuristic over `int` costs; a value returned by reference; a class and an enumeration that convert to the cost type; the last value that fits a cost type and the first that does not, for each kind of conversion; a cost of a class type, for which nothing is checked and nothing copied; a cost class that can be assigned a number and not made from one, which 3.x accepted; a cost class that is made from one type and assigned another; a value of a type derived from the cost; a value of a class that `std::numeric_limits` describes; a cost that is copied and has a deleted move constructor. Before the change 52 of the tests of its first form failed in a build with `NDEBUG`.
- CTest runs these tests in a release build. The address-sanitizer and thread-sanitizer jobs run them in a debug build, without `NDEBUG`.
- `tests/x87/heuristic_value_test.cpp`, built with x87 arithmetic: a `double` that fits `int` costs while it is tested and not once it is stored; a value of a class over `double` costs that is below zero in the wider format and -0 once it is stored. The program is also built in the GNU dialect, for the range check of the 128-bit integer types and for a heuristic that returns `__float128`.
- `tests/cxx11/instantiation.cpp` instantiates `AStarStrategy` explicitly for each way a value becomes a cost. Each way is a member template whose body compiles for its own types only, and the instantiation shows that the class compiles without the others.
- Planted bugs `w191` to `w202` and `w204` to `w221` and `w227` of `tests/mutation/mutation_check.py` remove or weaken a condition, or change how a value becomes a cost and how that cost is returned; a test notices each, some of them because the tests no longer compile.
- The planted bugs `v1` and `v2` and the test `DebugChecksTest.ACostOfAClassTypeIsNotCopied` covered the removed header and went with it.
- Probe of 2026-12-29 against the headers of 3.7.0, built with `-O2 -DNDEBUG`, 384 random graphs of 30 vertices: NaN at a third of the vertices gave a path of another cost than Dijkstra's on 75 graphs, and -1e300 on 116. Built without `NDEBUG`, the same program stopped at the assertion.
