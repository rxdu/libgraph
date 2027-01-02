# ADR 0003: Tests compare results with an independent reference

- **Status:** Accepted. [ADR 0031](0031-a-regression-is-stopped-before-the-merge.md) supersedes where CI runs the mutation check, and the rejection of running it on pull requests.
- **Decided:** 2026-12-24, by the project owner, except where a section names the agent

## Decision

1. A test of a search or of a data structure compares the result with an oracle that shares no code with the library. [Testing](../design/testing.md) lists the oracle for each subject.
2. No test in the gating suite asserts on wall-clock time. Timing tests build as `timing_tests`, which CTest does not run.
3. A mutation check plants known bugs one at a time and fails when the suite passes with one planted. CI runs it on pushes to `main`.
4. The order in which a search expands vertices of equal priority is not a contract. No doc promises it and no test asserts it.
5. The tests that existed before this decision stay, in their files.

## Context

Issue #25 was a search that returned a valid path that was not the shortest. The suite of 317 tests passed with the defect present. A review of the suite measured three causes:

- Most search tests asserted that a path came back, or compared the library with itself. No test compared a search result with a reference computed outside the library.
- The queue tests kept the priority inside the queued element, and the search kept it outside. No test covered the search's own use of its open list.
- 22 tests asserted on wall-clock time. They fail on a loaded machine and cannot see a wrong answer.

Of 22 planted bugs, that suite passed with four present, hung on one and crashed on one.

## Why this design

- A reference that shares no code with the library cannot repeat the library's mistake. Two library calls compared with each other pass when both are wrong.
- A planted bug that survives names a blind spot before a user reports it. The check also fails when a planted bug no longer applies, so the list cannot rot unnoticed.
- A test that fails with no defect present teaches people to run it again. Two such tests failed four `sanitize-asan` runs on GitHub during this work, and both fail the same way at v3.1.0.

## Alternatives rejected

### Run the mutation check on every pull request

It rebuilds the tests once per planted bug. Section "Mutation check" of [Testing](../design/testing.md) gives the measured time. A contributor can run it before pushing a change to a search or a container.

### Document the order among equal priorities

The open list expands the lower vertex id first, so the order is deterministic. Promising it would bind every later open list to the same tie-break. Planted bug `s2` reverses the order and the suite passes; the script lists it as a known survivor for this reason.

### Keep timing limits in the gating suite with wider margins

A wider margin fails less often and still checks no answer. The reference tests bound the number of expansions instead, which a loaded machine does not change.

### Merge the test files by subject and delete the tests that assert only that a path came back

The owner approved this on 2026-12-24 on the agent's recommendation. The agent then dropped it, for two reasons found while doing the work, and reported that to the owner:

- No test met the criterion. Of the 95 tests that call a search, each has at least one assertion beyond "a path came back", such as the path's length or its end points. Counted by a script over the test bodies.
- Merging 30 files into a few rewrites every line's history and leaves files of several thousand lines. `tests/CMakeLists.txt` now lists the files by subject, which gives the same map.

The older tests are weaker than the reference tests, and none is wrong. They cover documented error paths that the reference tests do not.

## Consequences

- A new search entry point or cost-type hook needs a reference check and a planted bug before it merges.
- The suite no longer measures speed. `timing_tests` and `tests/devel_test` do, by hand.
- Four tests that raced on purpose, one of them disabled, and two that only compared times are gone. `README.md` and `docs/design/thread_safety.md` state the rule the racing tests illustrated.

## Verification

- `python3 tests/mutation/mutation_check.py` exits 0.
- `grep -rnE "EXPECT_(LT|LE|GT|GE)\(.*(elapsed|duration|_ms|time)" tests/unit_test` finds nothing.
