# ADR 0031: A regression is stopped before the merge, and the random tests get new inputs every night

- **Status:** Accepted on 2027-01-02 by the project owner.
- **Proposed:** 2027-01-02, by the agent, after the owner asked whether the tests keep the algorithms correct without regression.
- **Supersedes:** in [ADR 0003](0003-tests-compare-results-with-an-independent-reference.md), the sentence that CI runs the mutation check on pushes to `main`, and the rejection of running it on pull requests. The rest of ADR 0003 stands.

## Decision

1. GitHub merges a pull request into `main` only when eight checks have passed: `planted-bugs`, and the seven jobs of `.github/workflows/ci.yml`, which are `build` and `test` on Ubuntu 22.04 and 24.04, `test-clang`, `sanitize-asan` and `sanitize-tsan`. An administrator can override this.
2. The mutation check also runs on a pull request that changes `include/`, `tests/`, `cmake/`, `CMakeLists.txt` or the workflow of the check. The job `planted-bugs` gives one result for its sixteen jobs, and passes without them on any other pull request.
3. Every night the random tests run on seeds that no run before had, for 20 minutes in the default build and for 20 minutes under the address and undefined-behaviour sanitizers. The gating suite keeps its fixed seeds.

[Testing](../design/testing.md) says how each works and how to repeat a failure.

## Context

- `main` asked for a pull request and for no check. The protection rules, read on 2027-01-02, held no required check, so nothing stopped a pull request with a failed job from being merged. The 23 runs on `main` before that day had all passed.
- The mutation check ran after the merge only. A pull request that weakens a test passes its own jobs, and the check reported it on `main` up to 2 hours and 39 minutes later.
- The random tests looked at the same inputs in every run. The seed decides what such a test sees: six of seven reference tests written for issue #25 with arbitrary seeds passed with the defect present ([Lessons](../LESSONS.md)).

## Why this design

- ADR 0003 kept the mutation check off pull requests because of the time it takes. It now runs as sixteen jobs side by side, which took 90 to 159 minutes each on 2027-01-01, and only pull requests that can change its result wait for it.
- New seeds cost nothing to check, because each random test has an oracle that holds for any input.
- A night looks at far more inputs than one run. On a 14-core machine, one minute with 4 rounds side by side gave 267 rounds in the default build and 5 under the sanitizers, on 2027-01-02.

## Alternatives rejected

- **New seeds in the gating suite.** A pull request could then fail for a fault it did not bring, and the same commit could pass one time and fail the next.
- **A program of its own for the nightly run.** It would hold a second copy of the checks, or compile the files of `utests` twice in every build.
- **The mutation check on every push.** Each push to a feature branch would take sixteen jobs for two hours, for a result that matters at the merge.
- **Only the planted bugs of the changed header.** A change to one header, or to a test, can decide whether the suite notices a planted bug of another header.

## Consequences

- A pull request that changes the library or its tests waits up to about 2 hours and 40 minutes for `planted-bugs`.
- The list of required checks is a setting of the GitHub repository and is in no file. Renaming one of the eight jobs leaves a required check that never reports, which blocks every pull request until the setting follows.
- A nightly run can fail with no change to the repository. That is a fault nobody had seen, in the library or in a test.
