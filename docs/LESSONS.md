# Lessons

Operational lessons from work on this repository. A lesson that a rule, a check or a test now holds is one line that points to it.

### A random test must be shown to fail on the defect it guards against
- **Pattern:** Seven reference tests for issue #25 were written with arbitrary seeds. Six of them passed on the v3.1.0 headers, which contain the defect.
- **Correction:** Now a rule in [Testing](design/testing.md#rules): build the test against the defective version and keep a seed that fails there.
- **Context:** Randomised tests in `tests/unit_test/`.

### Do not edit headers while a build or test run of the same tree is in progress
- **Pattern:** A header was edited while a background build of the working tree ran. The run then compiled some files against the old header and some against the new one, so its result could not be trusted.
- **Correction:** Run long checks on a copy, as `tests/mutation/mutation_check.py` does, or wait for them to finish before editing.
- **Context:** Header-only library: every test file recompiles when a header changes.

### A planted bug can make a test run without bound
- **Pattern:** A planted bug in BFS made path reconstruction loop, and the test process grew to 16 GB. A limit on address space then broke the thread tests, which reserve a lot of it.
- **Correction:** Held by `tests/mutation/mutation_check.py`: it limits resident memory and run time for each planted bug.
- **Context:** Mutation checks and any probe that runs deliberately broken code.

### A failed CI job is read before it is re-run
- **Pattern:** Four `sanitize-asan` runs failed on two tests that also fail at v3.1.0: one asserted on wall-clock time and one raced on purpose.
- **Correction:** Read the failed job's log, reproduce the failure rate on the base version, and remove the cause. [ADR 0003](adr/0003-tests-compare-results-with-an-independent-reference.md) keeps such tests out of the gating suite.
- **Context:** GitHub Actions for this repository.

### Do not use `git stash` to get the failing run of a new test
- **Pattern:** To show a new test failing without its fix, one file was stashed with `git stash -- <path>`. Twice this set aside other uncommitted work as well, and the tree no longer held the change under test.
- **Correction:** Take the failing run from a copy: `git worktree add .worktree/<name> <base commit>`, copy the new test into it, build there. The mutation check does the same in a temporary folder.
- **Context:** Any bug fix here, since each fix needs a run that fails without it and passes with it.

### A code block in a doc is compiled before it is committed
- **Pattern:** Six docs called ten members that no header defines, 70 times in all, and `docs/design/architecture.md` described classes that do not exist. No test or build step reads the docs, so nothing reported it.
- **Correction:** Compile each block that is written or changed against `include/`, and run it where it prints a result. `TODO.md` holds the item that would make this a test target.
- **Context:** Every markdown file with a `cpp` block.

### A worktree folder is ignored before `git add -A` is used
- **Pattern:** `git add -A` staged `.worktree/red`, a checkout made for a failing run, as an embedded repository.
- **Correction:** `.gitignore` now lists `/.worktree/`.
- **Context:** Any commit made while a worktree exists.
