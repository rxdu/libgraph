# libgraph TODO

What is left to do. Finished work is in the git history and in `CHANGELOG.md`.

## Open Findings

Found while fixing issue #25 (open list returned longer paths).

- [ ] **A search on a reused context still allocates a few times, so it is not yet fit for a path that must not allocate.** `tests/benchmark/search_bench.cpp` counted 17 allocations for a Dijkstra search over 22,500 vertices on 2026-12-27, and 23 over 360,000 ([ADR 0012](docs/adr/0012-the-open-list-keeps-a-vertex-s-slot-number-in-its-search-info.md) has the breakdown). Six are the growth of the open list's two arrays, which each search makes anew (`include/graph/search/search_algorithm.hpp`, `OpenList openlist(...)` in the three search loops). Eleven are the path: `PathVertexIds` grows a list of ids by doubling, and the path is returned by value (`include/graph/search/search_context.hpp`). Removing the first six needs the arrays to be kept in the context between searches. Removing the rest needs a search that writes the path into storage the caller gives it, which is a new entry point and the owner's decision.
- [ ] **No check compares the files a doc names with the repository.** `docs/guides/performance.md` named scripts and a program that did not exist (third review round, 2026-12-28, `git ls-files scripts`). A script that takes each path in backticks under `docs/` and `README.md` and looks for it with `git ls-files` would hold it ([Lessons](docs/LESSONS.md)).
- [ ] **The Doxygen build warns about 37 links inside the markdown guides, and about 13 settings its version no longer has.** Doxygen 1.9.8 does not resolve a link such as `[Custom Cost Types](#custom-cost-types)` to a heading of the same page, so the tables of contents of `docs/guides/` and `docs/design/` do not link in the generated pages; on GitHub they do. `docs/doxygen/Doxyfile` was written for Doxygen 1.8.6 (run on 2026-12-28 with the `doxygen` of Ubuntu 24.04, unpacked into a scratch folder). No header gives a warning.
- [ ] **Smaller build items of the sixth review round.** `cmake/graphConfig.cmake.in` requires `Threads`, which the target does not link, and `thread_safe_search_demo` links no thread library; `-DSTATIC_CHECK=ON` without `cppcheck` says nothing; the version file and the `.deb` are tied to the architecture of the build for a header-only library (all read, 2026-12-28).
- [ ] **No check tells whether a header includes what it uses.** Nine headers relied on another header's includes until the sixth review round found them with a script; only libstdc++ is at hand, where each compiled. A build against libc++ in CI would hold part of this.
- [ ] **The docs check compiles a complete block with `-fsyntax-only` and runs only the four that claim an output** (`tests/docs/check_doc_snippets.py`). The eleven complete blocks with a `main` ran clean by hand on 2026-12-28.
- [ ] **Three rules of `docs/design/testing.md` are not true of every test file.** Types at global scope in `priority_queue_test.cpp`, `concurrent_stress_test.cpp` and `determinism_test.cpp`; `rand()` in `priority_queue_map_test.cpp`; `std::uniform_int_distribution` in `thread_safety_test.cpp` (sixth review round, script and `grep`, 2026-12-28). No two files clash today.
- [ ] **Concurrency tests that assert only "more than none".** `thread_safety_test.cpp:128`, `:170` and `MixedConcurrentSearchAlgorithms` in `threadsafe_search_test.cpp`; two others now compare each result with the same search run alone.
- [ ] **`CLAUDE.md` asks for underscores in doc file names, and three docs use hyphens**: `priority-queue.md`, `thread-safety.md`, `quick-start.md`. The rule or the names change; that is the owner's choice.
- [ ] **138 code fragments in the docs are compiled by no check.** A fragment is a code block without a library include; `tests/docs/check_doc_snippets.py` counts them (2026-12-28). A block becomes checked when it includes the headers it needs ([Testing](docs/design/testing.md#documentation-check)).

Found while reviewing the test suite after issue #25. [ADR 0003](docs/adr/0003-tests-compare-results-with-an-independent-reference.md) holds the review's results and [Testing](docs/design/testing.md) the test design that followed.


## Planned Features

Optional additions for robot navigation. None is started.

- [ ] **Safety constraints on a search**: a callback that accepts or rejects a vertex or an edge, for forbidden regions and moving obstacles.
- [ ] **Best path so far when a limit stops a search.** `SearchWithLimits` stops at `SearchLimits::max_expansions` or `timeout_ms` and returns an empty path with `limit_reached` set (`include/graph/search/search_algorithm.hpp`).
