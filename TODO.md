# libgraph TODO

What is left to do. Finished work is in the git history and in `CHANGELOG.md`.

## Open Findings

Found while fixing issue #25 (open list returned longer paths).

- [ ] **A search on a reused context still allocates a few times, so it is not yet fit for a path that must not allocate.** `tests/benchmark/search_bench.cpp` counted 17 allocations for a Dijkstra search over 22,500 vertices on 2026-12-27, and 23 over 360,000 ([ADR 0012](docs/adr/0012-the-open-list-keeps-a-vertex-s-slot-number-in-its-search-info.md) has the breakdown). Six are the growth of the open list's two arrays, which each search makes anew (`include/graph/search/search_algorithm.hpp`, `OpenList openlist(...)` in the three search loops). Eleven are the path: `PathVertexIds` grows a list of ids by doubling, and the path is returned by value (`include/graph/search/search_context.hpp`). Removing the first six needs the arrays to be kept in the context between searches. Removing the rest needs a search that writes the path into storage the caller gives it, which is a new entry point and the owner's decision.
- [ ] **A vertex whose id is −1 makes every search return an empty path.** A `SearchContext` keeps −1 for "no parent" and "no start", so a path through that vertex is cut off, and a search between two other vertices reports no path when one exists. Probed on 2026-12-27: `AddEdge(0,−1,1); AddEdge(−1,1,1); AddEdge(0,1,5)`, then `Dijkstra::Search(0,1)` returns an empty path. Sites: `include/graph/search/search_context.hpp` (`parent_ = -1`, `start_vertex_id_ = -1`) and `include/graph/impl/graph_impl.hpp` (`ObtainVertexFromVertexMap`, which accepts any id). The fix is a decision for 4.0.0: refuse the id, or stop using −1 for "none".
- [ ] **No check compares the files a doc names with the repository.** `docs/guides/performance.md` named scripts and a program that did not exist (third review round, 2026-12-28, `git ls-files scripts`). A script that takes each path in backticks under `docs/` and `README.md` and looks for it with `git ls-files` would hold it ([Lessons](docs/LESSONS.md)).
- [ ] **A project that adds the library with `add_subdirectory` also builds the samples and installs the library's files with its own.** `BUILD_SAMPLES` defaults to `ON`, and the install rules of `CMakeLists.txt` are not guarded on a top-level build (sixth review round, 2026-12-28, a consumer project in a scratch folder; `tests/package/CMakeLists.txt` turns the samples off by hand). An earlier form of this item said the project inherits the output directories; it does not, the variable is directory-scoped. Changing either changes what an embedding project gets, so it waits for the owner.
- [ ] **The Doxygen build documents no class of the library.** `docs/doxygen/Doxyfile` has `INPUT = . ../../src/graph/include`, a path the repository does not have, and `include/graph` is not in it; `docs/index.md` and `CLAUDE.md` give an output folder the build does not write to (read, sixth review round, 2026-12-28; `doxygen` is not installed on the machine that found it, so a fix could not be checked).
- [ ] **`CMakeLists.txt` asks for CMake 3.10.2 and uses commands of later versions.** `add_link_options` needs 3.13 and the source-file property `COMPILE_OPTIONS` needs 3.11 (read; no older CMake at hand). Raising the minimum is the owner's call: Ubuntu 18.04 ships 3.10.2.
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
