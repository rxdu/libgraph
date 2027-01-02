# Testing

This note says what each kind of test compares its result with, how to run the tests, and what a new test must do. [ADR 0003](../adr/0003-tests-compare-results-with-an-independent-reference.md) holds the decisions behind it.

## Layers

Each layer has one kind of oracle. A test with no oracle from this table is not a correctness test.

| Layer | Subject | Oracle | Files in `tests/unit_test/` |
|---|---|---|---|
| Model-based | `DynamicPriorityQueue` | a linear scan over a plain map, after every random operation | `priority_queue_test.cpp` |
| Model-based | `Graph` | a vertex set and an arc map, compared in full after every random operation | `graph_model_test.cpp` |
| Model-based | `Tree` | parent links held as plain data; every query compared after each operation | `tree_model_test.cpp` |
| Model-based | `SearchContext` | a plain map of per-vertex values | `search_context_model_test.cpp` |
| Reference-checked | every search entry point, with `double` costs | Bellman-Ford distances and hop counts | `search_reference_test.cpp` |
| Relabelled | vertex ids, in the searches of `Dijkstra`, `AStar`, `BFS` and `DFS` | the answer of the same search on the same graph with small ids | `whole_id_test.cpp` |
| Reference-checked | other cost types, a caller's comparator, pointer states, undirected edges, an edited graph | the same reference | `search_variants_test.cpp` |
| Regression | one fixed case per reported defect | a hand-computed answer | `search_optimality_test.cpp` |
| Contract | documented preconditions and error paths | the documented outcome | the other files, which `tests/CMakeLists.txt` lists by subject |
| Warnings | every public function, called once; a function of a strategy is reached through the search that uses it | the compiler: the two files build with `-Wall -Wextra -Wshadow -Wmismatched-tags -Werror`, under g++ and under Clang | `header_warnings_test.cpp`, and `graph_reference_overload_test.cpp` for the search functions that take the graph by reference |
| Header alone | each public header, as the only include of a file; and, for a header whose templates can be used without another header, a file that includes it alone and uses them | the compiler, with `-Wall -Wextra -Wshadow -Werror`. An include alone compiles no template in full, so it does not show that a header brings every definition its templates need | the `headers_alone` target of `tests/CMakeLists.txt`, which the default build makes; the files that use a header are `tests/headers_alone/use_*.cpp` |
| Header hygiene | every public header, after a program's own `void_t` at global scope | the compiler: the file fails to build if a header declares that name or leaves a helper macro defined | `header_hygiene_test.cpp` |
| Macro names | every public header, after `min` and `max` defined as macros of two arguments, as some platform headers define them | the compiler: the file fails to build if a header names `min` or `max` where the macro would be expanded; one test then searches with the macros still defined | `macro_names_test.cpp` |
| Caller's namespace | a state type and a cost type whose namespace has a function with the name of each helper function of the library that takes a state, a cost or a graph, such as `get_ptr()` or `IsInfinite()` | a counter: a graph, a tree and the four searches must give their results without one call to those functions | `caller_namespace_test.cpp` |
| Package | the library as another CMake project uses it: added with `add_subdirectory`, and installed and found by version | CMake and the compiler: `tests/package` must configure, build and run. It also fails if the library changed the project's build type, `BUILD_TESTING` or CPack settings, added its samples to the project, put the options of its own build into the project's cache, raised the project's C++ standard, defined `MINIMAL_PRINTOUT` for it, enabled a language besides C++, or put its files into the project's install without `GRAPH_INSTALL`, or if the install of the library holds GoogleTest or lacks a header, or is found by a project that asks for the major version before | CTest runs it as `package_as_subdirectory` and `package_as_installed`; `package_install` makes the install the second one finds. `package_embedded_install` and `package_embedded_install_on_request` install a project that added the library, without and with `set(GRAPH_INSTALL ON)`; the second puts the headers into a folder of its own choice, and `package_as_installed_elsewhere` finds that install. `package_cpack_version` compares the version CPack writes with the library's. Each build starts in an empty folder |
| C++11 | the public templates, instantiated in full, and each search entry point | the compiler, as C++11 with `-pedantic-errors -Wall -Wextra -Wshadow -Werror`. The unit tests link GoogleTest, which compiles its users as C++17 | `tests/cxx11/instantiation.cpp`, which CTest runs as `cxx11_instantiation` |
| Aligned by the program | a state aligned to 64 bytes in a C++11 program that replaces `operator new` with one that aligns to 64 bytes and defines `XMOTION_GRAPH_ALLOCATION_IS_ALIGNED` | the addresses of the stored states, of a returned path and of an attribute value | `tests/cxx11/aligned_by_the_program.cpp`, which CTest runs as `cxx11_aligned_by_the_program` |
| Must not compile | uses of the library that a compiler must refuse, such as a write through a `const` graph | the compiler: each case fails at its marked line, and a control with the allowed uses compiles | `tests/compile_fail/cases.cpp`, checked by `check_compile_fail.py`, which CTest runs as `compile_fail` for C++11, as `compile_fail_cxx17` for C++17 and, under GCC and Clang, as `compile_fail_gnu` for the GNU dialect of C++11. A case marked `UNTIL: c++14` must compile as C++17 |
| Smoke | the programs in `tests/devel_test/`, except `test_unified_benchmarks`, which measures time | none: each must run to its end. `test_dfs` also compares its results with answers it holds | CTest runs them as `devel_*` |
| Concurrency | concurrent searches on one graph | ThreadSanitizer, and the counts each test expects | `thread_safety_test.cpp`, `threadsafe_search_test.cpp`, `concurrent_stress_test.cpp` |
| Allocation | what a call allocates, frees or keeps for the next one, such as a search on a context that an earlier search has filled | a count of the allocations or of the blocks held, against the number that the documented behaviour gives; for a search, a limit that does not grow with the graph | `search_allocation_test.cpp`, built as `allocation_tests` |
| Allocation failure | a function that promises to change nothing when it fails | the structure as it was before the call, after each of the call's allocations is made to fail in turn | `search_allocation_test.cpp`, built as `allocation_tests` |

The references live in `tests/support/reference_graph.hpp`. They include no library header.

A model-based test applies a seeded sequence of random operations to the library object and to the model, and compares the two after every operation. A reference-checked test generates graphs from a fixed seed, runs every search from one start to every goal, and compares cost, path and expansion count with the reference.

`allocation_tests` replaces the global `operator new` to count allocations and to make one fail, so it is a program of its own. CTest and the mutation check run it.

`fenv_tests` (`tests/fenv/`) holds the tests that read the overflow flag of the floating-point environment: a search raises none for a sum it refuses. A compiler may assume that no program reads the flag, and Clang then adds two costs before the test that guards the sum. So the program is built with `-ffp-exception-behavior=maytrap` under Clang and `-ftrapping-math` under GCC, and is a program of its own for that. CTest and the mutation check run it.

`x87_tests` (`tests/x87/`) is built with `-mfpmath=387 -fexcess-precision=fast`, so that a floating-point value is kept in a wider format than its type. `path_cost_range_test.cpp` holds the test of a path cost against `infinity()` for a sum that lies below the largest value while it is evaluated and rounds to it when stored. `heuristic_value_test.cpp` holds the test of a heuristic value that fits an integer cost type while it is tested and not once it is stored. The program is also built in the GNU dialect, which those tests do not need: there GCC counts the 128-bit integer types as integers, and `heuristic_value_test.cpp` holds the tests of the library with them and with `__float128`. `extended_float_value_test.cpp` holds a heuristic that returns `_Float128` or one of its kin; it is built with `-w`, because GCC warns of the narrowing the test is about and has no option for that one warning. Only GCC for x86 builds the program; CTest and the mutation check run it where it is built.

`DFS` is compared with a recursive depth-first reference: the path `DFS::Search` returns, and the parent `DFS::TraverseAll` leaves for every vertex. `SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal` of `BFS` and `DFS` are compared with the breadth-first and depth-first references, with a limit one below, at and one above the expansions the search needs. A timeout is decided by `traversal::SearchBudget`, which is tested on a clock the test sets (`traversal_search_test.cpp`). `SearchAlgorithm::SearchWithLimits` asks the same budget; a search whose heuristic waits on the search's clock until the timeout has passed shows that its loop hands the timeout on (`production_features_test.cpp`). The entry points take no clock, so the tests of where a loop asks for the timeout run on the real one. `TimeoutAtTheStartTest` uses a timeout of 0, which has passed at every reading. `DfsTimeoutTest`, `BfsTimeoutTest` and `ShortestPathTimeoutTest` set a timeout of 20 ms, and code of the test that the search calls waits 30 ms once. `TODO.md` ("Open Findings") lists what no test covers yet.

## Rules

- A search result is compared with a reference that shares no code with the library, or with a hand-computed constant. `whole_id_test.cpp` compares the library with itself, which shows only that an answer does not depend on the ids; the reference tests show that the answer is right.
- Generated inputs of the gating suite come from raw `std::mt19937` output with a fixed seed. A test whose oracle holds for any input passes that seed through `test_support::TestSeed()` (`tests/support/test_seed.hpp`), so that the [fresh-seed check](#fresh-seed-check) can replace it. `whole_id_test.cpp` does not: its oracle holds only while no two paths cost the same. `std::uniform_int_distribution` and `std::shuffle` give different sequences on different standard libraries. `test_unified_benchmarks`, which measures time and compares no result, draws from distributions.
- A model-based test of a structure that looks ids up takes them from groups that share their lower 32 bits. With small ids alone, a comparison of half an id passes.
- A reference test's seed is one with which the defect it guards against fails the test. A seed chosen without that check can pass with the defect present.
- The gating suite asserts no duration. A test may wait so that a timeout passes; what it asserts is then the outcome of the search, which the length of the wait does not change.
- Every type written in a file of `utests` or `timing_tests` sits in an anonymous namespace, or in a namespace named for its file where a specialization in `xmotion` has to name the type. These two programs are linked from several files. Two files that define one global name in two forms break the one-definition rule, and the linker keeps one silently. The one exception is `program_make_void` in `header_hygiene_test.cpp`, which is global to show that the headers leave the name free.
- A reference implementation or a generator that more than one file uses lives in `tests/support/`. A helper of a few lines, such as a state with an id or a heuristic that returns 0, is written in each file that uses it, in that file's namespace.
- A new behaviour gets a planted bug in `tests/mutation/mutation_check.py`, and a test that fails with it planted. A behaviour whose only test is that a file compiles gets none: the check reports a planted bug that does not compile as one that no longer applies.
- A header builds without warnings: a public function added to the library is called in `header_warnings_test.cpp`, and a search function that takes the graph by reference in `graph_reference_overload_test.cpp`.

## Running the tests

Run each command from the repository root. `tests/googletest` is a submodule; `git submodule update --init --recursive` fetches it.

| Build | Configure | Run |
|---|---|---|
| Default | `cmake -S . -B build -DBUILD_TESTING=ON` | `./build/bin/utests` |
| Coverage | `cmake -S . -B build -DBUILD_TESTING=ON -DCOVERAGE_CHECK=ON` | `make -C build test` |
| ASan and UBSan | `cmake -S . -B build -DBUILD_TESTING=ON -DENABLE_ASAN=ON -DENABLE_UBSAN=ON -DCMAKE_BUILD_TYPE=Debug` | `ASAN_OPTIONS=detect_leaks=1:abort_on_error=1 UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=1 ./build/bin/utests` |
| TSan | `cmake -S . -B build -DBUILD_TESTING=ON -DENABLE_TSAN=ON -DCMAKE_BUILD_TYPE=Debug` | `TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1 ./build/bin/utests` |

Build with `cmake --build build` after each configure. `.github/workflows/ci.yml` runs all four on every push. Its `test-clang` job also builds the default configuration with Clang and runs `ctest`.

GitHub merges a pull request into `main` only when the seven jobs of that workflow and the job `planted-bugs` of the [mutation check](#mutation-check) have passed. The list of required jobs is a setting of the repository on GitHub, under the protection of the branch `main`: change it in step with the name of a job. [ADR 0031](../adr/0031-a-regression-is-stopped-before-the-merge.md) has the reasons.

CI builds with the compilers of Ubuntu 22.04 and 24.04: GCC 11, GCC 13 and Clang 18. Before a push, build the default configuration and run `ctest` with each that the machine lacks, in a container of that Ubuntu release. The container needs `g++` or `clang`, `cmake`, `make` and `python3`.

On some hosts a ThreadSanitizer binary stops with a segmentation fault before any test runs. Building and running under `setarch "$(uname -m)" -R`, which turns address-space randomisation off, avoids it. Observed on Ubuntu with Linux 6.8.

## Documentation check

`tests/docs/check_doc_snippets.py` compiles each C++ code block in `README.md` and under `docs/` that includes a library header. CTest runs it as `doc_snippets`, so `make -C build test` and the CI test jobs run it. Where CMake finds no `python3`, `doc_snippets` and the `compile_fail` tests fail and say so: a check that cannot run does not pass.

```bash
python3 tests/docs/check_doc_snippets.py            # compile every complete block, compare claimed outputs
python3 tests/docs/check_doc_snippets.py --list     # show each block and its result
```

The check does not compile a block that has no library include: such a block is a fragment, and the script prints how many there are. It skips `docs/adr/`, whose code shows the library as it was, and `docs/guides/examples.md`, whose sketches use types they do not define.

A page claims a program's output with a line that starts with `**Expected Output` and a fenced block after it. The check builds and runs the last complete block before that line, and what the program prints must equal the claim. With `**Expected Output (excerpt)` the output must begin with the claim. A claim covers only output that does not depend on the order of vertices in the graph's hash table.

A code block that is meant to be copied and built includes the headers it needs, so that the check covers it.

## Timing tests

`tests/benchmark/` holds the tests that assert on wall-clock time. They build as `./build/bin/timing_tests`. `tests/benchmark/search_bench.cpp` is a program of its own that reports the time and the allocations of one search; its header gives the command that builds it for figures to quote. CTest does not run them, and neither does CI. Run them by hand on an idle machine when a change may affect speed.

## Mutation check

`tests/mutation/mutation_check.py` copies the repository to a temporary folder, plants one bug at a time in a header, rebuilds `utests`, `allocation_tests`, `fenv_tests` and, where it is built, `x87_tests`, and runs them. A planted bug is killed when a test fails, the run crashes, or it exceeds its time or memory limit.

```bash
python3 tests/mutation/mutation_check.py            # every planted bug
python3 tests/mutation/mutation_check.py --list     # show them
python3 tests/mutation/mutation_check.py --only s3 q2
python3 tests/mutation/mutation_check.py --shard 1/4  # every fourth, from the first
```

| Exit status | Meaning |
|---|---|
| 0 | every planted bug was killed, or is listed as a known survivor |
| 1 | a planted bug survived, or one no longer applies to the code |
| 2 | the unchanged suite does not build or does not pass, or two planted bugs have one id |

The one known survivor is `s2`, which reverses the order among equal priorities. ADR 0003 says why that order is not a contract.

A run of 313 planted bugs took 118 minutes with 6 compile jobs (`--jobs 6`) on a 14-core machine, on 2026-12-28. Run the check before pushing a change to a search, a container or the tests of either. CI runs it on pushes to `main`, and on a pull request that changes `include/`, `tests/`, `cmake/`, `CMakeLists.txt` or `.github/workflows/mutation.yml`. It runs as sixteen jobs with `--shard 1/16` to `--shard 16/16`, which together run every planted bug once, and the job `planted-bugs` gives their one result. On any other pull request `planted-bugs` passes without them. A job is stopped after 240 minutes. In two runs of December 2026 CI took 37 and 43 seconds for each planted bug, and on 2027-01-01 its builds of the tests took about two to four times as long as in those runs. At 160 seconds for each, a job has time for 90 planted bugs: raise the number of jobs before the list passes 90 times that number.

To add a planted bug, add an entry to `MUTANTS` with the exact text to replace and its replacement. The text must occur once in the file, or as many times as the entry's `count` says, so that the check fails when the code moves away from it. The replacement keeps every variable and parameter in use, for example with `(void)name;`, and leaves the compiler nothing to prove about a constant: `header_warnings_test.cpp` builds with `-Werror`, and a planted bug that does not compile counts as one that no longer applies. The check prints the first errors of such a build. An entry whose bug the tests are meant to refuse at compile time says why in `refused` and gives the compiler's error as a pattern in `refused_error`. It counts as killed when the build fails with that error, and as no longer applying when it fails with another.

## Fresh-seed check

`tests/fresh_seeds/fresh_seed_check.py` repeats the random tests of `utests` on inputs that no run before had. It sets the environment variable `LIBGRAPH_TEST_SEED` to one number after the other. `TestSeed()` then makes each test's seed from that number and from the test's fixed seed. Without the variable a test uses its fixed seed.

```bash
python3 tests/fresh_seeds/fresh_seed_check.py --program build/bin/utests              # one minute
python3 tests/fresh_seeds/fresh_seed_check.py --program build/bin/utests --minutes 20
LIBGRAPH_TEST_SEED=1234 ./build/bin/utests                                            # one round, by hand
```

| Exit status | Meaning |
|---|---|
| 0 | every round passed |
| 1 | a round failed: the check prints what failed and the command that repeats the round |
| 2 | the check could not run: the program is missing, or no test took the seed |

`.github/workflows/fresh_seeds.yml` runs it every night for 20 minutes in the default build and for 20 minutes under the address and undefined-behaviour sanitizers. It can also be started by hand on GitHub. The first seed is the number of the run times a million, so two nights share no seed, and a run that is started again repeats its own.

GitHub reports a failed night to the person who last changed the schedule in that file. It runs the schedule from `main` only, and turns it off after 60 days without activity in the repository.

After a failed night:

1. Run the printed command on the same commit.
2. Find out whether the library or the test is wrong.
3. Add a test of that one case with a hand-computed answer, and see it fail.
4. Fix the fault, and see the test and the printed command pass.
