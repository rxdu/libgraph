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
- **Correction:** `tests/docs/check_doc_snippets.py` compiles each block that includes a library header. It also runs a program whose page claims an output and compares the two. Compile a fragment by hand; `TODO.md` holds the item for that gap.
- **Context:** Every markdown file with a `cpp` block.

### `git status --short` is read before `git add -A`
- **Pattern:** `git add -A` staged a file that did not belong in the commit twice: `.worktree/red`, a checkout made for a failing run, and a `__pycache__` folder that importing a test script had made.
- **Correction:** Read `git status --short` first and stage what the commit is about. `.gitignore` now lists `/.worktree/` and `__pycache__/`.
- **Context:** Every commit.

### A new compile-time gate is followed by a full mutation run
- **Pattern:** `header_warnings_test.cpp` builds with `-Werror`. Three planted bugs that left a name unused stopped compiling, and the mutation check reported them as "no longer apply" and failed. Only the planted bugs near each fix had been run, so the failure showed up at the full run before the push; CI runs the check on `main` only and would have failed there.
- **Correction:** After a change to compile flags or to a file every test build includes, run `python3 tests/mutation/mutation_check.py` in full. A planted bug keeps every name in use, for example with `&& false`.
- **Context:** `tests/mutation/mutation_check.py` and the build flags of `utests`.

### A planted bug is compiled with every test file before it is committed
- **Pattern:** Planted bugs `w682` and `w799` were compiled with `tests/cxx11/instantiation.cpp` and with the one test that finds them. Another test file could not compile them: one defines `min` as a macro, one has comparators that cannot be made by default. `w682` made a full check of seven hours fail.
- **Correction:** Compile each new planted bug with every file of `tests/unit_test/`, for which `-fsyntax-only` is enough. A replacement writes `(std::numeric_limits<T>::min)()`, as the headers do. `TODO.md` holds the item for an option of the script.
- **Context:** `tests/mutation/mutation_check.py`.

### A test for a result field covers every producer and every outcome
- **Pattern:** The fix for `total_cost` with `BfsStrategy` and `DfsStrategy` added a comparison of `total_cost` with the returned path for those two strategies only. A check the next day found the same comparison missing for `AStarStrategy`, and found that no test read `total_cost` from a result without a path: two planted bugs that report a cost there survived. The first defect had the same cause, a field that no test read for some strategies.
- **Correction:** When a test is added for a field of a result, list what produces the field (each strategy, each entry point) and each outcome (found, not found, stopped at a limit), and cover every combination. Plant a bug at every line that writes the field; planted bugs `y1` to `y5` do this for `total_cost`.
- **Context:** `tests/unit_test/search_reference_test.cpp` and `tests/mutation/mutation_check.py`.

### Code added to a template every search compiles needs no new operation of the cost type
- **Pattern:** Summing the path cost was first added inside `SearchContext::ReconstructPath`, behind a run-time test of a pointer. Every search compiles that function, so `DFS::Search`, which adds no costs, stopped compiling for a cost type without `operator+`. The diff review before the push found it; no test did.
- **Correction:** Put code that needs an operation of the cost type in a function that only its users call, so that the compiler instantiates it only for them. `TotalCostTest.ASearchThatReportsNoCostNeedsNoAddition` compiles the path-only searches for a cost type that cannot be added; extend it when a search gains shared code.
- **Context:** `include/graph/search/search_context.hpp`, `include/graph/search/search_algorithm.hpp` and every header that takes the cost type as a template parameter.

### A finding that says "no doc states this" is checked against the ADRs first
- **Pattern:** `TODO.md` recorded that no doc states what the g cost holds after `DFS::Search`, and the fix was recommended and approved on that basis. ADR 0004 already recorded that `DFS` leaves no costs. The recommendation would have reversed an accepted decision without naming it.
- **Correction:** Before recording that a behaviour is undocumented or undecided, search `docs/adr/` and `docs/design/` for the function and the field. A finding names the record it contradicts, or says which search found none.
- **Context:** `TODO.md` findings and any recommendation built on one.

### A structure that reads its bookkeeping from memory it does not own checks it, and is tested with a caller's code that throws
- **Pattern:** The open list's slot numbers moved from a map inside the queue into each vertex's search info. A comparator that threw during a sift left a number behind, and the next search on that context wrote to the heap slot it named. ADR 0012 said an exception left the context clean; that sentence was written without a test of the path, and a review of the commit found the defect.
- **Correction:** When a container keeps state outside itself, it validates what it reads against its own record before using it. A change of that kind gets a test in which the caller's comparator or cost type throws at every point of an operation in turn, and the object is used again afterwards. A sentence about what an exception leaves behind is written after that test has run.
- **Context:** `DynamicPriorityQueue`, `SearchContext` and any template that calls a caller's comparator, indexer or cost type. `SearchVariantsTest.AContextIsUsableAfterAComparatorThrew` is the test for the open list.

### A change to a public template's parameter list is compiled against the ways a caller can name the template
- **Pattern:** `DynamicPriorityQueue` gained a fourth template parameter with a default. The pull request said existing uses of the queue were unchanged, on the strength of the default alone. A forward declaration with three template parameters no longer compiles, and neither does the queue passed as a three-parameter template template argument under C++11 or C++14. The release preparation for 3.6.0 found both.
- **Correction:** Before a doc says a template change leaves callers unchanged, compile a declaration with the old argument count, a forward declaration with the old parameter list, and the template passed as a template template argument, under C++11 and C++17. The changelog names each one that fails.
- **Context:** Every class template in `include/graph/` that a caller can name, and its changelog entry.

### A stated exception guarantee is tested by making an allocation fail
- **Pattern:** The comments of `Graph` and `Tree` promised that a failed `AddEdge` leaves the structure unchanged. No test made an allocation fail, and four functions left a vertex or half an edge behind. The review for 4.0.0 found it by reading.
- **Correction:** A function whose comment says what it leaves when it fails gets a test that fails each of its allocations in turn and compares the structure with what it was. `FailEachAllocationOf` in `tests/unit_test/search_allocation_test.cpp` does this.
- **Context:** Every function of `Graph`, `Tree` and `SearchContext` that documents a guarantee. The check is the `AllocationFailureTest` suite of `allocation_tests`.

### A model test queries the structure in the states its operations pass through
- **Pattern:** The model test of `Tree` checked the tree after each operation, and never asked for a parent or a depth while a branch was detached from the root. `GetParentVertex` read an empty list for the top of such a branch, which is undefined behaviour, through several releases.
- **Correction:** When an operation can leave a structure in a state that is valid but unusual, such as a tree with a detached branch, the model test runs every query in that state too.
- **Context:** `tests/unit_test/tree_model_test.cpp` and `graph_model_test.cpp`.

### A figure in a doc names the measurement it comes from
- **Pattern:** `docs/design/thread_safety.md`, `docs/guides/performance.md` and `README.md` gave speedups, typical times, memory sizes and a "35% faster". No measurement in the repository gave any of them, and they stood through several releases.
- **Correction:** A number in a doc cites the program, the build and the date that produced it, as ADR 0012 does. A number with no such source is not written; the doc names the program that would measure it.
- **Context:** Every doc under `docs/` and `README.md`. A reviewer greps a doc for digits followed by `x`, `%`, `ms` or `MB`.

### A header is compiled alone and after a program's own names
- **Pattern:** `attributes.hpp` used `std::vector` without including it and compiled only after another header. `default_indexer.hpp` declared `void_t` in the global namespace, which broke a program that had its own.
- **Correction:** Held by two checks: the `headers_alone` build target compiles each public header as the only include of a file, and `header_hygiene_test.cpp` includes every header after a global `void_t` of its own. An include alone compiles no template in full: `search_context.hpp` passed the first check for six review rounds while a file that made a `SearchContext` from it alone did not compile. So `headers_alone` also builds one file for each header that can be used without another, which uses what the header declares.
- **Context:** Every file under `include/graph/`. A new header needs no registration for the include check; add it to the include list of `header_hygiene_test.cpp`, and give it a `tests/headers_alone/use_*.cpp` if its templates can be used without another header.

### A doc names only files and counts the repository holds
- **Pattern:** `docs/guides/performance.md` described three scripts, a program and a class that were never in the repository, through several releases. `docs/design/priority_queue.md` and `docs/design/testing.md` gave counts of planted bugs that went stale the next time a bug was planted.
- **Correction:** A file, script or program named in a doc is checked with `git ls-files` when the sentence is written or reviewed. A count that a file in the repository already holds is not copied into a doc; a measured count carries its date.
- **Context:** Every doc under `docs/` and `README.md`. `TODO.md` holds the check that would enforce the first half.

### A stated precondition is tested at its boundary
- **Pattern:** The condition written for a cost comparator said `infinity()` is "not smaller than" any path cost. That allowed a path cost equal to `infinity()`, which a search does not find. No test sat at either side of the boundary.
- **Correction:** When a comment or a doc states a domain, a test holds the last value inside it, and the wording is read for whether it includes or excludes the boundary value.
- **Context:** Preconditions of the searches and containers; `SearchVariantsTest.APathOneBelowInfinityIsFound` is the test for this one.

### A search is tested with a cost type narrower than `int`
- **Pattern:** `AStarStrategy` passed `new_g_cost + h_cost` to `SetFCost`, which deduces its type from the argument. For `short` or `uint8_t` the sum is an `int`, so the f cost went to another store and A* returned paths that were not shortest. Every test used `double`, `int` or a class, for which the sum has the cost type.
- **Correction:** The library's own calls give a cost setter a value of the cost type: a variable, or `Transition{}`. Never a sum, whose type may be wider. The search tests run each weighted search with `short` and `uint16_t` against the reference, and with the one-byte types on a small graph.
- **Context:** `include/graph/search/` and `tests/unit_test/search_variants_test.cpp`. Question Q11 of [ADR 0017](adr/0017-release-4-takes-the-recommended-answer-to-each-interface-question.md) removed the deduction itself.

### A doc defect is searched for as a class, in every doc
- **Pattern:** The fourth review found sketches that paired a graph of a custom cost type with a `SearchContext` of the default one. The correction fixed the sites the review listed, and the fifth review found the same defect in `docs/design/thread_safety.md`.
- **Correction:** Before closing a doc finding, search every doc for the pattern behind it, with a script where the pattern allows one, and state in the round report what the search covered. Search for the claim and not for its wording, and read the comment of each public function that calls the one the finding is about: round 93 corrected "has a parent" in the private functions of `BFS` and `DFS`, and round 94 found it in the public ones.
- **Context:** `docs/`, `README.md`, `CHANGELOG.md`, `sample/` and the comments of the headers: a sample and a comment are read as docs. Round 79 moved the context of a thread inside the `try` block in seven files and did not search the headers, where the next round found the same example. The eighth round replaced the hash ids of the examples and did not search `sample/`, where the ninth round found two more. The `TODO.md` item on compiling the fragments would hold this for defects a compiler sees.

### A test of an instruction in the docs does what the instruction says, to the letter
- **Pattern:** The README told a project to set `GRAPH_INSTALL` to `ON` before `add_subdirectory`. The package test wrote the value into the cache by force, which worked, and passed. `set(GRAPH_INSTALL ON)`, which is what a reader writes, installed nothing: under the CMake policies the library's file selects, `option()` discards a plain variable. The seventh review round found it.
- **Correction:** A test that covers a documented way of using the library uses the form the doc gives and no stronger one. Where the doc gives no exact form, the doc is completed first and the test follows it.
- **Context:** `tests/package/`, `README.md`, and any test written to hold a sentence of the docs. The same package test once passed on a build folder left by an earlier run; each of its builds now starts in an empty folder (`package_clean*` in `tests/CMakeLists.txt`).

### The description of a planted bug says what its replacement does
- **Pattern:** Planted bug `l10` was described as "the timeout is ignored". Its replacement set every timeout to 0, which stops every limited search after its start: the opposite. No planted bug held a timeout that is really ignored. Three other descriptions named a bug other than the one planted. The ninth review round found them by reading each replacement against the code.
- **Correction:** When adding a planted bug, read the replacement in the code it lands in and write what the changed code does. Where the described bug and the planted one differ, plant the described one.
- **Context:** `tests/mutation/mutation_check.py`.

### A test of a period asks the counts that tell it from its divisors
- **Pattern:** The test of "the clock is read every hundredth expansion" asked the counts 2, 100, 101, 102 and 200. A period of 2, 4, 5, 10, 20, 25 or 50 answers those alike, so a clock read at every second expansion passed the suite.
- **Correction:** A test of a period, a stride or a modulus asks every count of one full period, or at least one count that each smaller candidate would answer differently, and a planted bug changes the period itself.
- **Context:** `SearchBudget::kClockPeriod`, and any constant a test can only see through a remainder.

### Each commit of a split change is parsed or built on its own
- **Pattern:** A change to `tests/mutation/mutation_check.py` was split into three commits by staging hunks of a zero-context diff. Two of the commits held a script whose list closed before its last entries. The last commit was right, so the checks of the working tree passed.
- **Correction:** Split a file across commits by writing each intermediate version whole, and parse or build the file as each commit has it (`git show <commit>:<file>`) before pushing.
- **Context:** Any file split across commits; found before the push, so no pushed commit was affected.

### A test that something does not depend on X varies X, and checks that it varied
- **Pattern:** `DeterminismTest.HashIndependence` was written to find a search that follows the order of the vertex table. It ran one search 500 times on one graph object, whose table never changes, on a chain with one path. No defect of that kind could fail it. The tenth review round found it by reading.
- **Correction:** Build the thing twice so that X differs, here the insertion order and the bucket count, assert that X does differ, and choose an input with several right answers. Show the test fails with a planted bug that makes the result depend on X.
- **Context:** `tests/unit_test/determinism_test.cpp`; planted bug `w101`. The same holds for a test of independence from thread timing, allocation addresses or iteration order.

### A public function has a test that fails when its body does nothing
- **Pattern:** Five public functions could be emptied or made to return a wrong value with every test passing: `SearchContext::Reserve()`, `Graph::reserve()`, `SearchContext::ResetNodesExpanded()`, `Graph::GetVertexSafe()` for a vertex that exists, and `AttributeMap::IsEmpty()`. Each was called by a test, or tested on its throwing path only. The one assertion on a capacity compared it with 1.
- **Correction:** When adding or reviewing a public function, plant an empty body or a wrong return value and see a test fail. A function whose effect is capacity is tested by counting allocations. `TODO.md` holds the item for a check that lists the functions no planted bug touches.
- **Context:** `include/graph/`; planted bugs `w93` to `w99`.

### The replacement of a planted bug has defined behaviour
- **Pattern:** Planted bug `t12` removed a test for an empty list, so the code read the first element of an empty `std::list`. With libstdc++ that read gives a null pointer. The bug was found while the next line dereferenced the pointer and crashed. A later change made the function return the pointer, null became the right answer, and the planted bug passed every test. Two full runs were stopped before they reached it; the third found it.
- **Correction:** A planted bug replaces right code with code that gives a wrong result by defined behaviour. When the check reports `killed: crashed`, find what crashes and whether the language promises it. After changing a function, run the planted bugs of that function with `--only`, not only the new ones. `TODO.md` holds the items for the planted bugs that are still found only by behaviour the language does not define, and for an option that runs the planted bugs of changed files.
- **Context:** `tests/mutation/mutation_check.py`; the check for stale planted bugs sees only that the text to replace is still present.

### A check made once in every N steps names the work between two steps
- **Pattern:** Every search asked its limits once before each expansion, and the docs gave the bound "the time 100 expansions take". For `DFS` the work between two expansions has no bound: on its way back from a branch it passes over every edge to a vertex it has reached. A search with a timeout of 1 ms ran 52 ms and reported no limit. The tests of the limit ran on a clock the test sets, at the counts the loop passes, so none could see work that happens between two questions. The fix then called the other three searches bounded, by counting from one question to the next. The clock is read at one question in 100, and a probe ran each of them 30 ms past a timeout of 1 ms.
- **Correction:** For a loop that checks a limit periodically, write down what the loop can do between two checks and show that it is bounded, for each loop that shares the check. Count from one reading of the clock to the next, not from one question to the next. Test the bound with an input built to put the most work between two readings, and with time that passes there. Run a probe on such an input before a doc states the bound.
- **Context:** `traversal::SearchBudget` and the loops of `SearchAlgorithm`, `BFS` and `DFS`; [ADR 0022](adr/0022-every-search-reads-the-clock-by-its-edges-as-well-as-by-its-expansions.md). `DfsTimeoutTest`, `BfsTimeoutTest` and `ShortestPathTimeoutTest` are the tests.

### A test that fails by a crash makes the crash certain
- **Pattern:** `QueriesOfADeepTreeDoNotOverflowTheCallStack` was to fail by a call-stack overflow. At `-O3` the recursive query it guards against fits the default stack of 8 MiB for 300,000 levels, so the test passed with the recursion planted, and the mutation check reported the planted bug as found only because another test crashed. Three more tests read a wrong result and crashed on the statement after it, so the check reported a crash and not the expectation that failed.
- **Correction:** A test whose failure is a crash sets the resource that runs out, such as a thread with a call stack of a stated size, and is run with the defect planted at `-O0` and at the optimization of the release build. A test uses `ASSERT_` before a statement that is undefined when the assertion fails. When the mutation check reports "crashed", run the tests again without the one that crashed to see whether any reads the wrong result. `TODO.md` holds the item for the planted bugs still found only this way.
- **Context:** C++ unit tests; `tests/mutation/mutation_check.py`.

### A cost of a few percent is measured on an idle machine

- **Pattern:** The cost of the edge count of ADR 0022 was measured while the mutation check used six cores. The smallest times spread by more than the cost, and the record said "no slowdown shows". The same programs on the idle machine showed 1 to 2% for `Dijkstra` and `AStar` with a timeout.
- **Correction:** Stop the long checks the session started before a measurement that a decision depends on, and state the load in the record. Give the spread between runs of one program beside the difference. A difference inside the spread is "not measured", not "none".
- **Context:** `tests/benchmark/search_bench.cpp` and every figure an ADR or the changelog states.

### A test for a compiler mode is run with the fix removed, in the build that CTest uses

- **Pattern:** The test of a sum evaluated in a wider format was first built with `-mfpmath=387` alone. It failed on the code before the fix and passed after it. The planted bug that removes the fix survived: under a strict `-std=c++17` GCC 13 rounds a sum at an assignment, so the build never reached the case the fix is for.
- **Correction:** A test that depends on compiler flags gets its planted bug in the same change, and the mutation check runs the program. A test that fails before a fix is not yet shown to fail without the fix.
- **Context:** `tests/x87/`, `tests/mutation/mutation_check.py`, and any test built with flags of its own.

### A search that proves an absence is not cut short

- **Pattern:** Before a test specialised `CostTraits<short>`, the agent searched the tests for another use of `short` as a cost and piped the result through `head`. The lines shown were other matches, the one that mattered was cut, and the comment "short is the cost type of no other test" went into the code. `utests` then broke the one-definition rule and failed in every unoptimised build.
- **Correction:** A search whose result is "nothing else uses it" prints a count, or every match. A change that specialises a template of the library in a test is built and run without optimization before it is committed: the optimised build inlines the function and hides the second definition.
- **Context:** `tests/unit_test/`, where every file but `search_allocation_test.cpp` is linked into `utests`; any claim that a name or a type is used nowhere else.

### A recommendation's deciding claim is probed at its extremes before it goes to the owner

- **Pattern:** ADR 0023 recommended accepting every negative and infinite heuristic value, on the claim that such a value gives a right path. The agent had probed one negative value, -1, and positive infinity. The next review probed -1e17 and negative infinity, which give wrong paths, and the recommendation had to change after the owner had been shown it.
- **Correction:** Before a recommendation goes to the owner, the claim that decides it is tested over the range of the values it speaks of: the smallest, the largest, both signs, the infinities and NaN, not one convenient value. A proposed ADR gets its facts checked by a reviewer before the question is put, where the session can wait for one.
- **Context:** Any decision record whose recommendation rests on "values of this kind are harmless".

### A helper called with a caller's type is called with its namespace

- **Pattern:** Round 18 fixed `get_ptr()` to take an address with `std::addressof`, and searched the headers for other addresses taken with `&`. It did not ask what else a caller's type can redirect. The call to `get_ptr()` itself had no namespace, and neither had two cost checks, so a function of the same name beside the caller's type was called in their place. The next review found it.
- **Correction:** A fix for one way a caller's type reaches into the library is followed by a search for the others: a call without a namespace, an operator the type may overload, a macro of the platform. A new helper function at namespace scope that takes a state or a cost gets a function of the same name in `tests/unit_test/caller_namespace_test.cpp`, which fails if the library calls it.
- **Context:** Every header under `include/graph/`; any function template whose argument has a type the caller chose.

### A new compile-time check is tried on the forms that compiled before

- **Pattern:** Round 19 added a `static_assert` to `Graph` that the indexer is a class with a default constructor, to refuse a pointer to a function. The whole test suite passed. The next review found that it also refused a valid indexer: a class nested in the class that holds the graph, with a member that has an initial value, for which the trait is not yet known at that point. A union was refused too.
- **Correction:** A check that refuses a type names the one thing that fails, here a pointer, and asks nothing more. Before it is committed it is compiled against the shapes a caller's type takes: nested in the class that uses it, a union, a `final` class, a class with a private constructor. `StateIndexerTest` holds these four for an indexer. The same holds for a fix that changes what a template asks of a type: round 20 made `DynamicPriorityQueue::Pop()` copy the root of an element whose move can throw, and an element that cannot be copied stopped compiling until the next review. Round 21 did it twice more. Its new test of a state's member `id` sat in a trait outside `DefaultIndexer`, so a private member that names the indexer a friend was no longer found. Its alignment check refused a program whose own `operator new` aligns. Round 22 did it again: it merged the call operators of `DefaultIndexer` into one, and a state derived from `std::shared_ptr` and a call that names its template argument stopped compiling. Before such a change is committed, a set of the shapes a caller's type takes, each with the ways a caller writes the call, is built against the last release tag and against the change, and every difference is read. For `DefaultIndexer` the tests of `DefaultIndexerTest` and `StateIndexerTest` hold the shapes found so far.
- **Context:** Any `static_assert` or `enable_if` on a template parameter in `include/graph/`.

### A test of a member is written where the member is read

- **Pattern:** `DefaultIndexer` found out in one template whether a state has a member `id`, and read the member in another. Three times the two disagreed: by name where the read needed a value, through a `const` state where the read used a state that is not `const`, and outside the class where the read had a friend's access. A fourth time the test of `GetId()` was moved to a new helper class to build with GCC 11, and a state that had made the old trait a friend lost its `GetId()` without a warning. The rewrite after that lost the base class `std::true_type`.
- **Correction:** The function that reads the member is declared with the expression it returns, as its trailing return type, and overloads of different rank choose between the members. What is found is then what is read, with the same access and the same `const`. A public trait keeps its form, because a program derives from it, specializes it or makes it a friend: where a compiler needs another way to ask it, a new helper asks it, and the trait stays as the last release had it.
- **Context:** Any detection of a member of a caller's type in `include/graph/`.

### A test run is judged by its exit status

- **Pattern:** The agent read the last line of a GoogleTest run, "PASSED 744 tests", as a pass. One test had failed: GoogleTest prints the failed tests on other lines, and `tail -1` of the brief output showed only the count of those that passed. The mutation check found it, because its unchanged run failed.
- **Correction:** A test program's exit status decides, or a search of its output for "FAILED". A count of passed tests says nothing about the others.
- **Context:** Every run of `utests`, `allocation_tests` and `ctest` whose output is cut down before it is read.

### A change to how the tests are built is followed by a full mutation run

- **Pattern:** Two test files were given `-Werror`, and later a test got a cost type that has a comparator and no `operator<`. Thirteen planted bugs then no longer compiled: ten left a parameter or a variable unused, one let the compiler prove an out-of-bounds read, and two dropped the comparator that the new test needs. Between full runs the agent ran only the planted bugs each change touched, so twelve commits went by before a full run reported the thirteen as "no longer apply". Later a test got a cost type without a default value, and one planted bug that returns `Transition{}` stopped compiling.
- **Correction:** After a change to the flags of a test file, to `tests/CMakeLists.txt`, or to a test that every search entry point compiles against, and after a test gets a state, cost or indexer type of its own, the full mutation run comes before the next change, not at the next push. `docs/design/testing.md` says how a planted bug is written so that it still compiles; `tests/mutation/mutation_check.py` now prints why one does not. A cost type of a test has a default value, an `operator<` and an `operator+`, unless the test is about one that is missing.
- **Context:** `tests/mutation/mutation_check.py` and the test build of this project.

### A member of a class template whose body fits some types only is a template itself

- **Pattern:** Round 28 gave `AStarStrategy::HeuristicValue()` overloads picked by a tag argument, one for each kind of cost type and returned type. They were ordinary members, so `template class AStarStrategy<...>` compiled all of them and failed for a cost of a class type. Every test passed, because a test only calls the overload its types pick.
- **Correction:** An overload that compiles for some template arguments only is a member template. `tests/cxx11/instantiation.cpp` instantiates the class explicitly, once for each overload. Round 66 found the same mistake in `SearchStrategy`, the base class of the strategies, which that file did not name: a new class template gets its lines there, one for an arithmetic cost and one for a cost of a class type.
- **Context:** Tag dispatch inside a class template in `include/graph/`.

### Why a test passes without its fix is found by a probe before it is written down

- **Pattern:** In round 28 the x87 test of a heuristic value passed with the fix removed. The agent rewrote the test and built the program in the GNU dialect in one step, and then wrote in four places that the dialect is what keeps the wider value. The cause was the other change: the heuristic was a function called through a pointer, whose result is already a `double`. Round 29 found the four statements untrue.
- **Correction:** Change one thing, run the planted bug, and state as the cause only what that run showed.
- **Context:** Any test written for a fix, and the comments that explain its build flags.

### A check names the types it takes, where the compiler's traits answer by dialect

- **Pattern:** The cost checks chose their code by `std::is_arithmetic`, `std::is_floating_point` and `std::is_integral`, and then called `std::isinf()` and `std::numeric_limits`. For `__float128` and `_Float128` of GCC the traits and those functions disagree, and the traits change with `-std=gnu++` against `-std=c++`. Rounds 28, 29 and 30 each found one more such type, and each fix was a patch for that type.
- **Correction:** A check lists the types it is written for, as `cost_checks::IsCheckedNumber` does ([ADR 0026](adr/0026-the-arithmetic-cost-types-are-the-standard-floating-types-and-the-integer-types.md)). When a second review round finds the same kind of defect in a fix, replace the rule the fixes patch.
- **Context:** Type classification in `include/graph/impl/`, and any fix a later round reopens.

### A commit is built by every compiler CI uses before it waits for a long local check

- **Pattern:** The branch was pushed only after a full local run, which takes hours, so 38 commits went unpushed and CI's Clang job built none of them. Two of them added tests that read the overflow flag of the floating-point environment. Clang raises that flag where GCC does not, and the job failed on the first push.
- **Correction:** The Clang build runs locally before a push, in a container with the compiler of CI's runner, as [Testing](design/testing.md#running-the-tests) says. A statement about what a compiler does with floating-point flags or traps names the compiler and the option it holds under.
- **Context:** Any change to `include/graph/` or `tests/`; statements about the floating-point environment in headers and docs.

### A function asks a type what it can do; a class does not

- **Pattern:** To copy a cost with a deleted move constructor, `Graph` gained a member alias that asked `std::is_move_constructible<Transition>`. A class-scope use needs the complete type where the class is named, so a class that held a `Graph` of a cost defined below it stopped compiling. [ADR 0024](adr/0024-a-type-aligned-beyond-max-align-is-refused-before-cxx17.md) had rejected a class-scope check for this reason eleven rounds earlier. The fix also chose between a move and a const copy, which left out a third kind of type.
- **Correction:** Pass the caller's own object on by reference and let the last function copy it, so no trait is asked. Where a trait is needed, ask it inside a function template. `CostThatIsIncompleteTest` and `CostThatIsCopiedOnlyTest` in `tests/unit_test/graph_mod_test.cpp` hold both.
- **Context:** Any member of `Graph`, `Tree`, `SearchContext` or a strategy that depends on a property of `State` or `Transition`.

### A fix that changes a public declaration is checked against the ADRs first

- **Pattern:** To make an explicit instantiation of `SearchContext` compile for an unusual cost type, a fix of review round 33 merged the cost getters into templates with a default type. [ADR 0017](adr/0017-release-4-takes-the-recommended-answer-to-each-interface-question.md), Q11, decided by the owner, says those getters are not templates. The fix went in without a superseding record, and the next review round found the contradiction.
- **Correction:** Before a fix changes the declaration of a public member, search `docs/adr/` for the member's name. Where an accepted ADR decides the form, find another fix, or write a superseding ADR with `Status: Proposed` and leave the code.
- **Context:** Any fix in a public header of this library, however small the caller-visible change looks.

### A fix of a template is tried with a policy of the caller's own

- **Pattern:** Review round 34 rewrote the copy assignment of `DynamicPriorityQueue` to build a copy of the position store and move it into place. The move keeps the slot numbers where they are only for a store that has a move of its own. The tests used the two stores of the library, and the reviewer's notes said a store of the caller's own was not reached. With one that is copied where it is moved, the queue wrote to freed memory, which 3.7.0 did not.
- **Correction:** A change to code that uses a template parameter the caller may supply is tested with a type of the caller's own that does the least the docs ask of it. `StoreThatIsCopied` in `tests/unit_test/priority_queue_test.cpp` is that type for a position store. The next round's fix failed the same way: `ItemIndexer GetItemIndex{};` gave a pointer a value and refused aggregates with a protected base constructor, which `ItemIndexer GetItemIndex;` makes. A change that one kind of type needs is made for that kind only, as `queue_detail::Held` does for pointers. Where the code relies on more than the docs ask, the header and the design note state the requirement.
- **Context:** `Positions`, `Comparator` and `ItemIndexer` of the queue; `StateIndexer`, strategies and heuristics elsewhere in `include/graph/`.

### A statement on a search is checked for a strategy of the caller's

- **Pattern:** Review rounds 89, 90, 91 and 93 each found a statement that holds for `Dijkstra`, `AStar`, `BFS` and `DFS` and was made for every search: that a hook is given a goal, that an absent goal ends a search at once, that a goal which was not found cannot be reached, which round 91 corrected for the edges a strategy passes over and not for its stop condition. `SearchAlgorithm` takes a goal of `vertex_end()`, and a strategy of the caller's may pass over edges or end a search elsewhere.
- **Correction:** A statement on goals, paths, limits or costs is run with a goal of `vertex_end()`, with a strategy that relaxes only some edges, and with one that has a stop condition of its own, before it is committed. Where it does not hold for them, it names the classes it holds for.
- **Context:** The comments in `include/graph/search/`, `docs/design/api.md`, `docs/design/search_algorithms.md`, the guides and `CHANGELOG.md`.

### A correction says less, not more

- **Pattern:** In rounds 95 to 98, five statements that a reviewer found untrue were the agent's corrections of the round before. A sentence that promised too much was replaced by one that described the behaviour in full: what a move does to a reference, how many costs a search makes, when a queue allocates. Each full description missed a case.
- **Correction:** State what a caller may rely on, and leave out what happens beside it. Prefer the rule that is true without exceptions, even if it promises less than the code does: "valid until the object is moved from" in place of where the value goes. If a sentence needs an exception, look for the weaker sentence that needs none.
- **Context:** Corrections of headers and docs.

### A statement that was corrected twice is left in one place

- **Pattern:** What a push and a search allocate was stated in two headers, three pages, `CHANGELOG.md` and three ADRs, in other words each time. Rounds 95, 96 and 97 each found one of them untrue. Three of those sentences were corrections of the round before.
- **Correction:** When a statement is found wrong a second time, choose the page that owns it, take the statement out of the others, and leave a link or a pointer. Then run a program for each case the page names, and for a new, a filled and an empty object.
- **Context:** Bounds, guarantees and costs, in headers and docs.

### A test of a structure is larger than any size a defect depends on

- **Pattern:** In rounds 82 to 96, reviewers planted changes that take effect only past some size: a walk that ends after 1,500 vertices, a heap put in order for its first 1,000 slots, a clock that is no longer read after 300 expansions. Tests with 1,000 or 1,500 elements passed. Each correction went a little past the size that was found, and the next round went past that.
- **Correction:** Give each walk, count, copy and listing one test with 70,000 elements, more than 16 bits count, in one shape that makes it long and one that makes it wide. Where the size would take time, test the function that decides with the numbers alone, as `SearchBudgetTest` does with a clock it sets.
- **Context:** `tests/unit_test/`, for graphs, trees, contexts, queues and searches.

### Three findings about one kind of caller are one missing rule

- **Pattern:** Rounds 93, 94 and 95 each found a statement on `SearchAlgorithm` that fails for a strategy whose functions change the parent or the checked mark of a vertex. Rounds 93 and 94 corrected the sentence that was found. No page said that those fields are the search's own.
- **Correction:** When a second finding is about the same kind of caller, look for the rule that nothing states, and state it once where that caller reads first. Name what no longer holds without it, and let the other sentences point there. Then hold the rule against the implementations the library itself has: the first form of this one forbade what `DijkstraStrategy` does.
- **Context:** `include/graph/search/search_strategy.hpp`, and any interface that hands its own state to a caller's function.

### A statement on a refused value names the build that does not refuse it

- **Pattern:** The headers, the changelog and the migration guide said that a search throws for NaN and infinity "in every build". Two review rounds corrected the guide: with `-ffinite-math-only`, which `-ffast-math` includes, the compiler removes the tests. The same words stayed in eight other places, two of them ADRs, and round 93 found them.
- **Correction:** "In every build" is not written of a test for NaN or infinity. The sentence says "with and without `NDEBUG`", and the class or page points to the section of `docs/guides/advanced_features.md` that names the build. After such a correction, `grep` the phrase itself over `include/`, `docs/`, `README.md` and `CHANGELOG.md`.
- **Context:** Checks of an edge cost, a path cost and a heuristic value.

### A sentence added to a doc is checked against the function's body

- **Pattern:** Review round 39 found functions missing from `docs/design/api.md`. The fix listed them, and said that `SearchContext::GetGCost()` throws for a vertex without an entry, because the function listed above it does. It returns infinity. The next review round found the sentence. The same happened in rounds 83, 85 and 86, with sentences on the memory of a cleared queue, on when a flag turns false, and on the copy of a context, which has none.
- **Correction:** Each sentence a doc fix adds on a return value, an exception or a cost is run in a probe before the commit, with the headers of the last release too where the sentence is about them. Reading the body is not enough. The behaviour of a neighbour with a like name is no evidence.
- **Context:** `docs/design/api.md`, the header comments, `CHANGELOG.md` and the migration guide.

### A list of conditions that a doc calls enough is tried on every small case

- **Pattern:** The guide listed what a search needs of a comparator. Review round 43 found a cost type that met the list and got a path that was not the cheapest. The fix added one condition, checked against that one cost type. Round 44 enumerated every addition and order on three values, and found two that met the longer list and still failed: the condition passed over costs that tie. The guide's own example type broke it too, by rounding.
- **Correction:** Where a doc says what is enough for a result, a test enumerates the small cases that meet the text as it is written, and compares each with an exhaustive answer. `tests/unit_test/cost_order_test.cpp` does this for the conditions on a cost type. The page's own examples are put through the same conditions. The first test of this kind for A* could not fail: on a finite set of costs the conditions make every path tie. Such a test counts the cases in which a wrong answer was possible, and is run against a planted fault before it is committed.
- **Context:** Conditions on costs, comparators and heuristics; any "a search needs" or "is enough" in the docs and headers.

### The oldest compiler that CI uses runs before a push

- **Pattern:** A test held a `SearchContext` of an incomplete cost type in a class. GCC 13 and Clang 18 compile it. GCC 11 does not, since its `std::unordered_map` needs the complete type. Every check before the push used the two newer compilers, and CI's Ubuntu 22.04 jobs failed.
- **Correction:** Build and run the whole suite in a container of the oldest system that CI builds on, with that system's own compiler, before each push: `ubuntu:22.04` with `g++` and `cmake`.
- **Context:** `.github/workflows/ci.yml` and any test of what a compiler accepts.

### A moved call to a caller's function keeps the kind of its arguments

- **Pattern:** Two changes made the library call a caller's function in another way than before. A helper took a cost as `const`, and an `operator+` without `const` no longer compiled. A new check gave a comparator two temporaries, and one that takes a deduced reference no longer compiled. Every test used a type that takes both.
- **Correction:** Where a change moves or adds a call to an operator, a comparator, a heuristic or an indexer, compare each argument, and the object itself, with the calls of the last release: `const` or not, with a name or a temporary. Add a test with the least type that the old call took. `tests/unit_test/cost_order_test.cpp` has them for `operator+`, comparators and `infinity()`. The first fix of the comparator covered one form of it and broke a form of `infinity()`: try a fix on every combination of the forms, against the last release, before the commit.
- **Context:** Templates in `include/graph/` that take a caller's type.

### Advice in a doc is followed on a bad day before it is written

- **Pattern:** The migration guide told a caller to pass `deadline - now` as a timeout. A deadline that had passed gave a search without a limit. The first correction, a test for a negative number, failed for unsigned time stamps. The examples of searches in threads let an exception end the program, and three sketches followed a null pointer for a state that is not in the graph. Each example had been compiled, and tried only with good input. The correction for a slow writer then lost a change when there were two writers.
- **Correction:** Try each recommended call and each example with input that is late, empty, absent, zero, negative, unsigned, NaN, thrown out of and as large as a real map, and called again, from its own callback and from two threads at once, before the doc is committed. Where one example fails, look for the same fault in every doc and sample.
- **Context:** `README.md`, `docs/`, `sample/` and the examples in header comments.

### A list of exceptions is not closed by the last one found

- **Pattern:** The docs said how far a search can run past its timeout. Three review rounds in a row each found one more thing that the bound left out: the rehash of the context's table, the growth of the open list, then the stack of `DFS`, the freeing of the containers and the rebuilding of the path. Each correction named the one just found and read as if it were the last. The list of arguments that a negative limit does not cover went the same way. So did the migration guide's list of programs that a function returning a count in place of a `bool` affects: it left out `ok &= f()`, which compiles and gives the opposite answer. A bound on `Clear()` was explained by the history of the queue, the most elements it had held, and missed the queue that was assigned the memory of another. A promise that something "allocates nothing" was corrected in round 95 for a cost whose copy allocates, and in round 96 for an element whose default constructor does.
- **Correction:** Find the rule that the found case belongs to, and state the rule. State a cost by what the object holds now, such as the size of its memory, and not by how it came to hold it. Where a list is needed, go through the code for every member of its kind first, and say what the list was made from. A promise on time or memory is on what the library does itself, and says that the types and functions of the program add theirs.
- **Context:** Bounds, guarantees and their exceptions, in headers and docs.

### A sketch is run against a reference, not only compiled
- **Pattern:** Two sketches of `docs/guides/examples.md` promised a cheapest path. Their ids put all states of one grid cell into one vertex, which keeps the first state. The edge costs came from the states left out and the heuristic read the state kept, so A* returned paths up to 1.5 times as dear as the cheapest. Earlier reviews had read these sketches and compiled them. The 73rd and 74th found this and a weighted heuristic that throws by running them.
- **Correction:** A sketch that states a property of its result is completed and run, its result is compared with a reference, and its inputs include states that share an id, dead ends and an absent goal. Where an id is coarser than the state, the costs are taken from the state the graph holds.
- **Context:** The code fragments of `docs/`, which `tests/docs/check_doc_snippets.py` does not compile.

### A corrected result is compared with the last release, and recorded

- **Pattern:** Review round 85 found that `SearchContext::IsMultiGoalSearch()` was false after a multi-goal search of `BFS` and `DFS`, and the fix made it true. The value had been false in 3.7.0 too, so the fix changed a result of the release, and neither the changelog nor the migration guide said so. The next round found that.
- **Correction:** A fix that changes what a public function returns is run against the headers of the last release first. Where the two differ, the same commit adds the row to `docs/guides/migrating_to_4.md` and the line to `CHANGELOG.md`.
- **Context:** Every fix of a review finding while a major release is prepared.

### An oracle for results does not show what a call costs

- **Pattern:** This branch gathered the search for an existing edge in one function, `FindEdgeById()`, which no longer asked first whether the destination is in the graph. Building a wide tree became quadratic: 5.5 s in place of 5 ms for 40,000 children of one vertex. The comparisons with 3.7.0 looked at results only, and rounds of review passed before one compared the times.
- **Correction:** A comparison with an earlier release also runs each public operation at two sizes, and compares the growth of its time and the number of its allocations. A test in `utests` then holds the reason for the cost and not a time, as `AbsentDestinationTest` does. `tests/benchmark/cost_growth_test.cpp` times twelve operations at two sizes; run `timing_tests` by hand after a change to one of them.
- **Context:** Every function of `Graph`, `Tree`, `SearchContext` and `DynamicPriorityQueue`; any change that moves a lookup into a shared function.
