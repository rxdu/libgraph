# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

The tags v3.1.0 to v3.7.0 were re-created on 2026-12-29, when the history after v3.0.1 was rewritten to correct commit messages. The files of each release are unchanged. A commit hash recorded before that date, of v3.1.0 or later, names a commit that is no longer on a branch.

## [4.0.0] - not yet released

Release 4.0.0 removes the interfaces that 3.x deprecated or labelled as legacy. [Migrating from 3.x to 4.0](docs/guides/migrating_to_4.md) gives the replacement of each.

### Removed
- **`BfsStrategy`, `DfsStrategy`, `MakeBfsStrategy` and `MakeDfsStrategy`.** `BFS` and `DFS` offer the searches they ran ([ADR 0007](docs/adr/0007-the-unused-search-strategies-are-deprecated.md), [ADR 0013](docs/adr/0013-bfs-and-dfs-offer-the-result-limit-and-multi-goal-searches.md)). `bfs.hpp` and `dfs.hpp` no longer include `search_algorithm.hpp` and `search_strategy.hpp`.
- **`Graph::GetTotalVertexNumber()` and `Graph::GetTotalEdgeNumber()`**, which 3.x marks `[[deprecated]]`. `GetVertexCount()` and `GetEdgeCount()` replace them and return `size_t`.
- **The aliases `BreadthFirstSearch` and `DepthFirstSearch`.** The classes are `BFS` and `DFS`.
- **The `use_legacy` argument of `SearchContext::SetParent` and `SearchContext::GetParent`.** Both now always use the parent a search keeps for a vertex. With `false` they kept it in a vertex attribute that no search reads.
- **The field-like members of `SearchVertexInfo`**: `is_checked`, `is_in_openlist`, `parent_id`, `g_cost`, `h_cost` and `f_cost`. `GetChecked()`, `SetGCost()` and the other functions of each field replace them. `sizeof(SearchVertexInfo)` goes from 152 to 56 bytes with `double` costs on x86-64 with g++ 13.3.
- **`Tree`'s public inheritance from `Graph`.** A `Tree` converts to no `Graph` that could change it, and a search takes `tree.AsGraph()`. `Tree::BaseType`, `Tree::TreeType` and `Tree::VertexMapType` go with it. See [ADR 0015](docs/adr/0015-a-tree-is-built-on-a-graph-and-is-not-one.md).
- **The `std::shared_ptr<Graph>` overloads of `Dijkstra`, `AStar`, `BFS` and `DFS`.** Pass the graph by reference (`*graph`) or by pointer (`graph.get()`).

- **`graph/impl/debug_checks.hpp` and the functions of namespace `xmotion::debug`.** A search throws in every build for each value their assertions looked at, so nothing the library does depends on `NDEBUG`, and no header includes `<cassert>`.
- **The compile definition `MINIMAL_PRINTOUT`**, which the CMake target passed to every project that linked it. No header reads it.
- **Public names that nothing in the library used**: `Graph::GetEdgeCountStd()`, `DynamicPriorityQueue::GetQueueElementNumber()`, the exception classes `SearchError`, `MemoryError` and `UnsupportedOperationError`, the aliases `Edge::GraphType` and `Vertex::GraphType`, and the three functions that wrote to standard output, `Edge::PrintEdge()`, `Vertex::PrintVertex()` and `DynamicPriorityQueue::PrintQueue()`. No library header includes `<iostream>` any more.
- **`SearchLimits(max_expansions, timeout_ms)`**, the constructor of two numbers. Its 0 meant "no limit" and would now mean zero, so a call stops compiling where it would have changed meaning. Use the factories, or assign the fields.

### Changed
- **The library leaves the settings of a project that adds it with `add_subdirectory` alone.** It forced the build type to `Release` in that project's cache, defined `BUILD_TESTING` as `OFF` before the project's own `include(CTest)`, and wrote its own CPack settings into the project's build. All three now happen only when the library is the project being built.
- **The search overloads without a `SearchContext` are no longer called legacy or unsafe for threads.** Each makes a context for the call, and concurrent calls on a graph that no thread changes are safe. The headers, `docs/design/api.md` and the README said otherwise.
- **`Graph::GetEdgeWeight()` throws `ElementNotFoundError` for an edge the graph does not hold.** It returned `Transition{}`, which for a number is the cost of an edge of cost 0. `HasEdge()` is the test. To look an edge up without an exception, call `FindVertex(from)` and, if the result is not `vertex_end()`, `FindEdge(to)` on it, which gives the vertex's `edge_end()` for an edge that is not there.
- **`Graph::AddEdgeWithResult()` and `Graph::AddUndirectedEdgeWithResult()` tell whether the edge is new, as `std::map::insert_or_assign` does.** Each now adds the vertices that are missing, as `AddEdge()` does, and returns `false` for an edge that was there, which takes the new cost. They returned `true` for such an edge, against their comments, and `false` for a missing vertex, which they did not add. `Tree::AddEdgeWithResult()` is unchanged: it returns whether the tree accepted the edge.
- **`RemoveUndirectedEdge()` of `Graph` and `Tree` returns the number of directed edges it removed**, as `std::map::erase` returns a count. `Graph`'s returned `true` only when it removed both directions, so it returned `false` after removing one. In a condition the result now means "something was removed"; a caller that needs both directions compares it with 2.
- **The vertex iterators follow the conventions of the standard.** `const_vertex_iterator::value_type` is `Vertex`, without `const`. A `vertex_iterator` that is itself `const` gives the vertex it points to, not a `const` vertex: `operator*` and `operator->` are `const` members. A `vertex_iterator` and a `const_vertex_iterator` compare with `==` and `!=` in either order.
- **`Graph::GetAllEdges()` on a `const` graph returns `const_edge_iterator`s, and `Tree::GetRootVertex()` on a `const` tree returns a `const_vertex_iterator`.** Both gave iterators through which a caller that held only a `const` reference could assign a cost or a state. A program that kept the result of either in a named non-const iterator type, or wrote through it, no longer compiles; `auto` keeps compiling.
- **A `Graph` or `Tree` whose state is an integer takes the default indexer only.** Such a state is its own vertex id: a function called with an integer takes it for an id. With an indexer of the caller's that returns another number, `HasVertex(7)`, `HasEdge(7, 8)` and `GetEdgeWeight(7, 8)` gave wrong answers, and `AddEdge()` added a second edge between two vertices. Such a graph now fails to compile, with a message that says so. Wrap the integer in a struct to give it another id.
- **`Dijkstra` and `AStar` throw `InvalidArgumentError` for an edge cost that is negative, NaN or infinite.** They returned a path that need not be the shortest, or no path, and reported nothing. For an infinite cost a build with assertions stopped the program and a build with `NDEBUG` passed over the edge ([ADR 0019](docs/adr/0019-dijkstra-and-a-star-refuse-an-edge-of-infinite-cost.md)). The check covers each edge out of a vertex the search expands, for an arithmetic cost type. A search stops at its goal and does not see every edge; `Graph::ValidateAllEdgeWeights()` does. A strategy of the caller's accepts every cost unless it defines `AcceptsEdgeCostImpl()`.
- **`AStar` throws `InvalidArgumentError` for a heuristic value that is negative, NaN or infinite, in every build.** A build with assertions stopped the program at such a value and a build with `NDEBUG` searched with it: a NaN or a large negative value could give a path that was not the shortest. The search checks each value it asks for, the start's included, and in `SearchMultiGoal` the value towards each goal. The check is for an arithmetic cost type, as the check of an edge cost is. A value of another arithmetic type is checked as the heuristic returns it, and the search also throws for one the cost type cannot hold, which was converted to another number or with undefined behaviour. Give a vertex that cannot reach the goal a large finite value ([ADR 0023](docs/adr/0023-a-heuristic-value-that-is-nan-negative-or-infinite-gets-one-rule-in-every-build.md)).
- **`Graph::ValidateEdgeWeight()` refuses a negative weight**, as its comment said. It takes the weight by const reference, and compiles for a cost type that is not arithmetic, which it does not check.
- **A vertex whose id is -1 is a vertex like any other.** A `SearchContext` kept -1 for "no parent" and "no start", so a search returned no path through that vertex, to it or from it. The context now keeps "none" apart from the id. `SearchVertexInfo::SetParent(-1)` therefore gives a vertex the parent -1, where it said "no parent"; `ClearParent()` says that now. The start of a search has no parent whatever its strategy wrote. After a search, the attribute `"parent_id"` of the start is not set, where it read -1.
- **`SearchContext::ReconstructPath()` returns an empty path for every vertex the last search did not reach.** On a context that held nothing for the vertex it threw `ElementNotFoundError`, and on a context whose earlier search had met the vertex it returned an empty path. A vertex is reached when it has a parent or is the start vertex. A context filled by hand without `SetStartVertexId()` no longer decides by looking for another vertex without a parent: there, a vertex without a parent is not reached. On such a context the parent links may end at a vertex the context holds nothing for, which then begins the path; it threw `DataCorruptionError` for a parent cycle when the context held fewer entries than the path has vertices.
- **`GetGCost()`, `GetHCost()` and `GetFCost()` of `SearchVertexInfo`, and `SearchContext::GetGCost(id)`, return the cost type of the context when no type is named.** The type defaulted to `double`, so on a context of `int` costs `info.GetGCost()` read 1.79769e+308 for a cost of 3. With a type named, `GetGCost<T>()` reads as before. The form with empty angle brackets, `GetGCost<>()`, no longer compiles.
- **`SetGCost()`, `SetHCost()`, `SetFCost()` and `SearchContext::SetGCost(id, cost)` take the cost type of the context and convert their argument.** `SetGCost(0)` on a context of `double` costs stored an attribute of type `int` and left the cost unset. A cost of another type is written by name: `info.SetAttribute("g_cost", value)`.
- **A limit of zero in `SearchLimits` is a limit.** 0 meant "no limit", so a caller that passed the time it had left got a search without a limit when that time reached 0. A limit that is not set now holds `SearchLimits::kNoLimit`, the largest `size_t`, and `MaxExpansions(0)`, `Timeout(0)` and a field assigned 0 stop the search after its start. A negative number is still converted to a very large limit, as in 3.x; the migration guide shows the call for a deadline that may have passed.
- **Every search expands its start vertex before it asks its limits.** `DFS` did so, `BFS` did so when the start was the goal, and `Dijkstra` and `AStar` asked first, so an `AStar` search from a start that was its goal could report a limit where `BFS` and `DFS` returned the path. A timeout is first checked after the start, and then once every 100 expansions.
- **Every search entry point that takes a graph pointer throws `InvalidArgumentError` for a null pointer.** `SearchAlgorithm::Search()` did; the entry points of `Dijkstra`, `AStar`, `BFS` and `DFS`, and the other three of `SearchAlgorithm`, returned an empty path, `false` or a result with `found == false`, which a caller could not tell from "no path". The context is reset before the exception. A start or goal that is not in the graph still gives the empty result.
- **Dijkstra and A\* throw `InvalidArgumentError` for a comparator that orders `CostTraits<Cost>::infinity()` before the cost of an empty path**, such as `std::greater`. Such a search returned "no path" for a path that exists. The check is one comparison at the start of each search. A search that cannot start, because its start or its goal is not in the graph or none of its goals is, returns its empty result as before.
- **For an arithmetic cost type, Dijkstra and A\* throw `InvalidArgumentError` when a path cost would reach or pass `CostTraits<Cost>::infinity()`, which is the largest finite value of the type unless the program specialises `CostTraits`.** For an integer type a signed sum was undefined behaviour, an unsigned sum wrapped and gave a wrong path, and a path that cost exactly the largest value was reported as no path. For a floating-point type such a path was reported as no path, and a build with assertions stopped the program at a sum that was infinite (Q26 of [ADR 0021](docs/adr/0021-the-release-of-4-takes-the-recommended-answer-to-four-questions.md)). The check forms no sum that overflows. It costs a few comparisons for each relaxed edge, and no difference shows in the time of a search.
- **The sum of a path cost and a heuristic value in A\* stops at the largest finite value of an arithmetic cost type.** For an integer type it was undefined behaviour when signed and wrapped when unsigned. For a floating-point type it was the IEEE infinity, and forming it raised the overflow of the floating-point environment.
- **`SearchContext::ReconstructPath()` with a path cost, and the results of `BFS` and `DFS`, throw `InvalidArgumentError` when the sum of the edge costs of the path leaves the range of an integer cost type.**
- **`AStar::SearchMultiGoal()` calls its heuristic.** The estimate of a vertex is the smallest of `heuristic(vertex, goal)` over the goals that are in the graph. The search took the heuristic and never called it, so it ran as `Dijkstra::SearchMultiGoal()` does. A heuristic that is not consistent now changes the path this search returns, as it does for `AStar::Search()`.
- **`DynamicPriorityQueue::Pop()` and `Peek()` throw `std::out_of_range` on an empty queue.** They returned a default-constructed element, which a caller could take for an element of the queue.
- **`Tree::AddRoot()` works whenever the tree has no root**, which includes a tree whose root `RemoveVertex()` removed. A state that names the top of a detached branch makes that vertex the root, and a new state becomes a root without children. A state that names a vertex with a parent is refused with `vertex_end()`. It returned `vertex_end()` for every tree that was not empty, so nothing could give such a tree a root again.
- **A project that adds the library with `add_subdirectory` gets the library target and nothing else.** The library built its samples in that project and put its headers and package files into the project's install. The samples are now built only when the library is the project being built, whatever `BUILD_SAMPLES` says in the other project. The new option `GRAPH_INSTALL` is on for the library built by itself and off otherwise; a project that exports a target that links the library writes `set(GRAPH_INSTALL ON)` before the `add_subdirectory` line. The options of the library's own build, which are `BUILD_TESTING`, `BUILD_SAMPLES`, `STATIC_CHECK`, `COVERAGE_CHECK`, `ENABLE_ASAN`, `ENABLE_UBSAN` and `ENABLE_TSAN`, are declared only when the library is the project being built. The last five went into the cache of a project that added the library, where they replaced the default of an option of the same name that the project declared later. The library's project states C++ as its only language; without that a project written in C++ alone was made to look for a C compiler.
- **Three docs are renamed to the underscore form the other docs have**: `docs/design/priority_queue.md`, `docs/design/thread_safety.md` and `docs/getting-started/quick_start.md`. A link to the hyphenated name no longer resolves.
- **A graph whose `StateIndexer` is a pointer to a function does not compile.** Such a graph compiled before and stopped the program at the first vertex: the graph makes the indexer itself, so the pointer was null. The compiler now says so.
- **A type aligned more strictly than `std::max_align_t` is refused where the compiler has no aligned allocation.** A state, a cost, an indexer, an attribute value or a queue element declared with a larger `alignas` was stored misaligned by a program built as C++11 or C++14 with the compiler's own `operator new`, which is undefined behaviour: a `Graph` of a state declared `alignas(32)` stopped with a segmentation fault in `AddEdge` when built with `-mavx`. Such a use no longer compiles. It compiles as C++17, and with `-faligned-new` on GCC and Clang, and the objects are then stored aligned. A program whose own `operator new` aligns for the type defines `XMOTION_GRAPH_ALLOCATION_IS_ALIGNED`. [ADR 0024](docs/adr/0024-a-type-aligned-beyond-max-align-is-refused-before-cxx17.md)
- **A state whose only `id` or `id_` is a static member or an enumerator does not compile with `DefaultIndexer`.** Such a member has one value for every state, so the graph held one vertex. Beside a member of each object, such as a static `id` beside `id_`, it is passed over and the other is read.
- **The arithmetic cost types are `float`, `double`, `long double` and the integer types.** For those a search checks the costs it meets. A type of the compiler's own beyond them, such as `__float128` of GCC, is a custom cost type as a class is, in every dialect: nothing is checked, and the program specializes `CostTraits`. In GCC's GNU dialect such a cost type compiled without one and a search found no path; it no longer compiles. `Graph::ValidateEdgeWeight()` no longer throws for a `__float128` weight there ([ADR 0026](docs/adr/0026-the-arithmetic-cost-types-are-the-standard-floating-types-and-the-integer-types.md)).

### Added
- **The docs state what a type given to the library must provide for a copy.** A state, a cost, an indexer, a comparator and a queue element meet the standard's *CopyConstructible* and *CopyAssignable* requirements; `docs/design/architecture.md` says so, and [ADR 0027](docs/adr/0027-what-a-type-given-to-the-library-must-provide-for-a-copy.md) records why. No earlier release stated a requirement.
- **`DefaultIndexer` takes an integer state**, which is its own vertex id, so `Graph<int>` compiles with the default indexer. The indexer of a state that is not an integer does not take an integer.
- **The CMake target `xmotion::graph` in the source tree.** A project that adds the library with `add_subdirectory` links the name an installed package gives it; the README named it, and CMake stopped with "target was not found".
- **`Tree::AsGraph()`**, the tree as a `const Graph&`, and **`Tree::swap(Tree&)`**, which exchanges the roots with the vertices.
- **Accessors of `Vertex` and `Edge`**: `Vertex::GetState()`, and `Edge::GetSource()`, `GetDestination()`, `GetCost()` and `SetCost()`. Through them a vertex or an edge that is `const` gives no way to change the graph. The data members stay public in 4.x.
- **`Graph::ValidateAllEdgeWeights()`** checks every edge of a graph once and throws `InvalidArgumentError` naming an edge whose cost is negative, NaN or infinite. `Tree` has it too.
- **`SearchStrategy::AcceptsEdgeCost()`**, a hook that a strategy derived from `SearchStrategy` may leave out: `SearchAlgorithm` asks it for every edge out of a vertex it expands and throws for an edge the strategy does not accept.
- **`SearchVertexInfo::HasParent()` and `ClearParent()`, and `SearchContext::HasParent(id)`.** `GetParent()` still returns -1 for a vertex without a parent, and `HasParent()` tells that from a parent of id -1.
- **`SearchLimits::kNoLimit`**, the value of a limit that is not set.
- **`SearchWithResult()` and `SearchWithLimits()` of `Dijkstra` and `AStar`**, as `BFS` and `DFS` have them. A caller reached them only through `SearchAlgorithm` and a strategy object.
- **A comparator of costs as the last argument of every entry point of `Dijkstra`**, as the entry points of `AStar` take one.
- **A string literal as an attribute value**: `SetAttribute("planner", "astar")` stores a `std::string`, which `GetAttribute<std::string>()` reads. The call did not compile. `SetVertexAttribute()` and `SetContextAttribute()` of `SearchContext` take a literal the same way.
- **`Tree::GetParentVertex()` and `Vertex::GetNeighbours()` on a const object.** A const `Tree` gives the parent as a `const_vertex_iterator`, and a const `Vertex` gives its neighbours as pointers to const vertices. A const tree could be asked for a vertex's depth and not for its parent.

### Fixed
- **A strategy's own stop condition gives the path to the vertex it accepted.** `SearchAlgorithm` stopped where `IsGoalReachedImpl` said, and then rebuilt the path to the goal it had been given: a strategy that stops elsewhere got no path, or a path that was not the one searched. `Dijkstra` and `AStar` use the default condition and are not affected. `SearchMultiGoal` does not ask the strategy, in this release as before.
- **Each public header includes the standard headers of the names it uses.** Nine headers used `std::tuple`, `std::less`, `std::hash`, `std::vector`, `std::move`, `int64_t` or `size_t` through another header's includes.
- **`make install` and `cpack` in a build with tests no longer install GoogleTest.**
- **A build with `CMAKE_INSTALL_INCLUDEDIR` set installs a package that can be found.** The exported target named `include/` whatever the headers' directory. The `INSTALL_LIBDIR`, `INSTALL_BINDIR`, `INSTALL_INCLUDEDIR` and `INSTALL_CMAKEDIR` cache entries, which no install rule read, are gone with the report that printed them.
- **The installed package states its version.** `graphConfigVersion.cmake` held the version `..`, so `find_package(graph 3.6 REQUIRED)` found no compatible package; only a `find_package` without a version worked.
- **A search does not copy a cost of a class type for its debug checks.** `Dijkstra` and `AStar` copied the cost three times for each edge they relaxed, in every build, for checks that apply to arithmetic types only.
- **`Tree::GetParentVertex()` returns `vertex_end()` for the top of a detached branch.** It read the first element of an empty list, which crashed.
- **`Tree::GetVertexDepth()` returns `-1` for a vertex with no path from the root.** It returned the depth inside the detached branch. The function is now `const`.
- **`Tree::IsValidTree()` and `Tree::GetTreeHeight()` no longer call themselves once for each level.** Both overflowed the call stack on a chain of 300,000 vertices. `GetTreeHeight()` returns `-1` when the edge lists hold a cycle, where it did not return.
- **`Graph::AddEdge()` and `Tree::AddEdge()` leave nothing behind when they fail.** A failure after the first step left the destination listing a source that had no edge to it, and left the vertices the call had added.
- **A failed `Graph::AddUndirectedEdge()` no longer removes an edge that was there before the call.** Its rollback removed the first direction whether the call had added it or only given it a new cost.
- **`AddEdgeWithResult()` and `AddUndirectedEdgeWithResult()` of `Graph`, and `Tree::AddEdgeWithResult()`, no longer turn every exception into `false`.** A lack of memory now leaves as `std::bad_alloc`. `Tree::AddEdgeWithResult()` still returns `false` for an edge that would break the tree.
- **`Graph::ValidateStructure()` also reports** a vertex that lists a source with no edge to it, a source listed twice, two edges from one vertex to another, and an edge that names another vertex as its source. It reports an edge without a destination, a null source and a pointer to a vertex that is gone. Before, it followed the pointer of an edge, and accepted such a source or followed it. It allocates memory for the lists it compares.
- **A cost type whose copy throws no longer ends the program during a search.** `SearchStrategy::GetPriority()`, the `GetPriorityImpl()` of `DijkstraStrategy` and `AStarStrategy`, `SearchStrategy::IsGoalReached()` and the constructors of `AStarStrategy` were `noexcept` and copy a caller's type, so the exception called `std::terminate`. They are no longer `noexcept`.
- **`include/graph/attributes.hpp` compiles as the only include of a file.** It used `std::vector` without including `<vector>`.
- **`AttributeMap::SetAttribute()` takes a named value that is not `const`.** The form for a temporary matched it and did not compile.
- **The headers no longer declare `void_t` in the global namespace or `enable_if_t` in namespace `std`**, and no longer leave the macros `GENERATE_HAS_MEM_VAR` and `GENERATE_HAS_MEM_FUNC` defined. A program with its own `void_t` did not compile. The unused `xmotion::is_shared_ptr` is removed.
- **`Vertex::CheckNeighbour()` takes a state.** Two overloads matched a state and one had no definition, so the call was ambiguous. The function is now `const`.
- **`Graph<int64_t>` and `Graph<long>` compile.** `GetNeighbors(State)` and `GetNeighbors(int64_t)` were one signature for them.
- **`Graph::RemoveUndirectedEdge(a, a)` reports that it removed the edge from `a` to itself.** It removed the edge and returned `false`.
- **A multi-goal search whose start is a goal leaves the start checked.** It left the start marked as in the open list.
- **The docs no longer say that `Reserve()` keeps a search from allocating**, and four performance figures that no measurement supports are withdrawn from `docs/design/thread_safety.md`, `docs/guides/performance.md` and `README.md`.
- **Every include guard starts with `XMOTION_GRAPH_`.** A guard such as `GRAPH_HPP` or `BFS_HPP` could be another library's, and the second header would then be left out without a message.
- **A `SearchContext` is usable after a search ran out of memory.** An entry could be left that no `Reset()` cleared, and a later search on the context then returned a longer path or none.
- **`Tree::RemoveSubtree()` assigns no cost of an edge it keeps.** With a cost whose assignment throws, it left the tree with a duplicated edge.
- **A `DynamicPriorityQueue` that was copied or moved keeps its slot numbers for an indexer whose move operations are deleted.** The default position store copied its map in a move for such an indexer, so the queue kept pointers into a map that went away, and a later `Push` wrote to freed memory. A copy or a move in which a copy or an assignment of the comparator or the indexer throws now leaves both queues usable; `docs/design/priority_queue.md` says what each holds.
- **A `DynamicPriorityQueue` whose comparator or indexer is a pointer to a function, made without it, holds a null pointer.** The pointer was never set before, and a copy of such a queue read it. The constructors that take a comparator and an indexer take the pointers.
- **`DynamicPriorityQueue` is as it was after a `Push` that could not grow its arrays or, with a position store of the library's, a copy assignment that ran out of memory.** With a store of the caller's own that is copied where it is moved, a late failure leaves the queue empty. A later `Push` could write past the end of an array, and a failed copy assignment left a count of elements the queue did not hold. An element whose own move or copy fails inside a sift still leaves a queue fit only to be destroyed, as `docs/design/priority_queue.md` says.
- **A `Tree` that was moved from is a tree.** After a move assignment it held the target's old vertices under its own old root id, so its root could have a parent. Move assignment now exchanges the two trees, and a tree moved from by construction is empty.
- **`Tree::IsValidTree()` reports a cycle that the root does not reach**, and a tree whose vertices form a cycle and that has no root. Each vertex of such a cycle has its one parent, so both were reported as valid.
- **The docs no longer present a reversed comparator as a way to find maximum-cost paths.** `std::greater` makes a search return no path, and the call shown did not compile. `docs/guides/advanced_features.md` states what a comparator of costs must satisfy.
- **An `AttributeMap` is as it was after a copy assignment that ran out of memory.** It was left empty or with part of the source. `SetAttribute()` now makes the value before it asks the map for the name's place; C++11 allowed the other order, which would leave a name with no value.
- **No library header shadows a member with a parameter or a local.** A program built with `-Wshadow -Werror` compiles; the build checks it.
- **`AStar` returns a shortest path for a cost type whose sum has another type**, such as `short`, `uint8_t`, `uint16_t`, `char32_t` or `wchar_t`. The sum of two such costs is an `int` or an `unsigned`; A* stored its f cost with that type, which a context keeps apart from the f cost the open list reads, so vertices were expanded in the order of their ids. `Dijkstra` was not affected.
- **A search that cannot start resets its context.** With a null graph, a start or goal that is not in the graph, or no goal, a search returned at once and left the context describing the search before it, so `GetNodesExpanded()` or a path rebuilt from the context answered for the wrong search. Every entry point now resets the context first.
- **`SearchContext::Clear()` leaves what a new context holds.** It kept the start vertex, the count of expanded vertices, the multi-goal flag and the context attributes of the last search, so a path rebuilt from parents written after it could stop at the old start.
- **`DefaultIndexer` takes a state that has both `id` and `id_`**, and uses `id`, as its comment said. Such a state did not compile.
- **An attribute set from a const temporary reads back.** It was stored under the const type, which `GetAttribute<T>()` never finds.
- **The docs state that every path cost must be smaller than `CostTraits<T>::infinity()`.** A path whose cost is exactly that value is not found; the wording of the comparator's conditions allowed it.
- **`Tree::RemoveSubtree()` changes nothing if it runs out of memory.** It removed the edge above the subtree before it listed the subtree.
- **`SearchContext::GetGCost<T>(vertex_id)` returns `CostTraits<T>::infinity()` for a vertex the context holds nothing for.** It returned `std::numeric_limits<T>::max()`, which for a cost type that is not arithmetic is a default-made value, so a vertex no search had reached read as one reached at no cost.
- **A path cost keeps its value where `CostTraits<Cost>::infinity()` returns another number.** With an `int64_t` cost and an `infinity()` that returns a `double`, each cost went through a `double` when it was read, which changes integers past 2^53.
- **`AddVertices()` and `AddEdges()` keep the vertex table a caller reserved.** Each made the table just large enough for its batch, which undid an earlier `graph.reserve(n)`, and many small batches rehashed again and again.
- **The build files work with the CMake version they state.** `-DENABLE_ASAN=ON`, `-DENABLE_UBSAN=ON` and `-DENABLE_TSAN=ON` used `add_link_options`, which CMake 3.10 does not have. The tests need CMake 3.16 for GoogleTest, and the build now says so when asked for them with an older CMake.
- **The Doxygen build documents the library.** `docs/doxygen/Doxyfile` read a folder the repository does not have, so the generated pages held no class. It now reads `include/graph`, takes its main page from `docs/doxygen/mainpage.md`, and writes to `docs/doxygen/html`, the folder the docs name.
- **`graph/search/search_context.hpp` and `graph/search/traversal_support.hpp` can be the only library header a file includes.** `SearchContext` names the iterators of `Graph`, and its header only declared that class, so a file that made a `SearchContext` without including `graph/graph.hpp` did not compile. The header now includes it.
- **The id functions of the examples give every state its own id.** `docs/guides/examples.md` packed six joint angles into more digits than an `int64_t` holds, which overflowed for every state, and combined coordinates in a way that gave two positions one id when a coordinate was negative. Six examples and a section of `docs/guides/advanced_features.md` used a hash as an id, which two states can share; the graph then keeps one vertex for both. The section now numbers states from a table. The samples `tuple_cost_demo.cpp` and `lexicographic_cost_demo.cpp` used a hash too, and now give each vertex a number.
- **A cost of a `SearchVertexInfo` keeps its value when an attribute of its name cannot be stored.** `SetAttribute("g_cost", value)` with a value of another type puts the value in the attribute map and unsets the cost. It unset the cost first, so a call that ran out of memory left the vertex with neither.
- **`SearchContext::IncrementContextCounter()` no longer overwrites a value that is not a counter, and no longer overflows.** A counter is a context attribute of type `int64_t`. The function read a value of any other type, such as an `int`, as no counter: it returned 1 and replaced the value. It now throws `std::bad_cast`, as `GetContextAttribute()` does. At the largest `int64_t` the addition was undefined behaviour; it now throws `std::overflow_error`. The attribute is unchanged in both cases.
- **A search with a timeout reads the clock by the edges it looks at, and not only by its expansions.** Every search read the clock once in 100 expansions. A `DFS` search that had reached every vertex it could then passed over the remaining edges without a look at the clock: with a timeout of 1 ms over 4 million edges it took 52 ms and reported that the goal cannot be reached. `BFS`, `Dijkstra` and `AStar` passed a timeout of 1 ms by 30 ms on a graph whose vertices have 30,000 edges each. Each search now also reads the clock once in 100 edges, where `DFS` counts an edge to a vertex it has reached and a step back to the parent, and reports the limit ([ADR 0022](docs/adr/0022-every-search-reads-the-clock-by-its-edges-as-well-as-by-its-expansions.md)).
- **A copy assignment of a `SearchVertexInfo` that runs out of memory while it copies the attributes changes nothing.** It copied the six fields before it copied the attributes, so a failed copy left the costs of one vertex with the attributes of another. A cost type whose own copy assignment throws still leaves the costs assigned before it changed, and now nothing else: the marks of which fields are set stay those of the vertex.
- **The API reference documents `Tree`.** `docs/design/api.md` had no section for the class. The section ends with a program whose output the docs check compares.
- **The docs no longer promise which of several paths of equal cost a search returns.** `docs/guides/advanced_features.md` said that ties are broken by vertex id, which [ADR 0003](docs/adr/0003-tests-compare-results-with-an-independent-reference.md) keeps out of the interface. A search still returns the same path each time it runs on the same graph.
- **Two sketches in the guides and the graph of the Doxygen main page are corrected.** The memory pool of `docs/guides/advanced_features.md` did not compile and is removed: the library takes no allocator. The graph of the Doxygen main page had edges cheaper than the straight-line distance between their ends, so the heuristic the same page gives for A\* overestimated on it; its costs are now at least that distance. The time-expanded route search of `docs/guides/examples.md` searched to one goal stamped with a time that no layer of its graph has, so it could find no route; it now searches to the destination in every layer with `AStar::SearchMultiGoal`.
- **A state type or a cost type with its own unary `operator&`, as a member or as a function that takes that type, is handled as any other.** `DefaultIndexer` took the address of a state with `&`, so a state whose `operator&` returns another object got that object's id: three states became one vertex, with no error. A cost read by its attribute name, as `GetAttribute<Cost>("g_cost")`, had the same defect. Both use `std::addressof`.
- **A function in the namespace of a state type or a cost type cannot take the place of a helper of the library.** `DefaultIndexer` called `get_ptr()` without its namespace, and the check of an edge cost called `IsNegativeOrNaN()` and `IsInfinite()` the same way. A program with a function of one of these names beside its own type had it called in their place: three states became one vertex, and `Dijkstra` and `AStar` threw for an edge they can use. The library now names the namespace in each of these calls.
- **A comparator can be a function passed by its name.** `AStar::Search(graph, context, start, goal, heuristic, MyLess)` did not compile, where a function passed by its name as the heuristic did; `&MyLess` was needed. The comparator argument of `Dijkstra`, which is new, takes both forms.
- **The headers compile after a platform header that defines `min` and `max` as macros.** They write each of the two names in parentheses.
- **`DynamicPriorityQueue::Pop()` leaves the queue and its position store agreeing when the copy or the move of the root throws.** It told the position store that the root had left before it made the value, so a throw left the queue holding an element its store did not know, and the next `Push` wrote to freed memory. `Pop` now makes the value first, with `std::move_if_noexcept`, and tells the store after it. After a copy that throws the queue is as it was; after a move that throws the root is as the move left it. A search is not affected: its open list is destroyed when an exception leaves the search. If the store itself throws when it is told, a value that was moved out goes back into the root, unless the assignment that puts it back throws too.
- **`DefaultIndexer` reads a data member `id` or `id_`, and passes over anything else of that name.** A state with a member `id_` and an accessor `id()` did not compile, and neither did one with a type named `id`, or a private member `id` it gives the indexer no access to, beside a public `id_`. A class marked `final` with a member `id` or `id_` did not compile either, and needs no indexer of its own now.

## [3.7.0] - 2026-12-28

Every program that compiled with 3.6.0 compiles with this release. Two results change, both under "Fixed": `goal_index` of a multi-goal search whose list names a vertex that is not in the graph, and a search with a timeout too large for the clock.

### Added
- **`BFS` and `DFS` offer `SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal`.** Each runs the loop of `Search` and returns its path with the sum of its edge costs and the number of expansions. `SearchWithLimits` stops at a number of expansions or a timeout, and `nodes_expanded` never exceeds `SearchLimits::max_expansions`. `SearchMultiGoal` stops at the first of several goals the search reaches: for `BFS` a goal with the fewest edges from the start. They replace the same searches run through `SearchAlgorithm` with the deprecated `BfsStrategy` and `DfsStrategy`, and work with every cost type that has `operator+` ([Search Algorithms](docs/design/search_algorithms.md#results-limits-and-several-goals-with-bfs-and-dfs), [ADR 0013](docs/adr/0013-bfs-and-dfs-offer-the-result-limit-and-multi-goal-searches.md)).

### Fixed
- **`goal_index` of `Dijkstra::SearchMultiGoal` and `AStar::SearchMultiGoal` is the place of the goal in the list the caller passed.** When the list named a vertex that is not in the graph, both reported the place in the list without that vertex, so every goal after it was reported one place too low. The path, its cost and `goal_vertex_id` were right.
- **A search with a timeout of about 292 years or more no longer stops at once.** `SearchLimits::timeout_ms` was turned into a duration of `std::chrono::steady_clock`, which counts nanoseconds in 64 bits. From 9,223,372,036,855 ms on the conversion overflowed and the timeout counted as passed, so `SearchWithLimits` returned no path and set `limit_reached`. A caller who passed the largest `size_t` to mean "no timeout" was affected. A timeout of any size is now compared in milliseconds.

## [3.6.0] - 2026-12-27

No entry changes the result of a search. The fourth template parameter of `DynamicPriorityQueue` stops two uses of the queue from compiling: a forward declaration of it with three template parameters, and, under C++11 or C++14, passing it as a template template argument that takes three parameters. Both need the fourth parameter.

### Added
- **`DynamicPriorityQueue` takes a position store as a fourth template parameter.** The store keeps the slot number of each element. The default, `MapPositions`, is the hash map the queue had, so a queue declared with three arguments or fewer is unchanged. A store of another kind can keep the numbers outside the queue ([Priority Queue](docs/design/priority_queue.md#position-store)).
- **`SearchVertexInfo::OpenListSlot()`**, where a search's open list keeps a vertex's slot number. It is for the open list alone.

### Changed
- **A search on a reused context no longer allocates for each vertex.** The open list kept each vertex's position in a hash map of its own, which allocated a node for every push. It now keeps the position in the vertex's `SearchVertexInfo`. A Dijkstra search over 22,500 vertices on a context an earlier search had filled went from 26,893 allocations to 17 and from 3.9 ms to 3.1 ms, and on a new context from 49,405 allocations to 22,529. The 17 are the growth of the open list and the path ([ADR 0012](docs/adr/0012-the-open-list-keeps-a-vertex-s-slot-number-in-its-search-info.md)).
- `sizeof(SearchVertexInfo)` goes from 144 to 152 bytes with `double` costs on x86-64 with g++ 13.3.
- `DynamicPriorityQueue` has a destructor, and its move assignment first releases the elements the target held. Neither changes what a queue with the default store does.

## [3.5.0] - 2026-12-26

Four entries can change a caller's result or stop its code from compiling. `total_cost` after a search with `BfsStrategy` or `DfsStrategy` is now the cost of the path. A vertex's g cost is its path cost after a search with either strategy, and is unset after a `BFS` search. `SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal` need `operator+` of the cost type whatever the strategy, and throw `DataCorruptionError` for a path that is not a walk over edges of the graph. `DfsStrategy` needs `operator+` on a cost type that is not arithmetic. They ship in a minor release by the project owner's decision.

### Added
- **`SearchContext::ReconstructPath(graph, goal_id, path_cost)`** returns the path and stores the sum of the costs of its edges in `path_cost`.

### Changed
- **`total_cost` is summed from the edges of the returned path.** `SearchAlgorithm::SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal` no longer copy the goal's g cost, so the value does not depend on what a strategy keeps there. For Dijkstra and A* the value is unchanged. The three functions need `operator+` of the cost type, whatever the strategy; the four strategies of the library already need it. The three functions throw `DataCorruptionError` for a path that is not a walk over edges of the graph, which a strategy that rewrites parent links can produce ([ADR 0010](docs/adr/0010-total-cost-is-summed-from-the-edges-of-the-path.md)).
- **`BFS` leaves no costs in the `SearchContext`.** It wrote the number of edges from the start into a vertex's g cost, for an arithmetic cost type only. The g cost now holds a path cost after every search that sets it, and `BFS`, like `DFS`, sets none. A caller who read the count takes the number of vertices of the path minus one ([ADR 0011](docs/adr/0011-bfs-and-dfs-leave-no-costs-in-the-context.md)).

### Fixed
- **`BFS::Search`, `BfsStrategy` and `DfsStrategy` did not compile for a cost type without a constructor from a number.** Each made a cost from a number in code the compiler checks for every type.
- **`BFS::Search` from a vertex to itself recorded nothing in the `SearchContext`.** The context now holds the vertex, checked, as after `DFS::Search`, and `ReconstructPath` returns the path of one vertex.
- **`total_cost` was not the cost of the path when a search ran with `BfsStrategy` or `DfsStrategy`.** `SearchAlgorithm::SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal` reported the number of edges with `BfsStrategy` and a negative timestamp with `DfsStrategy`; the paths were correct. Both strategies now keep the path cost in a vertex's g cost and their ordering key in its f cost, as `AStarStrategy` does. A caller who read the depth or the timestamp from the g cost reads the f cost instead, and `DfsStrategy` needs `operator+` on a cost type that is not arithmetic ([ADR 0009](docs/adr/0009-the-g-cost-is-the-cost-of-the-path.md)).

## [3.4.0] - 2026-12-25

Three entries under Changed can stop a caller's code from compiling or change its result: a cost type must be default-constructible and copy-assignable, the move operations of `SearchVertexInfo` are no longer `noexcept`, and `Reset` no longer clears a value written through a reference that was obtained before an earlier `Reset`. They ship in a minor release by the project owner's decision.

### Added
- **Every search entry point takes the graph by reference.** `Dijkstra::Search(graph, start, goal)` now compiles, as the documentation always wrote it; the pointer and `shared_ptr` forms stay ([ADR 0006](docs/adr/0006-search-entry-points-take-the-graph-by-reference.md)).
- **`PathResult::limit_reached`** says that `SearchWithLimits` stopped at its expansion limit or its timeout. Before, a stopped search and a search that proved there is no path both returned `found == false`, and a caller on a deadline could not tell them apart.

### Changed
- **A search is about five times faster.** `SearchVertexInfo` keeps the six fields every search writes in place, where each used to be an entry of a string-keyed map that allocated on every write. On a 150 by 150 grid a Dijkstra search went from 21.5 ms to 4.4 ms and from 408,757 allocations to 49,405; on a reused context, from 25.4 ms to 3.8 ms. The fields stay reachable by name through the attribute functions. `Transition` must now be default-constructible and copy-assignable, and the move operations of `SearchVertexInfo` are no longer `noexcept` ([ADR 0008](docs/adr/0008-search-fields-are-stored-in-place.md)).
- **`SearchContext` has the default template arguments of `Graph`**, so `SearchContext<State>` is the context of a `Graph<State>`. The docs already wrote it that way in 44 places.
- **`SearchContext::Reset` clears the entries handed out since the last `Reset`, not every entry the context holds.** A search that expands 145 vertices took 0.43 ms on a context that had earlier searched 22,500 vertices, and takes 0.08 ms now. A reference from `GetSearchInfo()` is for use until the next `Reset()` or `Clear()`: a value written through it after a `Reset()` is no longer cleared by later ones. See [ADR 0005](docs/adr/0005-reset-clears-what-the-last-search-touched.md).
- `SearchContext` has explicit move operations, and a moved-from context is empty.
- **`DynamicPriorityQueue` no longer looks up its position map for every element a sift moves.** The queue operations of one Dijkstra search on a 150 by 150 grid took 2.9 ms and take 1.5 ms now; the whole search went from 28 ms to 27 ms. The queue has explicit copy and move operations, and a moved-from queue is empty.

### Deprecated
- **`DfsStrategy` and `BfsStrategy`**, with `MakeDfsStrategy` and `MakeBfsStrategy`. Nothing in the library uses them, and the next major release removes them. They carry no `[[deprecated]]` attribute, so no build warns ([ADR 0007](docs/adr/0007-the-unused-search-strategies-are-deprecated.md)).

### Fixed
- **Tutorial 01 claimed that the program lists the vertices in the order they were added.** The graph keeps them in a hash table and promises no order. The page now claims only the output that is determined, and `doc_snippets` runs each program whose page claims an output and compares the two.
- **The first examples in the README, the quick start, the docs index and tutorial 02 did not compile**, and three of them claimed a path the program does not return. Twelve code blocks are corrected, and each program was run. `tests/docs/check_doc_snippets.py` compiles every code block that includes a library header; CTest runs it as `doc_snippets`.
- **A `DynamicPriorityQueue` built from a vector kept two elements for an id that the vector held twice**, although the queue holds one element per id everywhere else. The later element now replaces the earlier, as with `Push`.
- **The comments on `SearchLimits` and `SearchWithLimits` promised "the best path found so far" when a limit is reached.** The search returns no path in that case, and the comments now say so.
- **`Vertex` was declared as a `class` in `edge.hpp` and defined as a `struct`.** That is valid C++, but Clang warns about it under `-Wall`, and it can fail to link under the Microsoft ABI. CI now builds and runs the tests with Clang as well as g++.
- **The search headers warned under `-Wextra`.** Seventeen unused parameters in `dijkstra.hpp`, `bfs.hpp`, `dfs.hpp`, `search_strategy.hpp` and `search_algorithm.hpp` stopped a caller from building with `-Werror`. One test file now calls every public entry point and builds with `-Wall -Wextra -Werror`.
- **`Tree::GetVertexDepth` never returned when two vertices were each other's only parent**, which a change made through a `Graph` reference can create. It now returns -1. It also copied a vertex's parent list at every level; it now follows pointers.

## [3.3.0] - 2026-12-25

Some `Tree` and `DFS` entries below can stop a caller's code from compiling or change its result. They ship in a minor release by the project owner's decision: each one removes a way to get a wrong result.

### Fixed
- **`DFS` explored breadth-first.** It expanded vertices in the order it first reached them, so `DFS::Search` returned the same fewest-hop path as `BFS`. `DFS` now runs a depth-first search on its own stack and takes a vertex's edges in the order they were added. **`DFS::Search` can return a different path than before**; a caller that needs the fewest edges calls `BFS::Search`. `DfsStrategy`, used with `SearchAlgorithm`, is depth-first for arithmetic cost types. See [ADR 0004](docs/adr/0004-dfs-runs-on-its-own-stack.md).
- **Reading a search attribute that was not set threw and caught an exception.** `AttributeMap::GetAttributeOr` used a `try` block for the missing case, and a search reads unset attributes for every vertex it meets. A Dijkstra search over a 150 x 150 grid threw about 22,000 exceptions with a fresh `SearchContext` and about 66,000 with a reused one, which made the reused context the slower of the two. The lookup no longer throws. Median search time on that grid fell from 67 ms to 43 ms with a fresh context and from about 100 ms to 46 ms with a reused one (`-O2`, g++ 13.3, one machine).
- **`BFS` reported zero expanded vertices.** `GetNodesExpanded()` now counts each vertex `BFS` takes from its queue, and the goal when it reaches it.
- **`BFS::TraverseAll` kept an earlier search's results** when it was given a context that had been used: vertices the earlier search had marked stayed marked. It now clears the context first, and records a parent for each vertex it reaches.
- **Path reconstruction ran until memory was exhausted when parent links formed a cycle.** `SearchContext::ReconstructPath` now throws `DataCorruptionError`. Only a library defect or a caller who sets parents by hand can create such a cycle. `SearchAlgorithm` no longer turns that error, or any other than a missing goal, into an empty path.
- **`Tree::AddEdge` accepted an edge that gave a vertex a second parent or closed a cycle**, although the class documents both as invariants. It now throws `StructureViolationError` and leaves the tree unchanged. `AddEdges`, `AddEdgeWithResult` and `AddUndirectedEdgeWithResult` on a `Tree` apply the same checks; they used to add the edge unchecked, and the undirected form added the reverse edge as well.
- **An edge from a detached subtree into the root made a vertex with a parent the root.** The root now moves to the top of that subtree.
- **`Tree::GetRootVertex` returned an iterator to a removed vertex** after `RemoveSubtree` removed the root. It now returns `vertex_end()`, as its documentation says.
- **A copied `Tree` kept its root in the tree it was copied from**, and read freed memory once that tree was gone. A moved-from `Tree` still reported a root, and the inherited `RemoveVertex` on the root left `GetRootVertex` referring to the removed vertex. A `Tree` now keeps its root as a vertex id.
- **A moved `SearchVertexInfo` read the object it was moved from** through `is_checked`, `is_in_openlist`, `parent_id`, `g_cost`, `h_cost` and `f_cost`, and read freed memory once that object was gone. A move now takes the attributes only. The library's own searches never move a `SearchVertexInfo`.
- **The docs promised an optimal A\* path for any admissible heuristic.** A\* expands each vertex once and needs a consistent heuristic. The docs now say so; the search is unchanged. See [ADR 0002](docs/adr/0002-astar-requires-a-consistent-heuristic.md).

### Changed
- **The docs no longer call functions that do not exist.** `GetVertexPtr`, `GetEdges`, `GetDst`, `GetCost`, `GetState`, `GetVertices`, `PreAllocate`, `GetVertexNumber`, `ReserveVertices` and `PathResult::truncated` appeared in examples and are replaced with the real members. `docs/design/architecture.md` is rewritten from the headers. The README's links to the docs point at files that exist.
- **A `Tree` no longer offers `AddVertices` and `AddVertexWithResult`**, as it never offered `AddVertex`. A vertex added without an edge had no parent and no path from the root. `AddRoot` adds the first vertex and `AddEdge` every other one.
- `Tree`'s header now says what the class enforces: at most one parent per vertex, no cycles, and a root without a parent. It no longer claims that every vertex stays reachable from the root, or that `RemoveVertex` removes a subtree. `RemoveVertex` and `RemoveEdge` detach what was below; `IsConnected()` reports it.
- `DFS` leaves no costs in the `SearchContext` and no `dfs_timestamp_counter` attribute. It works with every cost type, including one that has no ordering.
- `Tree`'s protected member `root_`, an iterator, is replaced by `has_root_` and `root_id_`. A class derived from `Tree` that used `root_` calls `GetRootVertex()` instead.
- The tests that assert on wall-clock time moved from `utests` to a separate `timing_tests` program, which CTest does not run. A loaded machine no longer fails the build.

## [3.2.0] - 2026-12-24

### Fixed
- **Dijkstra and A\* could return a longer path** ([#25](https://github.com/rxdu/libgraph/issues/25)): the open list was a `std::priority_queue` that compared vertices by a priority read from the `SearchContext`, so relaxing a vertex changed a key inside the heap and broke its order. This affects `Search`, `SearchWithResult`, `SearchWithLimits` and `SearchMultiGoal` in every release since 3.0.0.
- **`nodes_expanded` and `SearchLimits::max_expansions` counted a vertex once per open-list entry**: a vertex pushed again after relaxation was expanded again. Each vertex is now expanded once.
- **`DynamicPriorityQueue::Update` moved a lowered priority down instead of up** when the comparator read the priority from outside the element. `Update` now restores order in both directions.
- **`DynamicPriorityQueue::Push` wrote past its array** after `Clear()`, in a queue built with capacity 0, and in a queue built from an empty vector. `Push` now grows the array in all three cases.
- **`DynamicPriorityQueue::Pop` left a stale entry in its position map** for an element type whose id does not survive a move. `Pop` now reads the id before it moves the element out.

### Changed
- **The search open list is a `DynamicPriorityQueue`** with one entry per vertex and decrease-key. See [ADR 0001](docs/adr/0001-open-list-is-a-dynamic-priority-queue.md).

### Added
- **`DynamicPriorityQueue` constructor** that takes a comparator and an indexer instance.

### Removed

These were public names. They leave in a minor release by the project owner's decision, because nothing in the library, its samples or its tests used them.

- **`SearchAlgorithm::VertexComparator`, `SearchAlgorithm::DPQComparator` and `SearchAlgorithm::VertexIteratorIndexer`**: unused, and both comparators ordered a queue by priorities read from the `SearchContext`, the arrangement behind #25.
- **`PriorityQueue` and `graph/impl/priority_queue.hpp`**: the v1.0 wrapper over `std::priority_queue`, unused since v2.0.

## [3.1.0] - 2025-12-21

### Added
- **PathResult struct**: Rich search results with `total_cost`, `nodes_expanded`, and `found` flag
- **SearchLimits struct**: Early termination via `max_expansions` or `timeout_ms`
- **Multi-goal search**: `Dijkstra::SearchMultiGoal()` and `AStar::SearchMultiGoal()` find path to nearest goal
- **Nodes expanded counter**: `context.GetNodesExpanded()` for search diagnostics
- **Debug cost assertions**: Validate non-negative, finite costs in debug builds (`debug_checks.hpp`)
- **Production readiness documentation**: `docs/PRODUCTION_READINESS.md`
- **14 new unit tests** for production features (317 total tests)

### Changed
- **Deterministic tie-breaking**: Priority queue comparators now break ties by `vertex_id` for reproducible results

### Fixed
- **Iterator invalidation**: `Edge` and `Vertex::vertices_from` now use stable `Vertex*` pointers instead of iterators that could invalidate on `unordered_map` rehash

## [3.0.1] - 2025-08-19

### Fixed
- Codecov configuration updates

## [3.0.0] - 2025-08-19

### Added
- Unified search framework with CRTP strategy pattern
- Thread-safe concurrent searches via external `SearchContext`
- Generic cost type support with `CostTraits`
- `DynamicPriorityQueue` for efficient priority updates
- Comprehensive exception handling with custom exception types
- Structure validation for graphs and trees
- Extensive documentation and tutorials

### Changed
- Major API redesign for thread safety and generic costs
- Search algorithms now accept `SearchContext&` for thread-safe operation
- Improved memory management with RAII patterns

## [2.x] - Previous Releases

See git history for earlier changes.
