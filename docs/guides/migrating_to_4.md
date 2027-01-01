# Migrating from 3.x to 4.0

Release 4.0.0 removes the interfaces that 3.x deprecated or labelled as legacy. This page lists each one with its replacement. A program that uses none of them, none of the names under "Names the Headers No Longer Leak", and is not affected by "Names the Headers Add" or "Other Programs That Stop Compiling", compiles against 4.0.0 unchanged, provided it includes the headers of the names it uses itself; that section lists the headers a library header no longer passes on.

## Removed and Replaced

### `BfsStrategy`, `DfsStrategy`, `MakeBfsStrategy`, `MakeDfsStrategy`

`BFS` and `DFS` offer the searches these strategies ran through `SearchAlgorithm`.

| 3.x, through `SearchAlgorithm` with the strategy | 4.0 |
|---|---|
| `Search` | `BFS::Search`, `DFS::Search` |
| `SearchWithResult` | `BFS::SearchWithResult`, `DFS::SearchWithResult` |
| `SearchWithLimits` | `BFS::SearchWithLimits`, `DFS::SearchWithLimits` |
| `SearchMultiGoal` | `BFS::SearchMultiGoal`, `DFS::SearchMultiGoal` |

The class takes a vertex by state or by id where the strategy form took an iterator. [ADR 0013](../adr/0013-bfs-and-dfs-offer-the-result-limit-and-multi-goal-searches.md) lists what else differs: the order in which `DFS` takes a vertex's edges, which of two equally near goals `BFS` reaches, and how expansions are counted. The strategies also left the cost of the path to each vertex in the context. `BFS` and `DFS` leave none, so `context.GetGCost(id)` returns `infinity()` after them: read the cost of the path to the goal from the `total_cost` of `SearchWithResult()`, or from `context.ReconstructPath(graph, id, cost)` for another vertex.

`include/graph/search/bfs.hpp` and `dfs.hpp` no longer include `search_algorithm.hpp`, `search_strategy.hpp` and `impl/dynamic_priority_queue.hpp`. A file that uses `SearchAlgorithm`, `SearchStrategy` or `DynamicPriorityQueue` includes those headers itself, or `dijkstra.hpp` or `astar.hpp`, which include them.

### `Graph::GetTotalVertexNumber()` and `Graph::GetTotalEdgeNumber()`

| 3.x | 4.0 |
|---|---|
| `graph.GetTotalVertexNumber()` | `graph.GetVertexCount()` |
| `graph.GetTotalEdgeNumber()` | `graph.GetEdgeCount()` |

The replacements return `size_t` where the removed functions returned `int64_t`. A comparison with a signed number needs a cast or an unsigned literal.

### `BreadthFirstSearch` and `DepthFirstSearch`

The two aliases are removed. Write `BFS` and `DFS`.

### The `use_legacy` argument of `SearchContext::SetParent` and `SearchContext::GetParent`

| 3.x | 4.0 |
|---|---|
| `context.SetParent(id, parent)` or `context.SetParent(id, parent, true)` | `context.SetParent(id, parent)` |
| `context.GetParent(id)` or `context.GetParent(id, true)` | `context.GetParent(id)` |
| `context.SetParent(id, parent, false)` | `context.SetVertexAttribute(id, "parent", parent)` |
| `context.GetParent(id, false)` | `context.GetVertexAttributeOr<int64_t>(id, "parent", -1)` |

The attribute is read back under the type it was written with: write the parent as an `int64_t`, since a parent written as an `int` reads as the default, -1. With `false` the two functions kept the parent in a vertex attribute named `"parent"`. No search reads that attribute: a path is rebuilt from the parent that `SetParent(id, parent)` writes.

### The `std::shared_ptr<Graph>` overloads of `Dijkstra`, `AStar`, `BFS` and `DFS`

`Search` of the four classes, and `TraverseAll` and `IsReachable` of `BFS`, took the graph as a `std::shared_ptr`. Pass the graph by reference or by pointer.

| 3.x, with `graph` a `std::shared_ptr<Graph<...>>` | 4.0 |
|---|---|
| `Dijkstra::Search(graph, context, start, goal)` | `Dijkstra::Search(*graph, context, start, goal)` |
| `BFS::IsReachable(graph, start, goal)` | `BFS::IsReachable(*graph, start, goal)` |

The removed overloads gave an empty path or `false` for a null pointer. With `graph.get()` in place of `*graph`, a null pointer throws `InvalidArgumentError`.

### The field-like members of `SearchVertexInfo`

`is_checked`, `is_in_openlist`, `parent_id`, `g_cost`, `h_cost` and `f_cost` read and wrote a search field through an object that converted on each use. The functions of the field replace them.

| 3.x | 4.0 |
|---|---|
| `info.is_checked = true;` | `info.SetChecked(true);` |
| `if (info.is_checked)` | `if (info.GetChecked())` |
| `info.is_in_openlist = true;` | `info.SetInOpenList(true);` |
| `info.parent_id = 7;` | `info.SetParent(7);` |
| `int64_t p = info.parent_id;` | `int64_t p = info.GetParent();` |
| `info.g_cost = 2.5;` | `info.SetGCost(2.5);` The argument is converted to the cost type of the context, as the assignment converted |
| `info.SetGCost<double>(2.5);`, `info.SetHCost<double>(2.5);`, `info.SetFCost<double>(2.5);` and `context.SetGCost<double>(id, 2.5);` | `info.SetGCost(2.5);` The setters are no templates: they take the cost type of the context |
| `info.SetGCost(other);` with a value of a type that does not convert to the cost type, which 3.x stored as an attribute of that type | a cost of another type is written by name: `info.SetAttribute("g_cost", other);` |
| `double g = info.g_cost;` | `double g = info.GetGCost();` It returns the cost type of the context |
| the types of the members, `SearchVertexInfo::BoolProperty`, `CostProperty<T>` and `ParentProperty` | none |

`h_cost` and `f_cost` follow `g_cost`, with `SetHCost`, `GetHCost`, `SetFCost` and `GetFCost`. The members read and wrote a cost as `double` whatever the context's `Transition` was; the functions take the cost type. The names still work with the attribute functions: `info.GetAttribute<double>("g_cost")`.

`sizeof(SearchVertexInfo)` goes from 152 to 56 bytes with `double` costs on x86-64 with g++ 13.3.

### `Tree` as a `Graph`

A `Tree` no longer converts to a `Graph`. [ADR 0015](../adr/0015-a-tree-is-built-on-a-graph-and-is-not-one.md) records why.

| 3.x | 4.0 |
|---|---|
| `Dijkstra::Search(tree, context, start, goal)` | `Dijkstra::Search(tree.AsGraph(), context, start, goal)` |
| `void Report(const Graph<S>& g); Report(tree);` | `Report(tree.AsGraph());` |
| `static_cast<Graph<S>&>(tree).AddEdge(a, b, c)` | none: that call skipped the checks of a tree. Use `tree.AddEdge(a, b, c)` |
| `Tree<S>::BaseType`, `Tree<S>::TreeType` | `Tree<S>::GraphType` |
| `Tree<S>::VertexMapType`, `Tree<S>::VertexMapTypeIterator`, `Tree<S>::VertexMapTypeConstIterator` | none: a tree does not give out its vertex map. Use `vertex_begin()` and `vertex_end()` |
| a class derived from `Tree<S>` that uses a protected member of `Graph`, such as `GetStateIndex` or `vertex_map_` | none: the members of `Graph` are private to `Tree`. Use the public functions of `Tree`, and an indexer object of your own for the id of a state |

`tree.swap(other)` now exchanges the roots too. The members of `Graph` that read or remove are still members of a `Tree`; `include/graph/tree.hpp` lists them under "From Graph".

### The compile definition `MINIMAL_PRINTOUT` and the `INSTALL_*DIR` cache entries

The CMake target no longer defines `MINIMAL_PRINTOUT` for the projects that link it; no header read it. `INSTALL_LIBDIR`, `INSTALL_BINDIR`, `INSTALL_INCLUDEDIR` and `INSTALL_CMAKEDIR` had no effect and are gone: set `CMAKE_INSTALL_INCLUDEDIR` to move the headers.

### Writing through a `const` graph or a `const` tree

`GetAllEdges()` of a `const Graph` returns `std::vector<const_edge_iterator>`, and `GetRootVertex()` of a `const Tree` returns a `const_vertex_iterator`. Code that declared the result with `auto` and only reads compiles unchanged. Code that named the type, or that assigned a cost or a state through it, takes a graph or a tree that is not `const`.

### Edges through a `const` vertex iterator

A `vertex_iterator` that is itself `const`, such as `const auto it = graph.FindVertex(1);` on a graph that is not `const`, gives a vertex that can be changed, as a `const` pointer to an object does. So `it->edge_begin()`, `it->edge_end()` and `it->FindEdge()` return an `edge_iterator`, where 3.x returned a `const_edge_iterator`, and `*it` is a `Vertex&`. An `edge_iterator` converts to a `const_edge_iterator`, so code that only declares one compiles unchanged. A program stops compiling where both types have to be the same:

| 3.x | 4.0 |
|---|---|
| `Graph<S>::const_edge_iterator first = it->edge_begin();`<br>`std::count_if(first, it->edge_end(), test)` | declare both ends with one type: `Graph<S>::const_edge_iterator last = it->edge_end();`, or both with `auto` |
| `auto edge = it->edge_begin();`, then `edge = other->edge_begin();` with an iterator of a `const` graph | declare `edge` as a `const_edge_iterator` |

### An integer state with an indexer of the caller's

`Graph<int, double, MyIndexer>` no longer compiles, also when `MyIndexer` returns the integer itself. An integer state is its own vertex id, and only the default indexer is accepted for it: write `Graph<int>`. A state whose id differs from its value is a struct:

```cpp
struct Cell {
    int value;
};
struct CellIndexer {
    int64_t operator()(const Cell& cell) const { return 1000 + cell.value; }
};
Graph<Cell, double, CellIndexer> graph;
```

### Four uses the compiler now refuses

Each compiled in 3.x and failed when the program ran.

| Use | 3.x | 4.0 |
|---|---|---|
| A graph whose `StateIndexer` is a pointer to a function | stopped at the first vertex: the pointer was null | does not compile; give a class with a call operator |
| A state, a cost, an indexer, an attribute value or a queue element aligned more strictly than `std::max_align_t`, built as C++11 or C++14 | stored misaligned by the compiler's own `operator new`, which is undefined behaviour | does not compile; build as C++17, or with `-faligned-new` on GCC or Clang. A program whose own `operator new` aligns for the type defines `XMOTION_GRAPH_ALLOCATION_IS_ALIGNED` |
| A state whose only `id` or `id_` is a static member or an enumerator, with `DefaultIndexer` | every state was the same vertex | does not compile; give the state an id of its own, or an indexer |
| A cost type of GCC's `__float128` without a specialization of `CostTraits`, in the GNU dialect | compiled in a build with `NDEBUG`, and not in a build with assertions. `std::numeric_limits` does not describe the type, so the cost of a vertex not reached was 0 and a search returned no path | does not compile, as under a strict `-std`; specialize `CostTraits` for it, as for a class |

### `SearchLimits(max_expansions, timeout_ms)`

The constructor of two numbers is removed, because one of its numbers changed meaning: 0 was "no limit" and is now a limit of zero. A limit that is not set holds `SearchLimits::kNoLimit`.

| 3.x | 4.0 |
|---|---|
| `SearchLimits(1000, 0)` | `SearchLimits::MaxExpansions(1000)` |
| `SearchLimits(0, 50)` | `SearchLimits::Timeout(50)` |
| `SearchLimits(1000, 50)` | `SearchLimits limits; limits.max_expansions = 1000; limits.timeout_ms = 50;` |
| `limits.timeout_ms = 0;` to lift the limit | `limits.timeout_ms = SearchLimits::kNoLimit;` |

A caller that passes the time it has left got a search without a limit when that time reached 0. It now gets a search that expands its start and stops. A search of `Dijkstra`, `AStar`, `BFS` or `DFS` whose start or goal is not in the graph still expands nothing. The same change holds for a negative number of a signed integer type given to `Timeout()` or `MaxExpansions()`, the time left to a deadline that has passed. In 3.x it became a very large limit. A `std::atomic` is not of an integer type: pass its `load()`. The [API reference](../design/api.md#searchlimits) lists the other arguments that are converted as before. A program that passed `-1` for "no limit" passes `SearchLimits::kNoLimit`. The difference of two unsigned numbers still wraps around to a very large one. With unsigned time stamps, compare the two before the subtraction:

```cpp
auto limits = SearchLimits::Timeout(now < deadline ? deadline - now : 0);
```

### Names that nothing in the library used

| 3.x | 4.0 |
|---|---|
| `Graph::GetEdgeCountStd()` | `Graph::GetEdgeCount()`, which it returned |
| `DynamicPriorityQueue::GetQueueElementNumber()` | `size()`, which returns the same number |
| `Edge::PrintEdge()`, `Vertex::PrintVertex()`, `DynamicPriorityQueue::PrintQueue()` | none: the library writes nothing to standard output. Print `edge.src->vertex_id`, `edge.dst->vertex_id` and `edge.cost` |
| `SearchError`, `MemoryError`, `UnsupportedOperationError` | none: the library threw none of them. A lack of memory is `std::bad_alloc` |
| `Edge::GraphType`, `Vertex::GraphType` | `Graph<State, Transition, StateIndexer>` |

### `graph/impl/debug_checks.hpp` and namespace `xmotion::debug`

The header held `AssertValidEdgeCost`, `AssertValidHeuristic`, `AssertValidGCost` and `AssertCostNotOverflowed`, which stopped a program built without `NDEBUG`, and the tests `IsFinite` and `IsNonNegative` that they used. It is gone. A search now throws `InvalidArgumentError`, with and without `NDEBUG`, for each value those assertions looked at: see the rows of [Changed Results](#changed-results) for an edge cost, a path cost and a heuristic value. A program that called one of the functions writes its own `assert`, with `std::isfinite` and a comparison with zero.

## Names the Headers No Longer Leak

These were helpers of `include/graph/impl/default_indexer.hpp`, never an interface. A program that used one through a library header now declares its own.

| 3.x | 4.0 |
|---|---|
| `void_t` in the global namespace | none: declare your own, or use `std::void_t` from C++17 |
| `std::enable_if_t`, which the header added to namespace `std` for C++11 | none: write `typename std::enable_if<...>::type`, or use the standard's own from C++14 |
| the macros `GENERATE_HAS_MEM_VAR` and `GENERATE_HAS_MEM_FUNC` | none: the header no longer leaves them defined |
| `xmotion::is_shared_ptr` | none |
| `xmotion::check_GetId`, `check_id`, `check_id_`, `has_memvar_id`, `has_memvar_id_`, `HasMember_id` and `HasMember_id_` | none |
| `std::cout` and `std::endl`, through any header of the library: none includes `<iostream>` now | include `<iostream>` |
| `std::unordered_map`, through `graph/edge.hpp` alone | include `<unordered_map>`. `graph/vertex.hpp` and `graph/graph.hpp` still include it |
| `std::numeric_limits`, through `graph/vertex.hpp` alone | include `<limits>`. `graph/graph.hpp` still includes it |
| names of other standard headers, such as `std::string`, `std::runtime_error` and `std::printf`, through `graph/edge.hpp` or `graph/vertex.hpp` alone. Which names came depends on the standard library | include the header of each name the program uses |
| `std::list`, through `graph/impl/dynamic_priority_queue.hpp` alone | include `<list>` |
| `assert`, through `graph/search/dijkstra.hpp` or `graph/search/astar.hpp`: no header of the library includes `<cassert>` now | include `<cassert>` |

## Names the Headers Add

4.0.0 adds five namespaces to `xmotion`, for the library's own use: `cost_checks`, `graph_detail`, `indexer_detail`, `queue_detail` and `storage_checks`. A program that writes `using namespace xmotion;` and has a namespace, a type or a function of one of these names at global scope gets an error that the name is ambiguous. Write `::` in front of the program's own name, or replace the directive with a `using` declaration for each name of the library.

4.0.0 also adds members to its classes, some of them protected or private. In a class derived from a library class, such as `Graph`, a member hides a function of the same name outside the class. A call of the program's own `FindEdgeById()` or `EdgeWeightDefect()` from such a class now names the library's member: it fails to compile, or calls the library's function where the arguments fit. Write `::`, or the namespace of the program's function, in front of the call.

## Other Programs That Stop Compiling

- **A program that takes the address of a member function.** Some functions now have a form for a `const` object beside the other, such as `Vertex::GetNeighbours()`, `Graph::GetAllEdges()` and `Tree::GetRootVertex()`, so `auto f = &Tree<State>::GetRootVertex;` is ambiguous. `RemoveUndirectedEdge()` of `Graph` and `Tree` returns another type, a count. Each search function of `Dijkstra` has one parameter more, the comparator of costs. Some functions that copy a caller's type are no longer `noexcept`, such as `SearchStrategy::GetPriority()`, so from C++17 a pointer to a `noexcept` member function does not take their address. Call the function from a lambda.
- **A program that uses the result of `RemoveUndirectedEdge()` of `Graph` or `Tree` as a `bool`.** The result is a `std::size_t`, the number of directed edges removed. It means "something was removed" where it converts to `bool`: in a condition, beside `&&`, `||` and `!`, in `bool removed = ...`, and in the `return` of a function that returns `bool`. Everywhere else it is a number. Some such programs stop compiling, such as a lambda that also returns `false`, or `std::max(false, ...)`. **Others compile without a warning and give another answer:** with both directions removed the count is 2, so `ok &= graph.RemoveUndirectedEdge(a, b)` makes `ok` false, and a comparison with `true` is false. Look at every call whose result is used. Write `graph.RemoveUndirectedEdge(a, b) != 0` for "something was removed", or `== 2` for both directions of a `Graph`, which is what `true` meant in 3.x.
- **A program that takes the address of `SearchLimits::Timeout()` or `SearchLimits::MaxExpansions()` without naming its type**, such as `auto f = &SearchLimits::Timeout;` or a `std::function` made from the name. Each has a second form now. Write `SearchLimits (*f)(size_t) = &SearchLimits::Timeout;`.
- **A type that cannot be copied as the standard asks.** A state, a cost, an indexer, a comparator and a queue element have to be *CopyConstructible* and *CopyAssignable*. A type outside these requirements that 3.7.0 took, such as one that copies only from an object that is not `const`, can stop compiling ([ADR 0027](../adr/0027-what-a-type-given-to-the-library-must-provide-for-a-copy.md)).
- **`Tree::GetVertexDepth(state)` with an indexer whose call operator is not `const`.** The function is `const` now, as most look-ups by state already were. Make the call operator of the indexer `const`.
- **`template class SearchContext<State, Cost>;` or `template struct SearchContext<State, Cost>::SearchVertexInfo;` for a cost type without a specialization of `CostTraits`.** Such a line makes every member function, and `GetGCost()` returns `CostTraits<Cost>::infinity()`. Specialize `CostTraits` for the type, or remove the line: a search makes the functions it needs.
- **A program built with `-fno-exceptions`.** No search compiled so with 3.x. With GCC some functions of `Graph`, `Tree` and `DynamicPriorityQueue` did, and do not now, because they undo a change or report an error with an exception. Clang refused `graph/graph.hpp` as a whole and accepted the header of the queue, which it refuses now. Among the functions are `Graph::AddEdge()` and `GetEdgeWeight()`, a copy of a graph or a tree, and `Peek()` and `Pop()` of the queue. The library needs exceptions.
- **Two forms in the table of "Changed Results"** below, which say so: `GetGCost<>()` with empty angle brackets, and a strategy class that is not derived from `SearchStrategy`.

## Kept and Relabelled

The overloads that take no `SearchContext` stay. 3.x called them "legacy" and "not thread-safe". Each makes a context for the call, so several threads may call them on a graph that no thread changes. A caller that searches repeatedly passes a context of its own, which keeps its memory between searches.

## The Library Added with `add_subdirectory`

A project that adds the library with `add_subdirectory` no longer gets the library's samples built, and `make install` of that project no longer installs the library's headers and package files. A project that installs an export set with a target that links `xmotion::graph` writes `set(GRAPH_INSTALL ON)` before the `add_subdirectory` line. Such a project also no longer finds `BUILD_SAMPLES`, `STATIC_CHECK`, `COVERAGE_CHECK`, `ENABLE_ASAN`, `ENABLE_UBSAN` and `ENABLE_TSAN` in its cache: the library declares the options of its own build only when it is the project being built. `BUILD_SAMPLES` was `ON` there, so a project that asks for it without an option of its own now has it off. The library built by itself installs as before.

The library also leaves three settings of such a project alone, which 3.x changed:

- **The build type.** 3.x set `CMAKE_BUILD_TYPE` to `Release` in the project's cache when the project had set none. A project that relied on that now builds without optimization. Set the build type in the project.
- **`BUILD_TESTING`.** 3.x defined it as `OFF` before the project's own `include(CTest)`, which then kept it. It is now what the project or CTest makes it, `ON` by default.
- **CPack.** 3.x wrote its package settings into the project's build.

## Changed Results

A row that says a function throws for a NaN or an infinite value need not hold in a build with `-ffinite-math-only`, which `-ffast-math` includes: see [Edge Costs a Search Refuses](advanced_features.md#edge-costs-a-search-refuses).

These calls return something else. Two rows say that the call no longer compiles.

Some searches throw now where 3.x returned a path or nothing. A program that searches in a `std::thread` catches the exception inside the thread's function: one that leaves it ends the program. [Exceptions in a Thread](../design/thread_safety.md#exceptions-in-a-thread) shows how.

| Call | 3.x | 4.0 |
|---|---|---|
| `Tree::GetVertexDepth(v)` for a vertex with no path from the root | the depth inside its detached branch | `-1` |
| `Tree::GetParentVertex(v)` for the top of a detached branch | undefined behaviour: a read of an empty list | `vertex_end()` |
| `Tree::IsValidTree()` and `Tree::GetTreeHeight()` on a chain of 300,000 vertices | a call-stack overflow | the answer |
| `Tree::GetTreeHeight()` when the edge lists were changed by hand and a walk over the edges from the root meets a vertex twice: a cycle that the root reaches, or a vertex with two parents | a call-stack overflow for a cycle, else a height | `-1` |
| `Tree::GetTreeHeight()` | allocated nothing | allocates memory for each vertex below the root, can throw `std::bad_alloc`, and takes longer, up to about 30 times as long in measurements |
| `AddEdgeWithResult()` and `AddUndirectedEdgeWithResult()` of `Graph`, and `Tree::AddEdgeWithResult()`, when, while the call adds the edge, memory runs out or a copy throws, and for the two of `Graph` also when the indexer or `GetId()` of the state throws | `false` | the exception. `Tree::AddEdgeWithResult()` still returns `false` for an edge that would break the tree |
| `Graph::RemoveUndirectedEdge(a, a)` when the graph holds the edge from `a` to itself | removed it and returned `false` | removes it and returns 1 |
| `Graph::RemoveUndirectedEdge(a, b)` when the graph holds one of the two directions | removed it and returned `false` | removes it and returns 1 |
| `Graph::RemoveUndirectedEdge(a, b)` when the graph holds both directions | `true` | 2: the return type is `std::size_t`, the number of directed edges removed. `ok &= ` with this result gives `false`; see "Other Programs That Stop Compiling" |
| `AStar::SearchMultiGoal()` and `Dijkstra::SearchMultiGoal()` when the start is one of the goals | left the start marked as in the open list and not checked | leaves it checked, as any expanded vertex |
| `AStar` on a graph whose cost type gives another type when two costs are added, such as `short`, `uint8_t`, `char16_t`, `char32_t` or `wchar_t` | a path, not always a shortest one | a shortest path |
| `Graph::ValidateEdgeWeight()` for a `__float128` weight that is NaN or infinite, in GCC's GNU dialect | threw `InvalidArgumentError`: the weight was tested as a `double` | does not throw, as under a strict `-std`: the type is not an arithmetic cost type ([ADR 0026](../adr/0026-the-arithmetic-cost-types-are-the-standard-floating-types-and-the-integer-types.md)) |
| `Graph::ValidateEdgeWeight()` for a finite `long double` weight beyond the range of `double`, such as `1e400L` | threw `InvalidArgumentError`: the weight was tested as a `double` | returns: the weight is tested in its own type |
| `SearchLimits::Timeout(n)` and `SearchLimits::MaxExpansions(n)` for a negative `n` of a signed integer type | a very large limit; no limit for -1 | a limit of 0: the search, if its start and goal are in the graph, expands its start and stops ([ADR 0028](../adr/0028-a-negative-limit-is-a-limit-of-zero.md)) |
| the context after a search that returned at once, such as one whose start is not in the graph | what the search before it left | reset, as after any search |
| `context.HasStartVertex()`, `GetNodesExpanded()`, `IsMultiGoalSearch()` and the context attributes after `context.Clear()` | those of the last search | none, as in a new context |
| `context.IsMultiGoalSearch()` after `BFS::SearchMultiGoal()` or `DFS::SearchMultiGoal()` | `false` | `true` if the search started, as after `Dijkstra` and `AStar` |
| `Tree::IsValidTree()` when the edge lists hold a cycle that the root does not reach | `true` | `false` |
| `b` after `a = std::move(b)` on two trees | `a`'s old vertices under `b`'s old root id | `a`'s old tree, root included |
| `Graph::ValidateStructure()` on a graph whose edge lists were changed directly | reported a missing back reference and an edge to a vertex that is not in the graph. It followed an edge's pointer to find that, so a null one ended the program | also reports a back reference without an edge, one listed twice, parallel edges, a wrong edge source, and a null pointer or one to a vertex that is gone. It allocates memory, and takes longer on most graphs, up to about 60 times as long in measurements |
| `Graph::GetEdgeWeight(a, b)` and `Tree::GetEdgeWeight(a, b)` when there is no edge from `a` to `b` | `Transition{}`, which is 0 for a number | throws `ElementNotFoundError`; `HasEdge(a, b)` is the test |
| `Graph::AddEdgeWithResult(a, b, c)` when the edge is there | assigned the cost and returned `true` | assigns the cost and returns `false` |
| `Graph::AddEdgeWithResult(a, b, c)` and `Graph::AddUndirectedEdgeWithResult(a, b, c)` when `a` or `b` is not in the graph | added nothing and returned `false` | adds the vertex and the edge, as `AddEdge()` does, and returns `true` |
| `Graph::AddUndirectedEdgeWithResult(a, b, c)` when one or both directions are there | assigned the cost, added the direction that was missing and returned `true` | does the same to the graph and returns `false` |
| `Dijkstra` and `AStar` with an arithmetic cost type, when the search looks at an edge of negative or NaN cost | a path that need not be the shortest, or no path | throws `InvalidArgumentError` naming the edge |
| `Dijkstra` and `AStar` with an arithmetic cost type, when the search looks at an edge of infinite cost | a build with `NDEBUG` passed over the edge; a build with assertions stopped the program | throws `InvalidArgumentError` naming the edge. To block a passage, remove the edge |
| `AStar` with an arithmetic cost type, when the heuristic returns a value that is negative, NaN or infinite | a build with `NDEBUG` searched with the value, and could return a path that is not the shortest. A build with assertions stopped the program when it relaxed an edge to such a vertex, if the value was still negative, NaN or infinite once converted to the cost type: -0.5 over `int` costs passed, as 0 | throws `InvalidArgumentError` naming the vertex and the goal, with and without `NDEBUG`, for the value as the heuristic returns it. Give a vertex that cannot reach the goal a large finite value |
| `AStar` with an arithmetic cost type, when the heuristic returns a value of another arithmetic type that is outside the range of the cost type, such as `1e18` over `int` costs | converted the value: another number for an integer, undefined behaviour for a floating-point value | throws `InvalidArgumentError` naming the vertex and the goal |
| `Graph::ValidateEdgeWeight(w)` for a negative `w` of an arithmetic type | returned | throws `InvalidArgumentError` |
| a search on a graph with a vertex of id -1, through that vertex, to it or from it | no path | the path |
| `info.SetParent(-1)` on a context filled by hand | the vertex has no parent | the vertex has the parent -1; write `info.ClearParent()`, or set no parent at all |
| `context.SetStartVertexId(-1)` | the context has no start | the start is the vertex -1. No function clears the start alone; `Reset()` and `Clear()` clear it with the rest |
| `info.HasAttribute("parent_id")` for the start vertex after a search | `true`, and the attribute read -1 | `false` |
| `context.ReconstructPath(graph, id)` when the context holds nothing for `id` | throws `ElementNotFoundError` | an empty path. If `id` is the start, which `SetStartVertexId(id)` can name on a context filled by hand, the path of that one vertex |
| `context.ReconstructPath(graph, id)` on a context with no start set, because it was filled by hand or reset after a search, for the one vertex without a parent | the path of that one vertex | an empty path; call `SetStartVertexId(id)` to name the start |
| `context.ReconstructPath(graph, id)` on a context filled by hand, when the parent links end at a vertex the context holds nothing for | throws `DataCorruptionError` for a parent cycle, if the context holds fewer entries than the path has vertices | the path, which begins at that vertex |
| `info.GetGCost()` on a context whose cost type is not `double` | `CostTraits<double>::infinity()` for a cost that a search stored or that was set from a value of the cost type. A cost set from a `double` was read back as that `double` | the cost, in the cost type of the context. The setter converts to that type: on a context of `int` costs, `info.SetGCost(2.6)` followed by `info.GetGCost()` gives 2. The same holds for `context.SetGCost(id, cost)` and `context.GetGCost(id)`, and for `h_cost` and `f_cost` |
| `info.GetGCost<>()` and `context.GetGCost<>(id)`, with empty angle brackets | the cost as a `double` | does not compile; write `GetGCost()` or name the type |
| `info.SetGCost(0)` on a context of `double` costs | stored an attribute of type `int`; the cost read as not set | sets a cost of 0.0 |
| `info.GetGCost<T>()` and `context.GetGCost<T>(id)`, where the cost was set from a value of type `T` and `T` is not the cost type, such as `info.SetGCost(3)` and `info.GetGCost<int>()` on a context of `double` costs | the value | `CostTraits<T>::infinity()`: the setter converted the value to the cost type. Read it with `GetGCost()`. `info.GetAttribute<T>("g_cost")` throws `std::bad_cast` for the same reason. `h_cost` and `f_cost` follow |
| `SearchLimits::MaxExpansions(0)`, `SearchLimits::Timeout(0)`, or a field of `SearchLimits` assigned 0 | no limit | the search, if its start and goal are in the graph, expands its start and stops: the path if the start is the goal, "cannot be reached" if no vertex is left to expand, as where the start has no edge to another vertex, else `limit_reached` |
| `limits.max_expansions` and `limits.timeout_ms` of a limit that is not set | 0 | `SearchLimits::kNoLimit` |
| a `Dijkstra` or `AStar` search with limits, from a start to a goal that are both in the graph, whose timeout passes before the first expansion | no path, `limit_reached`, 0 expansions | the start is expanded first, which is 1 expansion: the path if the start is the goal, "cannot be reached" if no vertex is left to expand, as where the start has no edge to another vertex, else `limit_reached` |
| a `BFS` or `DFS` search with a timeout, on a context that an earlier search filled | the timeout counted the time to reset the context, so a search after a large one could report `limit_reached` at once, or at its first look at the clock | the timeout starts after the reset, as it did in `Dijkstra` and `AStar`: the search goes on, and the call can take longer than before by the time of the reset. For a deadline, give a shorter timeout |
| `traversal::SearchBudget::Exhausted(n)` in a loop of the program's own, with a timeout other than 0 that has passed | `true` where `n` is a multiple of 100, 0 included | `true` where `n` is 1, 101, 201 and so on, and never at 0: ask it at every count, or a loop that asks at every hundredth does not stop. A timeout of 0, which was no limit, gives `true` at every count but 0 |
| a search called with a null graph pointer, other than `SearchAlgorithm::Search()` | an empty path, `false`, or `found == false` | throws `InvalidArgumentError` |
| `SearchContext::ReconstructPath()` with a null graph pointer | read through the pointer for a goal the search reached; for another it did so too, gave an empty path or threw `ElementNotFoundError` | throws `InvalidArgumentError` |
| A search with a comparator that reverses the order of costs, such as `std::greater` | returned an empty path | throws `InvalidArgumentError`, unless the search cannot start: its start or its goal is not in the graph, or none of its goals is. It then returns its empty result, as before. `SearchAlgorithm::Search()`, `SearchWithResult()` and `SearchWithLimits()` take a goal of `vertex_end()` as one that the search does not reach, and throw |
| Dijkstra or A\* with an integer cost type, when a path cost reaches or passes `CostTraits<Cost>::infinity()`, by default the largest value of the type | undefined behaviour for a signed type, a wrong path for an unsigned one, or no path | throws `InvalidArgumentError` |
| Dijkstra or A\* with a floating-point cost type, when a path cost reaches or passes `CostTraits<Cost>::infinity()`, by default the largest finite value of the type | no path in a build with `NDEBUG`; a build with assertions stopped the program at a sum that was infinite | throws `InvalidArgumentError`. Use smaller costs, or remove an edge that stands for a blocked passage |
| `SearchWithResult`, `SearchWithLimits` or `SearchMultiGoal` of `BFS`, of `DFS`, or of `SearchAlgorithm` with a strategy of your own, with an integer cost type, when the sum of the edge costs of the path leaves the range of the type | undefined behaviour for a signed type, a wrapped `total_cost` for an unsigned one | throws `InvalidArgumentError` |
| a `DFS` search with a timeout that passes while the search is on its way back from a branch | ran to its end, however long that took, and reported "cannot be reached" | reads the clock once in 100 steps. It stops at the first reading after the timeout and reports `limit_reached`, or ends before that with its answer |
| a search with a timeout that passes after its start is expanded, when the search makes fewer than 101 expansions | ran to its end and reported what it found | reads the clock once in 100 edges as well, so it can stop and report `limit_reached` |
| `Search`, `SearchWithResult` or `SearchWithLimits` of `SearchAlgorithm` with a strategy whose `IsGoalReachedImpl` accepts a vertex other than the goal it was given; `SearchMultiGoal` does not ask the strategy | no path, or the path to the goal it was given | the path to the vertex the strategy accepted |
| a search of `SearchAlgorithm` with a strategy class that is not derived from `SearchStrategy`, or derives from it privately, and has the functions the loop of 3.x called | the path | does not compile: the loop also asks `AcceptsEdgeCost()`. Derive the class publicly from `SearchStrategy`, which gives the default, as `docs/design/architecture.md` describes a strategy |
| `SearchContext::GetGCost<T>(id)` for a vertex the context holds nothing for, with a cost type for which the program specializes `CostTraits` | `std::numeric_limits<T>::max()`, which is a default-made value for a class and reads as "reached at no cost" | `CostTraits<T>::infinity()` |
| An attribute of an `AttributeMap` of the program's own, set from a `const` temporary, such as the result of a function that returns `const V` | was stored as a `const V`, which `GetAttribute<const V>()` read | is stored as a `V`, which `GetAttribute<V>()` reads |
| `std::iterator_traits<Graph::const_vertex_iterator>::value_type` | `const Vertex` | `Vertex`, as the standard's containers give |
| `AStar::SearchMultiGoal()` | never called its heuristic | calls it once for each entry of the goal list that names a vertex, at each vertex it estimates; a heuristic that is not consistent can now give a path that is not the shortest |
| `DynamicPriorityQueue::Pop()` or `Peek()` on an empty queue | a default-constructed element | throws `std::out_of_range` |
| `context.IncrementContextCounter(key)` when the attribute holds a value that is not an `int64_t`, such as an `int` | replaced the value with 1 and returned 1 | throws `std::bad_cast`; the value stays. Set a counter's first value as `int64_t` |
| `context.IncrementContextCounter(key)` when the counter holds the largest `int64_t` | undefined behaviour | throws `std::overflow_error`; the value stays |
| `Tree::AddRoot(state)` on a tree that has vertices and no root | `vertex_end()` | the root: the vertex the state names if it has no parent, or a new vertex if it names none. `vertex_end()` if the state names a vertex that has a parent |
