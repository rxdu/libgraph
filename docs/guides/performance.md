# Performance Guide

This guide names the programs in the repository that measure the library, says how to get figures worth comparing, and gives the practices that keep a search fast.

This page used to describe a set of scripts, a large-scale benchmark program and a graph generator class that the repository does not hold, with sample output from them; that text was wrong and is withdrawn. It also gave typical times, a gain from context reuse and a memory figure for each graph size; no measurement in the repository supports them, and they are withdrawn. [ADR 0012](../adr/0012-the-open-list-keeps-a-vertex-s-slot-number-in-its-search-info.md) has the measured time and allocations of one search on a new and on a reused context.

## Programs That Measure

A build with `-DBUILD_TESTING=ON` makes all three in `build/bin/`. CTest runs none of them, and neither does CI: a figure depends on the machine and its load. [Testing](../design/testing.md#timing-tests) says how they relate to the other tests.

| Program | What it reports | Source |
|---|---|---|
| `search_bench` | The time, the number of allocations and the bytes allocated of one search on a grid with random edge costs, on a new context and on a reused one | `tests/benchmark/search_bench.cpp` |
| `timing_tests` | Tests that assert on wall-clock time: construction and search times as a graph grows, search times on graphs chosen to be hard, and how the time of single operations grows with the graph, the context or the queue | `tests/benchmark/performance_scaling_test.cpp`, `tests/benchmark/timing_bounds_test.cpp`, `tests/benchmark/cost_growth_test.cpp` |
| `test_unified_benchmarks` | Times of edge lookup, vertex removal, context use and concurrent searches on small graphs, and of construction, search and the bytes a graph holds as it grows. It counts the bytes in its own `operator new` | `tests/devel_test/test_unified_benchmarks.cpp` |

### One Search

`search_bench` is the program to quote a figure from. Its header gives the command that builds it optimised.

```bash
g++ -std=c++11 -O2 -Iinclude tests/benchmark/search_bench.cpp -o search_bench
./search_bench            # a 150 by 150 grid, 31 rounds
./search_bench 300 51     # a 300 by 300 grid, 51 rounds
```

Each time is the median and the minimum over the rounds. The allocation figures are those of the last round.

### Timing Tests

```bash
cd build
./bin/timing_tests
./bin/timing_tests --gtest_filter='PerformanceScalingTest.*'
```

A failure here on a loaded machine says nothing about the library. Run them again on an idle one before reading a failure as a regression.

### The Combined Report

```bash
./scripts/run_unified_benchmarks.sh
```

The script builds `test_unified_benchmarks` in `build/` if it is missing, runs it with a time limit of ten minutes, and writes one report to `performance_results/` under the repository root, named by the time of the run. To compare two runs, compare their two reports with `diff -u`.

## Figures Worth Comparing

- Build optimised. `search_bench` is built at `-O2` by the command above; for the other two, configure with `-DCMAKE_BUILD_TYPE=Release`.
- Run on the same machine, idle, before and after a change.
- Run more than once and compare medians.
- Measure with the state and cost types of the application. The memory of a graph grows with its vertices and edges, O(V + E), and its hash table does not shrink when vertices are removed. Each search context adds an entry for each vertex it has met since it was made or cleared.
- When a figure goes into a doc, give the program, the command, the date and the machine beside it.

## Expected Complexity

| Operation | Complexity |
|-----------|------------|
| Graph construction | O(V + E) for a graph of bounded out-degree; adding an edge between two vertices of the graph costs the out-degree of its source |
| Dijkstra search | O((V + E) log V) |
| BFS | O(V + E) |

## Practices

### Context Reuse

For repeated searches, reuse one `SearchContext` in each thread:

```cpp
SearchContext<State, Transition, Indexer> context;
context.Reserve(graph.GetVertexCount());

for (const auto& query : queries) {
    // Each search resets the context first: it clears the last search and keeps the entries
    auto path = Dijkstra::Search(graph, context, query.start, query.goal);
}
```

A context keeps an entry for every vertex id it has met since it was made or cleared, also for a vertex that the graph no longer has. On a graph whose vertices come and go with new ids, such as a map that moves with the robot, a reused context grows without a bound. Clear it when it holds far more entries than the graph has vertices:

```cpp
if (context.Size() > 2 * graph.GetVertexCount()) {
    context.Clear();
}
```

`Clear()` frees every entry, and the next searches allocate theirs again, so call it outside the time-critical part. It does not make the hash table smaller; assign a new `SearchContext` to give that back too. Where there is no such moment, give a new vertex the id of one that was removed: the context then needs no more entries than the graph has had vertices at one time.

### Reserving

`reserve` and `Reserve` size a hash table ahead of time, so that it does not rehash as it fills. Neither allocates the vertices or the search entries themselves. A call can also make a table smaller that has grown larger, though never too small for what it holds, so give the largest number it is to hold.

```cpp
// Reserve graph capacity before bulk inserts
graph.reserve(expected_vertices);

// Reserve the context's table before search
context.Reserve(graph.GetVertexCount());
```

A context allocates one entry for each vertex a search meets for the first time. [Warming the context](real_time_planning.md#1-warm-the-context) makes the entries of a whole graph before the first search. A later search on the same context that meets only those vertices allocates for these things:

- The path it returns.
- In `Dijkstra` and `AStar`, the two arrays of its open list, and their growth. [ADR 0012](../adr/0012-the-open-list-keeps-a-vertex-s-slot-number-in-its-search-info.md) counts these and the path for a `Dijkstra` search with one goal.
- In `DFS`, its stack, which grows by doubling.
- In `BFS`, its queue, a `std::deque`. However few entries the queue holds at one time, the number of its allocations grows with the vertices the search reaches. Measured with the GNU C++ library on a 64-bit machine, it is about one for every 64 of them.
- In `SearchMultiGoal`, a set of its goals, and in `Dijkstra` and `AStar` a list of them too: about one allocation for each different goal, and a few more.

If the search meets more vertices than the context's list of the vertices a search has met has room for, that list grows as well, in one allocation or a few. A context that is made without a size has room there for 1000. `Reserve(n)` makes room for `n`, and has to be called again for a context that was moved from. So call it with the number of vertices of the graph before a search that must not allocate more than it has to. The library adds nothing else of its own.

The types and functions of the program add theirs. A search makes costs, by their default constructor and by `CostTraits<Cost>::infinity()`. It also copies some of what the program gives it: costs, a comparator of costs, the heuristic in A*, and states. The states are those of the path, and the start, the goal and the goals of `SearchMultiGoal` where they are given as states and not as ids. A type that allocates where it is made or copied, such as a state or a lambda that holds a `std::vector` by value, adds those allocations. For a cost no bound is given: the number can grow with the vertices and edges a search meets, on a filled context too. A function adds what it allocates, such as a heuristic that takes its states by value.

### Algorithm Selection

| Graph Type | Recommended Algorithm |
|------------|----------------------|
| Weighted, with heuristic | A* |
| Weighted, no heuristic | Dijkstra |
| Unweighted | BFS |
| Traversal/reachability | DFS |
