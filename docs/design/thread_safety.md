# Thread Safety Design

This document describes the thread safety architecture in libgraph for concurrent graph operations.

## Overview

libgraph supports concurrent read-only searches on shared graphs through external SearchContext. This design enables multiple threads to perform pathfinding operations simultaneously without synchronization overhead.

## Design Rationale

### Problem Analysis

A search needs temporary state for each vertex it meets:
- The cost of the path to it
- The vertex before it on that path
- Whether the search has met it, and whether it has finished with it

Storing this state inside graph vertices creates race conditions when multiple threads search concurrently.

### Solution: External Search Context

The state of each vertex is in a `SearchContext`, outside the graph, and each thread has a context of its own. The open list, the queue of `BFS` and the stack of `DFS` are local to the call.

- **Thread Isolation**: Each search context is independent
- **Concurrent Reads**: Multiple threads can search the same const graph
- **Memory Efficiency**: A search stores data only for the vertices it visits
- **Reuse**: A context that is reset keeps the entries it made, until `Clear()`; [Reserving](../guides/performance.md#reserving) says what a later search still allocates

## Architecture

### SearchContext

A `SearchContext` maps a vertex id to a `SearchVertexInfo`, which holds what one search knows about that vertex. [API Reference](./api.md#searchcontext-class) lists the members of both.

### Thread-Safe Search Pattern

```cpp
void concurrent_search(const Graph<Location>& graph) {
    try {
        // Each thread creates its own context
        SearchContext<Location> context;

        // Graph accessed as const - read-only
        auto path = Dijkstra::Search(graph, context, start, goal);
    } catch (const std::exception& e) {
        // An exception that leaves a std::thread ends the program
    }
}
```

## Usage Patterns

### Basic Concurrent Searches

```cpp
const Graph<Location> map = BuildGraph();  // Immutable after construction

std::vector<std::thread> workers;
for (int i = 0; i < num_threads; ++i) {
    workers.emplace_back([&map, &starts, &goals, i]() {
        try {
            SearchContext<Location> context;  // Thread-local
            auto path = Dijkstra::Search(map, context, starts[i], goals[i]);
            ProcessPath(path);
        } catch (const std::exception& e) {
            ReportFailure(i, e.what());  // Must not throw
        }
    });
}

for (auto& t : workers) t.join();
```

#### Exceptions in a Thread

A search can throw: `Dijkstra` and `AStar` refuse an edge cost of an arithmetic type that is negative, NaN or infinite, for example ([Edge Costs a Search Refuses](../guides/advanced_features.md#edge-costs-a-search-refuses)), the caller's own types and functions can throw, and a search or the making of its context can run out of memory. An exception that leaves the function of a `std::thread` ends the whole program. Make the context and run the search inside a `try` block of that function, as above, or run the search with `std::async`, whose future hands the exception to the thread that calls `get()`.

### Context Reuse for Performance

```cpp
SearchContext<Location> context;
context.Reserve(graph.GetVertexCount());  // Hash buckets, so the table does not rehash

for (const auto& query : search_queries) {
    // Each search resets the context first: it clears the state and keeps the memory
    auto path = Dijkstra::Search(graph, context, query.start, query.goal);
}
```

### Using std::async

```cpp
std::vector<std::future<Path<Location>>> futures;
for (const auto& query : queries) {
    futures.push_back(std::async(std::launch::async, [&graph, query]() {
        SearchContext<Location> context;
        return Dijkstra::Search(graph, context, query.start, query.goal);
    }));
}

for (auto& future : futures) {
    auto path = future.get();
    // Process path...
}
```

## Thread Safety Rules

### Safe Operations (No Synchronization Required)

- Multiple concurrent searches on the same const graph
- Each thread using its own SearchContext
- Reading graph structure (vertex count, edge iteration, etc.)

### The Caller's Code in Concurrent Searches

Searches that run at once run the caller's code on several threads. That is every member and operator of the caller's types, their constructors, copies, assignments and destructors included, and every function the caller gives:

- the state type, the cost type and the `CostTraits` of the cost type
- the indexer of the graph
- the comparator and the heuristic, which a search copies as well
- the functions of a strategy object given to `SearchAlgorithm`

The library puts no lock around any of them, so each must be safe to run on several threads at once. A state, a cost or a comparator whose construction, copy or destruction changes a counter that is not atomic, or a heuristic that writes to a cache, is a data race.

### Unsafe Operations (Require External Synchronization)

- Graph modifications (AddVertex, AddEdge, RemoveVertex, etc.)
- Sharing a SearchContext between threads
- Modifying graph while searches are in progress

### Thread-Safe Graph Wrapper (Optional)

For use cases requiring concurrent modifications. The library needs C++11; this sketch needs C++17, for `std::shared_mutex` and the deduced return type:

```cpp
template<typename State, typename Transition = double>
class ThreadSafeGraph {
private:
    Graph<State, Transition> graph_;
    mutable std::shared_mutex mutex_;

public:
    // Exclusive write access
    void AddVertex(const State& state) {
        std::unique_lock<std::shared_mutex> lock(mutex_);
        graph_.AddVertex(state);
    }

    // Shared read access (concurrent searches)
    template<typename... Args>
    auto Search(Args&&... args) const {
        std::shared_lock<std::shared_mutex> lock(mutex_);
        SearchContext<State, Transition> context;
        return Dijkstra::Search(graph_, context, std::forward<Args>(args)...);
    }
};
```

A `std::shared_mutex` need not be fair. Where it prefers readers, as the one of the GNU C library does by default, a change of the graph waits as long as the searches of several threads overlap, with no bound. Where a change has to arrive in time, let the searches read a graph that never changes: hold it in a `std::shared_ptr<const Graph<State, Transition>>`, make the change on a copy of the graph, and replace the pointer. One mutex guards the pointer, and a search or a writer holds it only while it copies or replaces the pointer. Writers take turns under a second mutex, which each holds from before it reads the pointer until it has replaced it: two writers that copy the same graph would otherwise lose the change of one, without an error. Each search keeps the graph it started with.

## Performance Characteristics

A search adds an entry to its context for each vertex it meets, and the context keeps the entries until `Clear()`. The open list, queue or stack of a search is freed when it ends. Concurrent searches share only the graph, which they read.

This section used to give a search overhead, a gain from context reuse and a table of speedups by thread count; no measurement in the repository supports them, and they are withdrawn. `tests/devel_test/test_unified_benchmarks.cpp` measures concurrent searches by thread count on the target machine; [Performance](../guides/performance.md) says how to run it.

## Best Practices

1. **Keep graphs immutable during searches** - Build graph first, then search
2. **Use thread-local contexts** - Never share SearchContext between threads
3. **Fill a context before the time-critical part** - A context allocates an entry for each vertex it meets for the first time; `Reserve(n)` does not make those entries: it keeps the context's table and its list of met vertices from growing while the context holds entries for up to `n` vertices. [Warm the Context](../guides/real_time_planning.md#1-warm-the-context) says how to make them
4. **Reuse contexts** - Pass one context to every search of a thread instead of creating new ones; each search resets the context it is given. Where the graph gets vertices of new ids for as long as the program runs, call `Clear()` from time to time: [Context Reuse](../guides/performance.md#context-reuse) says when
5. **Prefer concurrent searches over locking** - Read-only access scales better

## See Also

- [Architecture](./architecture.md) - Overall library design
- [Performance](../guides/performance.md) - Benchmarking concurrent performance
- [Advanced Features](../guides/advanced_features.md) - Thread-safe patterns and producer-consumer examples
