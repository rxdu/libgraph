# Advanced Features Guide

This guide covers advanced features and customization options in libgraph for users who need to extend beyond basic graph operations.

## Table of Contents

- [Custom Cost Types](#custom-cost-types)
- [Thread-Safe Concurrent Operations](#thread-safe-concurrent-operations)
- [Performance Optimization](#performance-optimization)
- [Custom State Indexing](#custom-state-indexing)
- [Graph Validation and Error Handling](#graph-validation-and-error-handling)
- [Memory Management Best Practices](#memory-management-best-practices)
- [Advanced Search Patterns](#advanced-search-patterns)
- [Integration Patterns](#integration-patterns)
- [Production and Real-Time Features](#production-and-real-time-features)

## Custom Cost Types

### Multi-Criteria Cost Types

For problems requiring optimization across multiple objectives:

```cpp
struct TravelCost {
    double time_hours;
    double distance_km; 
    double monetary_cost;
    double comfort_level;
    
    // TravelCost{} is the cost of a path with no edge, which a search gives
    // its start. Its comfort is the highest level, 10: operator+ keeps the
    // lower of two levels, so any other default would cap every path.
    TravelCost(double t = 0, double d = 0, double c = 0, double comfort = 10)
        : time_hours(t), distance_km(d), monetary_cost(c), comfort_level(comfort) {}
    
    // Lexicographic comparison: time > distance > cost > comfort
    bool operator<(const TravelCost& other) const {
        if (time_hours != other.time_hours) return time_hours < other.time_hours;
        if (distance_km != other.distance_km) return distance_km < other.distance_km;
        if (monetary_cost != other.monetary_cost) return monetary_cost < other.monetary_cost;
        return comfort_level > other.comfort_level;  // Higher comfort is better
    }
    
    // For the caller: a search needs only operator< and operator+
    bool operator>(const TravelCost& other) const { return other < *this; }
    bool operator<=(const TravelCost& other) const { return !(*this > other); }
    bool operator>=(const TravelCost& other) const { return !(*this < other); }
    bool operator==(const TravelCost& other) const {
        return time_hours == other.time_hours && 
               distance_km == other.distance_km && 
               monetary_cost == other.monetary_cost &&
               comfort_level == other.comfort_level;
    }
    bool operator!=(const TravelCost& other) const { return !(*this == other); }
    
    // Cost accumulation
    TravelCost operator+(const TravelCost& other) const {
        return TravelCost(
            time_hours + other.time_hours,
            distance_km + other.distance_km,
            monetary_cost + other.monetary_cost,
            std::min(comfort_level, other.comfort_level)  // Worst comfort of path
        );
    }
    
    TravelCost& operator+=(const TravelCost& other) {
        time_hours += other.time_hours;
        distance_km += other.distance_km;
        monetary_cost += other.monetary_cost;
        comfort_level = std::min(comfort_level, other.comfort_level);
        return *this;
    }
    
    // The difference of two costs. No search needs it.
    TravelCost operator-(const TravelCost& other) const {
        return TravelCost(
            std::max(0.0, time_hours - other.time_hours),
            std::max(0.0, distance_km - other.distance_km),
            std::max(0.0, monetary_cost - other.monetary_cost),
            comfort_level  // Comfort doesn't subtract meaningfully
        );
    }
};

// Required: Cost traits specialization
namespace xmotion {
    template<>
    struct CostTraits<TravelCost> {
        static TravelCost infinity() {
            return TravelCost(
                std::numeric_limits<double>::max(),
                std::numeric_limits<double>::max(),
                std::numeric_limits<double>::max(),
                0.0  // Minimum comfort
            );
        }
    };
}
```

### Tuple-Based Automatic Comparison

For simpler multi-criteria costs, use std::tuple for automatic lexicographic comparison:

```cpp
struct NetworkCost {
    std::tuple<int, double, double> values;  // (priority, latency, bandwidth)
    
    NetworkCost(int priority = 0, double latency = 0.0, double bandwidth = 0.0)
        : values(priority, latency, bandwidth) {}
    
    // Tuple provides automatic lexicographic comparison
    bool operator<(const NetworkCost& other) const { return values < other.values; }
    bool operator>(const NetworkCost& other) const { return values > other.values; }
    bool operator<=(const NetworkCost& other) const { return values <= other.values; }
    bool operator>=(const NetworkCost& other) const { return values >= other.values; }
    bool operator==(const NetworkCost& other) const { return values == other.values; }
    bool operator!=(const NetworkCost& other) const { return values != other.values; }
    
    NetworkCost operator+(const NetworkCost& other) const {
        return NetworkCost(
            std::get<0>(values) + std::get<0>(other.values),
            std::get<1>(values) + std::get<1>(other.values),
            std::get<2>(values) + std::get<2>(other.values)
        );
    }
};

// Required: Cost traits specialization
namespace xmotion {
    template<>
    struct CostTraits<NetworkCost> {
        static NetworkCost infinity() {
            return NetworkCost(
                std::numeric_limits<int>::max(),
                std::numeric_limits<double>::max(),
                std::numeric_limits<double>::max()
            );
        }
    };
}
```

### Custom Comparators

A comparator orders a cost type that has no `operator<`, or that a search should order another way. Every entry point of `Dijkstra` and `AStar` takes one as its last argument.

A comparator is a function, or a function object that can be copied. The search calls it through a `const` reference, so a functor whose call operator is not `const` does not compile.

The comparator says which of two costs is the smaller. A search relies on four things:

1. It is a strict weak ordering, as `std::less` is.
2. Every cost a path can have is smaller than `CostTraits<Cost>::infinity()`. A vertex the search has not reached holds that value. For an arithmetic cost type `infinity()` is the largest value of the type, unless the program specialises `CostTraits` for that type.
3. Adding an edge cost to a path cost never gives a smaller cost.
4. Addition keeps the order: if `a` is not larger than `b`, then `a + c` is not larger than `b + c`. This holds for equal costs too: where neither of `a` and `b` is smaller, neither of `a + c` and `b + c` is.

`AStar` relies on two more. For the values its heuristic returns, if `a` is smaller than `b`, then `a + h` is smaller than `b + h`. And the addition of costs is that of numbers in this: `a + b` equals `b + a`, and `(a + b) + c` equals `a + (b + c)`, but for rounding. [Heuristic Requirements](../design/search_algorithms.md#heuristic-requirements) says what else the heuristic must satisfy.

The search does not check conditions 3 and 4 for a cost type of the caller's, nor the two for `AStar`. Where one does not hold, the search can return a path that is not the cheapest, without an error. Three kinds of cost break condition 4:

- **A member that keeps the smaller or the larger of two values, compared before another member.** With the widest clearance first and the time second, the search keeps the way to a vertex that has more clearance. A narrow edge further on makes the clearances equal, and the time it gave up would have decided. Compare such a member last, as `TravelCost` above does with its comfort level.
- **A comparator that rounds**, such as one that compares whole minutes. Two costs in the same minute read as equal, and the same edge can take one of them into the next minute and not the other. Round the cost of each edge instead.
- **A floating-point member compared before another member.** The sums are rounded: `0.1 + 0.2` is larger than `0.3`, and both give the same number once 1 is added. The next member then decides, although the search has dropped the path that is better in it. The path found is the best in the first member up to rounding, and need not be the best in the members after it. `TravelCost` and `NetworkCost` above can do this. Where the later members matter, store the earlier ones as integers, such as seconds or millimetres.

For an arithmetic cost type `Dijkstra` and `AStar` compare each path cost with `infinity()` as numbers as they search, whatever the comparator, and refuse a negative edge cost. A comparator under which a smaller number is not smaller than `infinity()` is not noticed there: the search reads such a path as "not reached". A search throws `InvalidArgumentError` when it relaxes an edge that would bring a path cost to `infinity()` or past it. The search checks an edge when it relaxes it, so it throws for such a sum on a path the answer does not use, and it does not see an edge beyond its goal. For a floating-point type the largest value is the largest finite one, so a sum that is the IEEE infinity is past it. The search forms no sum past the largest finite value, so it raises no overflow in the floating-point environment. That holds where the compiler keeps the environment. GCC keeps it by default, `-ftrapping-math`. Clang keeps it with `-ffp-exception-behavior=maytrap` or `strict`: without the option it adds the two costs before it tests them, from `-O1` on, and the flag is raised. It tests a sum as a value of the cost type, also where the compiler evaluates sums in a wider format. For a cost type of your own nothing is checked: a path whose cost is exactly `infinity()` is not found.

`AStar` also adds a heuristic value to a path cost, to order the vertices it has reached. For an arithmetic cost type that sum stops at the largest finite value of the type, and no sum past it is formed: a consistent heuristic may give a large value for a vertex that cannot reach the goal.

The `total_cost` of a result is the sum of the edge costs of the path. For an integer cost type, `BFS`, `DFS`, and `SearchAlgorithm` with a strategy of your own throw `InvalidArgumentError` if that sum leaves the range of the type; `Search()`, which returns the path alone, adds no costs.

A comparator that reverses the order, such as `std::greater`, breaks condition 2: no cost is then smaller than the value of an unreached vertex, so no vertex could be reached. `Dijkstra` and `AStar` throw `InvalidArgumentError` when a search starts with a comparator that orders `infinity()` before the cost of an empty path, which is `Cost{}`. A search of either class does not start, and returns its empty result, if its start or its goal is not in the graph or none of its goals is. The searches do not find a path of largest cost.

This section used to show such a reversed comparator as a way to find maximum-cost paths, with a call to `Dijkstra::Search` that did not compile at the time. That was wrong and is withdrawn.

## Thread-Safe Concurrent Operations

### Basic Concurrent Searches

```cpp
#include <thread>
#include <vector>
#include <future>

class ConcurrentPathfinder {
private:
    const Graph<Location, double>& graph_;
    
public:
    ConcurrentPathfinder(const Graph<Location, double>& g) : graph_(g) {}
    
    // Concurrent path finding for multiple queries
    std::vector<std::vector<Location>> FindMultiplePaths(
        const std::vector<std::pair<Location, Location>>& queries) {
        
        std::vector<std::future<std::vector<Location>>> futures;
        
        for (const auto& query : queries) {
            futures.emplace_back(std::async(std::launch::async, [this, query]() {
                SearchContext<Location> context;  // Thread-local context
                return Dijkstra::Search(graph_, context, query.first, query.second);
            }));
        }
        
        std::vector<std::vector<Location>> results;
        for (auto& future : futures) {
            results.push_back(future.get());
        }
        
        return results;
    }
};
```

### Thread-Safe Graph Modifications

The library needs C++11. This sketch needs C++17, for `std::shared_mutex`:

```cpp
#include <mutex>
#include <shared_mutex>

template<typename State, typename Transition = double>
class ThreadSafeGraph {
private:
    Graph<State, Transition> graph_;
    mutable std::shared_mutex mutex_;
    
public:
    // Exclusive write operations
    void AddVertex(const State& state) {
        std::unique_lock<std::shared_mutex> lock(mutex_);
        graph_.AddVertex(state);
    }
    
    void AddEdge(const State& from, const State& to, const Transition& cost) {
        std::unique_lock<std::shared_mutex> lock(mutex_);
        graph_.AddEdge(from, to, cost);
    }
    
    bool RemoveVertex(const State& state) {
        std::unique_lock<std::shared_mutex> lock(mutex_);
        return graph_.RemoveVertexWithResult(state);
    }
    
    // Shared read operations (concurrent access)
    template<typename... Args>
    auto Search(Args&&... args) const {
        std::shared_lock<std::shared_mutex> lock(mutex_);
        return Dijkstra::Search(graph_, std::forward<Args>(args)...);
    }
    
    size_t GetVertexNumber() const {
        std::shared_lock<std::shared_mutex> lock(mutex_);
        return graph_.GetVertexCount();
    }
    
    // Read-only access to internal graph (for complex operations)
    template<typename Func>
    auto WithReadLock(Func&& func) const -> decltype(func(graph_)) {
        std::shared_lock<std::shared_mutex> lock(mutex_);
        return func(graph_);
    }
    
    template<typename Func>
    auto WithWriteLock(Func&& func) -> decltype(func(graph_)) {
        std::unique_lock<std::shared_mutex> lock(mutex_);
        return func(graph_);
    }
};
```

A writer of this class can wait without a bound while searches overlap; [Thread-Safe Graph Wrapper](../design/thread_safety.md#thread-safe-graph-wrapper-optional) says why, and what to do where a change has to arrive in time.

### Producer-Consumer Pattern

The destructor of this service stops its workers without serving the requests still in the queue. The future of such a request throws `std::future_error` with `broken_promise`. A service made with no worker serves nothing.

```cpp
#include <atomic>
#include <condition_variable>
#include <future>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>

class PathfindingService {
private:
    struct PathRequest {
        Location start, goal;
        std::promise<std::vector<Location>> result;
    };
    
    const Graph<Location>& graph_;
    std::queue<PathRequest> request_queue_;
    std::mutex queue_mutex_;
    std::condition_variable cv_;
    std::atomic<bool> shutdown_{false};
    std::vector<std::thread> workers_;
    
public:
    PathfindingService(const Graph<Location>& graph, int num_workers = 4) 
        : graph_(graph) {
        
        try {
            for (int i = 0; i < num_workers; ++i) {
                workers_.emplace_back([this]() { WorkerLoop(); });
            }
        } catch (...) {
            // A thread could not be started. The destructor does not run now,
            // and destroying the threads that did start ends the program
            Stop();
            throw;
        }
    }
    
    ~PathfindingService() { Stop(); }
    
    std::future<std::vector<Location>> FindPathAsync(const Location& start, const Location& goal) {
        PathRequest request;
        request.start = start;
        request.goal = goal;
        auto future = request.result.get_future();
        
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            request_queue_.push(std::move(request));
        }
        cv_.notify_one();
        
        return future;
    }
    
private:
    void Stop() {
        {
            // Under the mutex: a worker between its test of shutdown_ and
            // its wait would otherwise miss the notification and never wake
            std::lock_guard<std::mutex> lock(queue_mutex_);
            shutdown_ = true;
        }
        cv_.notify_all();
        for (auto& worker : workers_) {
            if (worker.joinable()) worker.join();
        }
    }
    
    void WorkerLoop() {
        // Thread-local search context, made at the first request: a lack of
        // memory for it then goes to the future of that request
        std::unique_ptr<SearchContext<Location>> context;
        
        while (!shutdown_) {
            std::unique_lock<std::mutex> lock(queue_mutex_);
            cv_.wait(lock, [this]() { return !request_queue_.empty() || shutdown_; });
            
            if (shutdown_) break;
            
            PathRequest request = std::move(request_queue_.front());
            request_queue_.pop();
            lock.unlock();
            
            try {
                if (!context) context.reset(new SearchContext<Location>());
                auto path = Dijkstra::Search(graph_, *context, request.start, request.goal);
                request.result.set_value(std::move(path));
            } catch (...) {
                request.result.set_exception(std::current_exception());
            }
        }
    }
};
```

## Performance Optimization

### Reserving and Reusing a Context

A reused context keeps an entry for every vertex id it has met. [Context Reuse](performance.md#context-reuse) says when to clear it.

```cpp
class OptimizedPathfinder {
private:
    // GameState and GameStateIndexer are defined under Complex State Indexing
    Graph<GameState, double, GameStateIndexer> game_world_;
    SearchContext<GameState, double, GameStateIndexer> reusable_context_;
    
public:
    OptimizedPathfinder(size_t expected_world_size) {
        // Size the vertex table ahead of time
        game_world_.reserve(expected_world_size);
        
        // Size the context's table ahead of time; its entries are
        // allocated by the first search that meets each vertex
        reusable_context_.Reserve(expected_world_size);
    }
    
    std::vector<GameState> FindPath(const GameState& start, const GameState& goal) {
        // Reuse the context: a later search finds its entries there
        return Dijkstra::Search(game_world_, reusable_context_, start, goal);
    }
    
    // Batch vertex addition for efficiency
    void AddVerticesBatch(const std::vector<GameState>& states) {
        for (const auto& state : states) {
            game_world_.AddVertex(state);
        }
    }
};
```

### Context Pool for High-Throughput Applications

```cpp
template<typename State>
class ContextPool {
private:
    std::vector<std::unique_ptr<SearchContext<State>>> contexts_;
    std::vector<SearchContext<State>*> available_;
    std::mutex mutex_;
    
public:
    ContextPool(size_t pool_size, size_t estimated_graph_size) {
        // Room for every context: giving one back runs in a destructor, so
        // it must not allocate
        available_.reserve(pool_size);
        for (size_t i = 0; i < pool_size; ++i) {
            std::unique_ptr<SearchContext<State>> context(new SearchContext<State>());
            context->Reserve(estimated_graph_size);
            
            available_.push_back(context.get());
            contexts_.push_back(std::move(context));
        }
    }
    
    class ContextGuard {
        SearchContext<State>* context_;
        ContextPool* pool_;
        
    public:
        ContextGuard(SearchContext<State>* ctx, ContextPool* p) : context_(ctx), pool_(p) {
            context_->Reset();
        }

        // A guard returns its context once, so it moves and does not copy
        ContextGuard(ContextGuard&& other) noexcept
            : context_(other.context_), pool_(other.pool_) {
            other.context_ = nullptr;
        }
        ContextGuard(const ContextGuard&) = delete;
        ContextGuard& operator=(const ContextGuard&) = delete;
        ContextGuard& operator=(ContextGuard&&) = delete;
        
        ~ContextGuard() {
            if (context_ != nullptr) pool_->ReturnContext(context_);
        }
        
        SearchContext<State>& operator*() { return *context_; }
        SearchContext<State>* operator->() { return context_; }
    };
    
    ContextGuard AcquireContext() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (available_.empty()) {
            throw std::runtime_error("No available contexts in pool");
        }
        
        auto* context = available_.back();
        available_.pop_back();
        return ContextGuard(context, this);
    }
    
private:
    void ReturnContext(SearchContext<State>* context) {
        std::lock_guard<std::mutex> lock(mutex_);
        available_.push_back(context);
    }
};
```

## Custom State Indexing

### Complex State Indexing

```cpp
struct GameState {
    int x, y, level;
    int health, ammo;
    std::bitset<8> inventory;
    
    // Custom equality for state comparison
    bool operator==(const GameState& other) const {
        return x == other.x && y == other.y && level == other.level &&
               health == other.health && ammo == other.ammo && 
               inventory == other.inventory;
    }
};

struct GameStateIndexer {
    int64_t operator()(const GameState& state) const {
        // Combine the fields into one number, each in bits of its own.
        // Two states get different ids only while every field stays
        // inside its range: x and y in 0..65535, the others in 0..255.
        uint64_t id = 0;
        id |= static_cast<uint64_t>(state.x & 0xFFFF) << 48;
        id |= static_cast<uint64_t>(state.y & 0xFFFF) << 32;
        id |= static_cast<uint64_t>(state.level & 0xFF) << 24;
        id |= static_cast<uint64_t>(state.health & 0xFF) << 16;
        id |= static_cast<uint64_t>(state.ammo & 0xFF) << 8;
        id |= state.inventory.to_ulong() & 0xFF;
        
        return static_cast<int64_t>(id);
    }
};

// Usage
Graph<GameState, double, GameStateIndexer> game_graph;
```

### A State Without a Number of Its Own

The graph keeps one vertex for each id, so two states with the same id are one vertex to it, and no error says so. A hash is therefore not an id: two names can share a hash. A state that is named by a string, or by more fields than fit an `int64_t`, gets its number from a table when it is made.

```cpp
#include <cstdint>
#include <string>
#include <unordered_map>

#include "graph/graph.hpp"

// Gives each name one number, the same every time it is asked
class NameTable {
public:
    int64_t IdOf(const std::string& name) {
        auto found = ids_.find(name);
        if (found != ids_.end()) return found->second;
        const int64_t id = static_cast<int64_t>(ids_.size());
        ids_.emplace(name, id);
        return id;
    }

private:
    std::unordered_map<std::string, int64_t> ids_;
};

struct Place {
    int64_t id;  // from NameTable::IdOf(name); the default indexer reads it
    std::string name;
};

int main() {
    NameTable names;
    xmotion::Graph<Place> graph;
    const Place depot{names.IdOf("depot"), "depot"};
    const Place dock{names.IdOf("dock"), "dock"};
    graph.AddEdge(depot, dock, 12.0);
    graph.AddEdge(dock, Place{names.IdOf("depot"), "depot"}, 12.0);
    return graph.GetVertexCount() == 2 ? 0 : 1;
}
```

## Graph Validation and Error Handling

### Comprehensive Graph Validation

```cpp
class GraphValidator {
public:
    struct ValidationResult {
        std::vector<std::string> errors;
        std::vector<std::string> warnings;  
        std::vector<std::string> info;
        
        bool IsValid() const { return errors.empty(); }
        
        void PrintReport() const {
            for (const auto& error : errors) {
                std::cout << "ERROR: " << error << std::endl;
            }
            for (const auto& warning : warnings) {
                std::cout << "WARNING: " << warning << std::endl;
            }
            for (const auto& info_msg : info) {
                std::cout << "INFO: " << info_msg << std::endl;
            }
        }
    };

    template<typename State, typename Transition>
    static ValidationResult ValidateGraph(const Graph<State, Transition>& graph) {
        ValidationResult result;
        
        // Check for orphaned vertices
        auto orphaned = FindOrphanedVertices(graph);
        if (!orphaned.empty()) {
            result.warnings.push_back("Found " + std::to_string(orphaned.size()) + " orphaned vertices");
        }
        
        // Check for self-loops
        auto self_loops = FindSelfLoops(graph);
        if (!self_loops.empty()) {
            result.warnings.push_back("Found " + std::to_string(self_loops.size()) + " self-loops");
        }
        
        // Check for negative edge weights (if cost type supports comparison)
        auto negative_edges = FindNegativeEdges(graph);
        if (!negative_edges.empty()) {
            result.errors.push_back("Found " + std::to_string(negative_edges.size()) + " negative edges");
        }
        
        // Check connectivity
        if (!IsStronglyConnected(graph)) {
            result.info.push_back("Graph is not strongly connected");
        }
        
        return result;
    }
};
```

### Custom Exception Handling

```cpp
class PathfindingException : public std::runtime_error {
public:
    PathfindingException(const std::string& msg) : std::runtime_error(msg) {}
};

class NoPathException : public PathfindingException {
public:
    template<typename State>
    NoPathException(const State& start, const State& goal) 
        : PathfindingException("No path found from " + ToString(start) + " to " + ToString(goal)) {}
};

template<typename State>
std::vector<State> SafeSearch(const Graph<State>& graph, 
                             const State& start, 
                             const State& goal) {
    try {
        // Validate inputs
        if (!graph.GetVertex(start)) {
            throw PathfindingException("Start vertex not found in graph");
        }
        if (!graph.GetVertex(goal)) {
            throw PathfindingException("Goal vertex not found in graph");
        }
        
        auto path = Dijkstra::Search(graph, start, goal);
        
        if (path.empty()) {
            throw NoPathException(start, goal);
        }
        
        return path;
        
    } catch (const std::exception& e) {
        std::cerr << "Search failed: " << e.what() << std::endl;
        throw;  // Re-throw for caller to handle
    }
}
```

## Memory Management Best Practices

### RAII Graph Management

```cpp
class ManagedGraph {
private:
    std::unique_ptr<Graph<Location>> graph_;
    
public:
    ManagedGraph() : graph_(new Graph<Location>()) {}
    
    // Move-only semantics for efficiency
    ManagedGraph(const ManagedGraph&) = delete;
    ManagedGraph& operator=(const ManagedGraph&) = delete;
    
    ManagedGraph(ManagedGraph&&) = default;
    ManagedGraph& operator=(ManagedGraph&&) = default;
    
    // Safe access to graph
    Graph<Location>& GetGraph() { 
        if (!graph_) throw std::runtime_error("Graph not initialized");
        return *graph_; 
    }
    
    const Graph<Location>& GetGraph() const { 
        if (!graph_) throw std::runtime_error("Graph not initialized");
        return *graph_; 
    }
    
    // Bulk operations for efficiency
    void LoadFromFile(const std::string& filename) {
        std::unique_ptr<Graph<Location>> new_graph(new Graph<Location>());
        
        // Load data into new graph...
        // If loading fails, old graph remains intact
        
        graph_ = std::move(new_graph);  // The old graph is replaced only here
    }
};
```

## Advanced Search Patterns

### Bi-directional Search

```cpp
template<typename State>
class BidirectionalSearch {
private:
    struct SearchFrontier {
        SearchContext<State> context;
        std::unordered_set<int64_t> visited;
        std::unordered_map<int64_t, State> came_from;
    };
    
public:
    static std::vector<State> Search(const Graph<State>& graph,
                                   const State& start,
                                   const State& goal) {
        SearchFrontier forward_search, backward_search;
        
        // Initialize searches
        forward_search.context.Reset();
        backward_search.context.Reset();
        
        // Implement bidirectional search logic...
        // Meet in the middle for improved performance
        
        return ConstructPath(meeting_point, forward_search, backward_search);
    }
};
```

### A* with Dynamic Heuristic

```cpp
template<typename State>
class AdaptiveAStar {
public:
    std::vector<State> Search(const Graph<State>& graph,
                            const State& start,
                            const State& goal) const {
        // An estimate is the distance to this search's goal, so the cache
        // lives for one search. Kept in the object, it would hand the next
        // search the estimates of another goal, and that search could
        // return a path that is not the shortest.
        std::unordered_map<int64_t, double> heuristic_cache;

        // A* calls the heuristic with a state and the goal
        auto adaptive_heuristic = [&heuristic_cache](const State& current,
                                                     const State& target) -> double {
            int64_t current_id = DefaultIndexer<State>{}(current);

            auto it = heuristic_cache.find(current_id);
            if (it != heuristic_cache.end()) {
                return it->second;
            }

            // Compute base heuristic
            double h = EuclideanDistance(current, target);

            // Adapt based on search experience
            // (This is simplified - real implementation would use learning)
            heuristic_cache[current_id] = h;

            return h;
        };

        SearchContext<State> context;
        return AStar::Search(graph, context, start, goal, adaptive_heuristic);
    }
};
```

## Integration Patterns

### Graph Builder Pattern

```cpp
template<typename State, typename Transition = double>
class GraphBuilder {
private:
    Graph<State, Transition> graph_;
    
public:
    GraphBuilder& AddVertex(const State& state) {
        graph_.AddVertex(state);
        return *this;
    }
    
    GraphBuilder& AddEdge(const State& from, const State& to, const Transition& cost) {
        graph_.AddEdge(from, to, cost);
        return *this;
    }
    
    GraphBuilder& AddBidirectionalEdge(const State& a, const State& b, const Transition& cost) {
        graph_.AddEdge(a, b, cost);
        graph_.AddEdge(b, a, cost);
        return *this;
    }
    
    template<typename Container>
    GraphBuilder& AddVertices(const Container& vertices) {
        for (const auto& vertex : vertices) {
            graph_.AddVertex(vertex);
        }
        return *this;
    }
    
    Graph<State, Transition> Build() && {
        return std::move(graph_);
    }
    
    const Graph<State, Transition>& Build() const& {
        return graph_;
    }
};

// Usage
auto graph = GraphBuilder<Location>{}
    .AddVertex({"A", 0, 0})
    .AddVertex({"B", 10, 0})
    .AddVertex({"C", 5, 5})
    .AddBidirectionalEdge({"A", 0, 0}, {"B", 10, 0}, 10.0)
    .AddBidirectionalEdge({"B", 10, 0}, {"C", 5, 5}, 7.07)
    .AddBidirectionalEdge({"A", 0, 0}, {"C", 5, 5}, 7.07)
    .Build();
```

### Observer Pattern for Graph Changes

```cpp
template<typename State, typename Transition>
class ObservableGraph {
public:
    class Observer {
    public:
        virtual ~Observer() = default;
        virtual void OnVertexAdded(const State& state) {}
        virtual void OnVertexRemoved(const State& state) {}
    };
    
private:
    Graph<State, Transition> graph_;
    std::vector<std::weak_ptr<Observer>> observers_;
    
    void NotifyObservers(std::function<void(Observer*)> notification) {
        // An observer may add another one, which changes observers_. So the
        // loop that calls them runs over a list of its own. An observer must
        // not add or remove a vertex here: the observers after it would hear
        // of that change before this one. It must not throw either, or the
        // observers after it hear nothing of a change that was made
        std::vector<std::shared_ptr<Observer>> live;
        auto it = observers_.begin();
        while (it != observers_.end()) {
            if (auto observer = it->lock()) {
                live.push_back(observer);
                ++it;
            } else {
                it = observers_.erase(it);  // Remove expired observers
            }
        }
        for (const auto& observer : live) notification(observer.get());
    }
    
public:
    void AddObserver(std::shared_ptr<Observer> observer) {
        observers_.push_back(observer);
    }
    
    void AddVertex(const State& state) {
        // The graph keeps the vertex it has if the id is taken: nothing to tell
        if (!graph_.AddVertexWithResult(state).second) return;
        NotifyObservers([&state](Observer* obs) { obs->OnVertexAdded(state); });
    }
    
    // By value: a reference could be to the state the graph is about to destroy
    bool RemoveVertex(State state) {
        bool removed = graph_.RemoveVertexWithResult(state);
        if (removed) {
            NotifyObservers([&state](Observer* obs) { obs->OnVertexRemoved(state); });
        }
        return removed;
    }
    
    // Read access. A function that adds or removes an edge follows the same
    // pattern, with a callback of its own
    const Graph<State, Transition>& GetGraph() const { return graph_; }
};
```

## Production and Real-Time Features

### Rich Search Results with PathResult

Get detailed search results including path cost and diagnostics:

```cpp
auto result = Dijkstra::SearchWithResult(graph, context, start, goal);
// AStar::SearchWithResult(graph, context, start, goal, heuristic) for A*

if (result.found) {
    std::cout << "Path cost: " << result.total_cost << "\n";
    std::cout << "Nodes expanded: " << result.nodes_expanded << "\n";
    for (const auto& state : result.path) {
        // Process path...
    }
}
```

### Early Termination with SearchLimits

Bound search execution for real-time systems:

```cpp
// Limit by number of node expansions
auto limits = SearchLimits::MaxExpansions(1000);
auto result = Dijkstra::SearchWithLimits(graph, context, start, goal, limits);

// Limit by time (milliseconds)
auto time_limits = SearchLimits::Timeout(50);  // 50 ms for the steps of the search

// Limit by the time left until a deadline, both in milliseconds. A negative
// number of a signed integer type is a limit of 0, but the difference of two
// unsigned numbers wraps around to a very large one. Comparing the two first
// is right for both
auto deadline_limits = SearchLimits::Timeout(now < deadline ? deadline - now : 0);
auto timed_result = AStar::SearchWithLimits(graph, context, start, goal, heuristic, time_limits);

// A search that reaches a limit before the goal returns no path
if (result.limit_reached) {
    std::cout << "Stopped at the limit after " << result.nodes_expanded << " expansions\n";
} else if (!result.found) {
    std::cout << "The goal cannot be reached\n";
}
```

The whole call can take longer than the timeout. Resetting the context, handling the memory of the search and building the path come on top, and the clock is read only once in a number of steps. [SearchLimits](../design/api.md#searchlimits) gives the rule and some measured times. [Real-Time Planning](real_time_planning.md) shows how to plan under a deadline.

### Multi-Goal Search

Find the path to the nearest goal from a set of candidates (e.g., nearest charging station):

```cpp
std::vector<State> goals = {station1, station2, station3};
auto result = Dijkstra::SearchMultiGoal(graph, context, start, goals);

if (result.found) {
    std::cout << "Reached goal index: " << result.goal_index << "\n";
    std::cout << "Goal vertex ID: " << result.goal_vertex_id << "\n";
    std::cout << "Path cost: " << result.total_cost << "\n";
}

// Also available for A*
auto astar_result = AStar::SearchMultiGoal(graph, context, start, goals, heuristic);
```

`AStar::SearchMultiGoal` estimates a vertex by the smallest of `heuristic(vertex, goal)` over the goals that are in the graph. It calls the heuristic once for each entry of the goal list that names a vertex of the graph, at each vertex it estimates: a goal listed twice is estimated twice. So with many goals `Dijkstra::SearchMultiGoal`, which calls none, can be the faster of the two.

### Edge Costs a Search Refuses

`Dijkstra` and `AStar` return a shortest path only if no edge cost is negative or NaN, and can never take an edge of infinite cost. With and without `NDEBUG`, they throw `InvalidArgumentError` for a cost of an arithmetic type that is negative, NaN or infinite on an edge they look at. One kind of build takes the tests of NaN and infinity away: with `-ffinite-math-only`, which `-ffast-math` includes, GCC and Clang assume that no value is NaN or infinite and remove a test for one. In such a build the searches and the two functions below do not throw for every such cost, nor `AStar` for every such heuristic value, and Clang warns in the headers of the library, at each call of `std::isnan()`, `std::isinf()` and `CostTraits<T>::infinity()` (`-Wnan-infinity-disabled`). To block a passage, remove its edge. The message names the edge. `BFS` and `DFS` find a path without reading a cost, and refuse no edge. Where they return a `total_cost`, they add up the costs of the path, and [refuse a sum that an integer cost type cannot hold](#custom-comparators).

A search looks at the edges out of each vertex it expands, but at none out of the goal it ends at, and a limit can stop it earlier. So it does not look at every edge. In the graph below the cheapest path from 0 to 1 is 0, 2, 1. The search returns 0, 1 and throws nothing, because it reaches its goal before it expands vertex 2.

```cpp
graph.AddEdge(Node{0}, Node{1}, 1.0);
graph.AddEdge(Node{0}, Node{2}, 2.0);
graph.AddEdge(Node{2}, Node{1}, -5.0);
Dijkstra::Search(graph, Node{0}, Node{1});   // 0, 1
graph.ValidateAllEdgeWeights();              // throws InvalidArgumentError
```

`Graph::ValidateAllEdgeWeights()` checks every edge once, and throws `InvalidArgumentError` for a cost of an arithmetic type that is negative, NaN or infinite. Run it after building or changing a graph whose costs come from data. `Graph::ValidateEdgeWeight(cost)` checks one cost the same way, before it is added.

An arithmetic cost type is `float`, `double`, `long double` or an integer type. Any other cost type is not checked by the search or by the two functions, and needs a specialization of `CostTraits`: a class, a type of the compiler's own such as `__float128`, and a type that `<stdfloat>` of C++23 names, such as `std::float64_t`.

Adding an edge checks nothing: the calls below return. A search of `Dijkstra` or `AStar` that looks at such an edge throws for it, but for the one kind of build named above.

```cpp
graph.AddEdge(a, b, -5.0);           // Negative cost
graph.AddEdge(a, b, INFINITY);       // Infinite cost
graph.AddEdge(a, b, NAN);            // NaN cost
```

### Heuristic Values a Search Refuses

`AStar` cannot check that a heuristic is consistent. For an arithmetic cost type it checks each value the heuristic returns. With and without `NDEBUG`, it throws `InvalidArgumentError` for a heuristic value that is negative, NaN or infinite; [Edge Costs a Search Refuses](#edge-costs-a-search-refuses) names the one kind of build that takes the tests of NaN and infinity away. The error names the vertex and the goal. With a NaN or a large negative estimate the open list loses its order, and the path returned need not be a shortest one.

- The search asks for the value of its start, and for the value of a vertex each time it finds a shorter path to it. It never asks for the value of a vertex it does not reach.
- `AStar::SearchMultiGoal` checks the value towards each goal before it takes the smallest.
- Give a vertex that cannot reach the goal a large finite value of the cost type, not infinity. A heuristic that scales or adds up such values must keep the result finite.

A heuristic may return another type than the cost type.

- A value of another arithmetic type, such as a `double` distance over `int` costs, is checked as it is returned, before it is converted. So -0.5 over `int` costs is refused, although it would convert to 0.
- Such a value must also be in the range of the cost type: the search throws for `1e18` over `int` costs. The conversion of a value outside the range gives another number for an integer and has undefined behaviour for a floating-point value.
- A value of any other type, such as a class that converts to the cost type, an enumeration or `__float128`, is assigned to a cost and checked there. The library does not check its range, because the conversion is not its own: a class that converts to `double` must not give a value outside the range of an `int` cost type.
- GCC counts `__int128` as an integer type in its GNU dialect, such as `-std=gnu++11`, and not under `-std=c++11`. The library follows the compiler: under a strict `-std` an `__int128` value is checked once it is a cost.
- For a cost type that is not arithmetic no value is checked, as none of its edge costs is. A heuristic that returns another type than such a cost type has its value assigned to a cost, `cost = value`, as in 3.x.

No header of the library uses `assert` or reads `NDEBUG`: a search does the same in a debug build and in a release build.

### Deterministic Search Results

A search without a timeout returns the same path each time it runs on a graph built in the same order with the same arguments. A timeout follows the clock, so one run can return a path and the next none; a limit from `SearchLimits::MaxExpansions()` stops each run at the same step.

Two more things hold for the path:

- The order of expansion does not follow the iteration order of an `unordered_map`
- Which of several paths of equal cost a search returns is not part of the interface, and may differ between releases

This is critical for:
- Reproducible testing and debugging
- Consistent behavior in robotics/navigation systems
- Deterministic simulation and replay

### API Summary for Production Features

**New Types:**
- `PathResult<State, Cost>` - Rich search result with path, cost, nodes_expanded
- `MultiGoalResult<State, Cost>` - The path, cost and nodes_expanded of a `PathResult`, with goal_vertex_id and goal_index. It is a type of its own and has no `limit_reached`
- `SearchLimits` - Early termination configuration

**New Methods:**
- `SearchWithResult()` of the four search classes - Returns PathResult
- `SearchWithLimits()` of the four search classes - Bounded search
- `Dijkstra::SearchMultiGoal()` - Find nearest goal
- `AStar::SearchMultiGoal()` - Find nearest goal with heuristic
- `SearchAlgorithm::SearchWithResult()` and `SearchWithLimits()` - The same two for a strategy of the caller's
- `BFS` and `DFS`: `SearchWithResult()`, `SearchWithLimits()` and `SearchMultiGoal()`, see [Search Algorithms](../design/search_algorithms.md#results-limits-and-several-goals-with-bfs-and-dfs)
- `context.GetNodesExpanded()` - Diagnostic counter

These advanced features provide the foundation for building sophisticated graph-based applications with optimal performance and maintainability.